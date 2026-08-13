"""ASCII command interface driver for the Micro-Epsilon optoNCDT ILD1420 laser
displacement sensor, over a pyserial connection to its RS422 (via USB
converter) interface.

Reference: optoNCDT 1420 manual, Appendix A 3 "ASCII Communication with
Sensor" (commands) and chapter 8 "Digital Interfaces RS422" (binary
measurement stream).

Typical usage::

    from ild1420 import ILD1420

    with ILD1420("/dev/tty.usbserial-010987") as sensor:
        print(sensor.info)                 # parsed GETINFO reply
        sensor.measrate(2)                 # kHz
        sensor.rs422_additional_values("TIMESTAMP", "INTENSITY")
        for m in sensor.measurements(max_count=100):
            print(m.distance_mm)

        sensor.oscilloscope()              # live matplotlib scope, blocks
                                            # until the plot window is closed

Every ASCII command is exposed as one method that mirrors the device's own
convention: call it with no arguments to *query* the current value, or with
arguments to *set* it (the sensor always echoes back the resulting setting,
which is what these methods return). Anything not covered here can still be
issued directly with :meth:`ILD1420.command`.
"""

from __future__ import annotations

import re
import time
import warnings
from collections.abc import Generator

import serial

from .errors import ILD1420Error, ILD1420Warning, WARNING_CODES
from .protocol import (
    ADDITIONAL_FIELD_ORDER,
    Measurement,
    MeasurementDecoder,
    PRIMARY_FIELDS,
    RS422FrameSync,
)

_PROMPT = "->"
_ERROR_RE = re.compile(r"^(E\d{3})\b\s*(.*)$")
_WARNING_RE = re.compile(r"^(W\d{3})\b\s*(.*)$")
_INFO_LINE_RE = re.compile(r"^([A-Za-z][\w \-]*):\s*(.*)$")


def _fmt_num(value) -> str:
    """Render a number the way the ASCII grammar expects (e.g. 0.25, 2, 4)."""
    if isinstance(value, str):
        return value
    if isinstance(value, int):
        return str(value)
    return "%g" % value


class ILD1420:
    """Driver for one ILD1420 sensor connected via a pyserial port."""

    #: RS422 bit rates accepted by BAUDRATE (manual A 3.3.10.1).
    BAUDRATES: tuple[int, ...] = (
        9600, 19200, 56000, 115200, 128000, 230400, 256000, 460800, 691200, 921600, 1_000_000,
    )
    #: Measuring rates accepted by MEASRATE, in kHz (manual A 3.4.3).
    MEASRATES_KHZ: tuple[float, ...] = (0.25, 0.5, 1, 2, 4, 8)

    def __init__(
        self,
        port: str,
        baudrate: int = 921600,
        timeout: float = 0.1,
        command_timeout: float = 5.0,
        disable_echo: bool = True,
    ) -> None:
        self._serial = serial.Serial(port, baudrate, timeout=timeout)
        self._command_timeout = command_timeout
        self._streaming = False
        self.measuring_range_mm: float | None = None
        self.info: dict[str, str] = {}
        self._mastered = False
        self._output_fields: list[str] = ["DIST1"]
        # If a previous process was killed mid-measurements() (e.g. Ctrl-C),
        # the sensor may still be actively streaming RS422 binary data.
        # Drain the backlog and stop it before talking ASCII, so the first
        # real command isn't fighting a continuous flood of noise.
        self._purge_input()
        try:
            self.output("NONE")
        except Exception:
            pass
        if disable_echo:
            # Command-reply echoing (ECHO ON) adds a line we'd otherwise have
            # to guess the shape of; querying/parsing is simpler with it off.
            try:
                self.echo("OFF")
            except Exception:
                pass
        try:
            self.get_info()
        except Exception:
            pass

    def __repr__(self) -> str:
        return (
            f"ILD1420(port={self._serial.port!r}, baudrate={self._serial.baudrate}, "
            f"measuring_range_mm={self.measuring_range_mm})"
        )

    def __enter__(self) -> "ILD1420":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def close(self) -> None:
        """Close the underlying serial port."""
        if self._serial.is_open:
            self._serial.close()

    # ---------------------------------------------------------------- #
    # Low-level command channel
    # ---------------------------------------------------------------- #

    def command(self, cmd: str, *args, timeout: float | None = None) -> str:
        """Send one ASCII command and return its reply text.

        Raises :class:`~ild1420.errors.ILD1420Error` if the sensor replies
        with an ``Exxx`` error, and warns (``ILD1420Warning``) on ``Wxxx``.
        Blocked while a :meth:`measurements` stream is active, since the
        binary and ASCII protocols share the same wire.
        """
        if self._streaming:
            raise RuntimeError(
                "Cannot send ASCII commands while a measurement stream is active; "
                "stop iterating measurements() first"
            )
        parts = [cmd]
        for arg in args:
            text = str(arg)
            if " " in text and not (text.startswith('"') and text.endswith('"')):
                text = f'"{text}"'
            parts.append(text)
        line = " ".join(parts)
        self._serial.write(line.encode("ascii") + b"\n")
        return self._read_reply(timeout)

    def _read_reply(self, timeout: float | None) -> str:
        timeout = self._command_timeout if timeout is None else timeout
        deadline = time.monotonic() + timeout
        buf = bytearray()
        lines: list[str] = []
        while True:
            chunk = self._serial.read(4096)
            if chunk:
                buf.extend(chunk)
                while b"\n" in buf:
                    raw_line, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    line = raw_line.decode("ascii", errors="replace").strip("\r").strip()
                    if line == _PROMPT:
                        return self._process_reply_lines(lines)
                    if line:
                        lines.append(line)
                # Unlike data lines, the "->" prompt is not newline-terminated
                # (it's left dangling, ready for the next command). If the
                # sensor is still mid binary-stream (e.g. a previous process
                # was killed before it could send OUTPUT NONE), more bytes
                # can arrive right behind the prompt in the same chunk, so
                # look for it anywhere in the tail rather than requiring an
                # exact match; anything before it is kept as a final
                # (unterminated) line rather than silently dropped, anything
                # after is discarded.
                if b"->" in buf:
                    prefix, _, _ = buf.partition(b"->")
                    prefix_text = prefix.decode("ascii", errors="replace").strip("\r").strip()
                    if prefix_text:
                        lines.append(prefix_text)
                    return self._process_reply_lines(lines)
            # Checked every iteration, not just when a read comes up empty --
            # otherwise a sensor stuck continuously streaming binary noise
            # (nonstop non-empty reads) would never time out.
            if time.monotonic() > deadline:
                raise TimeoutError(f"No reply from sensor within {timeout}s (received so far: {lines!r})")

    @staticmethod
    def _process_reply_lines(lines: list[str]) -> str:
        value_lines = []
        for line in lines:
            m = _ERROR_RE.match(line)
            if m:
                code, rest = m.groups()
                raise ILD1420Error(code, rest or None)
            m = _WARNING_RE.match(line)
            if m:
                code, rest = m.groups()
                warnings.warn(f"{code}: {rest or WARNING_CODES.get(code, '')}", ILD1420Warning, stacklevel=3)
                continue
            value_lines.append(line)
        return "\n".join(value_lines)

    def _strip_echo(self, cmd: str, reply: str) -> str:
        # Search rather than anchor-match: if OUTPUT is already switched to
        # RS422 by the time a reply is read, stray binary bytes can land on
        # the same (newline-less) line ahead of the real echo, e.g.
        # "\x02\x7f...OUTPUT RS422". Take the *last* match, since the
        # genuine device reply is whatever is closest to the trailing "->".
        matches = list(re.finditer(rf"\b{re.escape(cmd)}\s+(.*)", reply, re.IGNORECASE))
        if matches:
            return matches[-1].group(1).strip()
        return reply.strip()

    def _setting(self, cmd: str, *args, timeout: float | None = None) -> str:
        reply = self.command(cmd, *args, timeout=timeout)
        value = self._strip_echo(cmd, reply)
        if args and not value:
            # With ECHO OFF, a *setter* apparently replies with just the
            # prompt and no value echo (only a bare query does) -- confirm
            # what actually got set with a follow-up query.
            reply = self.command(cmd, timeout=timeout)
            value = self._strip_echo(cmd, reply)
        return value

    def _purge_input(self) -> None:
        """Discard buffered bytes (e.g. trailing binary data) before an ASCII exchange."""
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            if not self._serial.read(4096):
                break

    # ---------------------------------------------------------------- #
    # General
    # ---------------------------------------------------------------- #

    def help(self, command: str | None = None) -> str:
        """HELP [<Command>] (manual A 3.3.1)."""
        return self.command("HELP") if command is None else self.command("HELP", command)

    def get_info(self) -> dict[str, str]:
        """GETINFO (manual A 3.3.2). Parses the reply and also records
        ``measuring_range_mm``, needed to decode the binary distance stream."""
        reply = self.command("GETINFO")
        info: dict[str, str] = {}
        for line in reply.splitlines():
            m = _INFO_LINE_RE.match(line.strip())
            if m:
                info[m.group(1).strip()] = m.group(2).strip()
        mr = info.get("Measuring range")
        if mr:
            match = re.search(r"([\d.]+)", mr)
            if match:
                self.measuring_range_mm = float(match.group(1))
        self.info = info
        return info

    def language(self, value: str | None = None) -> str:
        """LANGUAGE DE|EN|CN -- website language only (manual A 3.3.3)."""
        return self._setting("LANGUAGE") if value is None else self._setting("LANGUAGE", value)

    def reset(self) -> None:
        """RESET -- reboots the sensor (manual A 3.3.4). Reopen the
        connection once it has restarted."""
        self.command("RESET")

    def reset_counters(self, timestamp: bool = True, meascnt: bool = True) -> str:
        """RESETCNT [TIMESTAMP] [MEASCNT] (manual A 3.3.5)."""
        args = [name for name, flag in (("TIMESTAMP", timestamp), ("MEASCNT", meascnt)) if flag]
        if not args:
            raise ValueError("select at least one of timestamp=True or meascnt=True")
        return self.command("RESETCNT", *args)

    def echo(self, state: str | None = None) -> str:
        """ECHO ON|OFF -- command-reply echoing (manual A 3.3.6)."""
        return self._setting("ECHO") if state is None else self._setting("ECHO", state)

    def print_settings(self) -> dict[str, str]:
        """PRINT -- dump of all sensor settings (manual A 3.3.7), parsed into a dict."""
        reply = self.command("PRINT")
        settings: dict[str, str] = {}
        for line in reply.splitlines():
            line = line.strip()
            if not line:
                continue
            name, _, value = line.partition(" ")
            settings[name] = value.strip()
        return settings

    # ---------------------------------------------------------------- #
    # User level
    # ---------------------------------------------------------------- #

    def login(self, password: str) -> str:
        """LOGIN <Password> -- switch to PROFESSIONAL user level (manual A 3.3.8.1)."""
        return self._setting("LOGIN", password)

    def logout(self) -> str:
        """LOGOUT -- switch back to USER level (manual A 3.3.8.2)."""
        return self._setting("LOGOUT")

    def user_level(self) -> str:
        """GETUSERLEVEL (manual A 3.3.8.3)."""
        return self._setting("GETUSERLEVEL")

    def std_user(self, level: str | None = None) -> str:
        """STDUSER USER|PROFESSIONAL -- default level after boot (manual A 3.3.8.4)."""
        return self._setting("STDUSER") if level is None else self._setting("STDUSER", level)

    def change_password(self, old_password: str, new_password: str) -> str:
        """PASSWD <Old> <New> <New> -- change the PROFESSIONAL password (manual A 3.3.8.5)."""
        return self.command("PASSWD", old_password, new_password, new_password)

    # ---------------------------------------------------------------- #
    # Triggering
    # ---------------------------------------------------------------- #

    def trigger(self, mode: str | None = None) -> str:
        """TRIGGER NONE|EDGE|PULSE|SOFTWARE (manual A 3.3.9.1)."""
        return self._setting("TRIGGER") if mode is None else self._setting("TRIGGER", mode)

    def trigger_at(self, value: str | None = None) -> str:
        """TRIGGERAT INPUT|OUTPUT (manual A 3.3.9.2)."""
        return self._setting("TRIGGERAT") if value is None else self._setting("TRIGGERAT", value)

    def mfi_level(self, value: str | None = None) -> str:
        """MFILEVEL HTL_HIGH|HTL_LOW -- multifunctional input level (manual A 3.3.9.3)."""
        return self._setting("MFILEVEL") if value is None else self._setting("MFILEVEL", value)

    def trigger_count(self, value: "str | int | None" = None) -> "str | int":
        """TRIGGERCOUNT NONE|INFINITE|<1..16382> (manual A 3.3.9.4)."""
        if value is None:
            reply = self._setting("TRIGGERCOUNT")
            return int(reply) if reply.isdigit() else reply
        return self._setting("TRIGGERCOUNT", value)

    def trigger_software(self) -> None:
        """TRIGGERSW -- fire one software trigger pulse (manual A 3.3.9.5).
        Requires ``trigger("SOFTWARE")`` to be selected first."""
        self.command("TRIGGERSW")

    # ---------------------------------------------------------------- #
    # Interfaces
    # ---------------------------------------------------------------- #

    def baudrate(self, value: int | None = None) -> int:
        """BAUDRATE <rate> -- RS422 bit rate (manual A 3.3.10.1).

        Setting this reconfigures the local pyserial port to match as soon
        as the sensor confirms the change.
        """
        if value is None:
            return int(self._setting("BAUDRATE"))
        if value not in self.BAUDRATES:
            raise ValueError(f"baudrate must be one of {self.BAUDRATES}")
        result = self._setting("BAUDRATE", value)
        self._serial.baudrate = value
        return int(result)

    def unit(self, value: str | None = None) -> str:
        """UNIT MM|INCH -- web interface display only, no effect on this driver (manual A 3.3.10.2)."""
        return self._setting("UNIT") if value is None else self._setting("UNIT", value)

    def mfi_func(self, value: str | None = None) -> str:
        """MFIFUNC NONE|MASTER|TEACH|TRIGGER (manual A 3.3.10.3)."""
        return self._setting("MFIFUNC") if value is None else self._setting("MFIFUNC", value)

    def error_out1(self, value: str | None = None) -> str:
        """ERROROUT1 NONE|DIST|TEACH|LI1 -- digital output error source (manual A 3.3.10.4)."""
        return self._setting("ERROROUT1") if value is None else self._setting("ERROROUT1", value)

    def error_level_out1(self, value: str | None = None) -> str:
        """ERRORLEVELOUT1 NPN|PNP|PUSHPULL|PUSHPULLNEG (manual A 3.3.10.5)."""
        return self._setting("ERRORLEVELOUT1") if value is None else self._setting("ERRORLEVELOUT1", value)

    def error_limit(self, value_mm: float | None = None) -> float:
        """ERRORLIMIT <mm> -- threshold that activates the digital output (manual A 3.3.10.6)."""
        if value_mm is None:
            return float(self._setting("ERRORLIMIT"))
        return float(self._setting("ERRORLIMIT", _fmt_num(value_mm)))

    def error_hysteresis(self, value_mm: float | None = None) -> float:
        """ERRORHYSTERESIS <mm> (manual A 3.3.10.7)."""
        if value_mm is None:
            return float(self._setting("ERRORHYSTERESIS"))
        return float(self._setting("ERRORHYSTERESIS", _fmt_num(value_mm)))

    def error_out_hold(self, value_ms: int | None = None) -> int:
        """ERROROUTHOLD <ms> -- minimum active duration of the digital output (manual A 3.3.10.8)."""
        if value_ms is None:
            return int(self._setting("ERROROUTHOLD"))
        return int(self._setting("ERROROUTHOLD", int(value_ms)))

    # ---------------------------------------------------------------- #
    # Handling of setups
    # ---------------------------------------------------------------- #

    def setdefault(self, scope: str = "ALL") -> str:
        """SETDEFAULT ALL|MEASSETTINGS|BASICSETTINGS (manual A 3.3.11.4)."""
        return self.command("SETDEFAULT", scope)

    def basic_settings(self, action: str) -> str:
        """BASICSETTINGS READ|STORE (manual A 3.3.11.3)."""
        return self.command("BASICSETTINGS", action)

    def meas_settings(self, subcommand: str, *args) -> "str | list[str]":
        """MEASSETTINGS <Subcommand> [args...] (manual A 3.3.11.2).

        Subcommands: CURRENT, PRESETLIST, LIST, READ <Name>, STORE <Name>,
        DELETE <Name>, RENAME <Old> <New> [FORCE], INITIAL <Name>|AUTO.
        LIST/PRESETLIST replies (quoted names) are parsed into a list.
        """
        reply = self.command("MEASSETTINGS", subcommand, *args)
        if subcommand.upper() in ("LIST", "PRESETLIST"):
            return re.findall(r'"([^"]*)"', reply)
        return reply

    # IMPORT/EXPORT use a multi-step JSON transfer whose exact framing isn't
    # specified precisely enough in the manual to implement reliably; use
    # `command()` directly if you need them.

    # ---------------------------------------------------------------- #
    # Key function
    # ---------------------------------------------------------------- #

    def key_func(self, value: str | None = None) -> str:
        """KEYFUNC NONE|MASTER|TEACH (manual A 3.3.13.1)."""
        return self._setting("KEYFUNC") if value is None else self._setting("KEYFUNC", value)

    def key_lock(self, mode: str | None = None, time_min: int | None = None) -> str:
        """KEYLOCK NONE|ACTIVE|AUTO <time> (manual A 3.3.13.2)."""
        if mode is None:
            return self._setting("KEYLOCK")
        args = [mode] if time_min is None else [mode, int(time_min)]
        return self._setting("KEYLOCK", *args)

    # ---------------------------------------------------------------- #
    # Scaling of analog output
    # ---------------------------------------------------------------- #

    def analog_scale(self, mode: str | None = None, minimum: float | None = None, maximum: float | None = None) -> str:
        """ANALOGSCALE STANDARD|(TWOPOINT <min> <max>) (manual A 3.3.12)."""
        if mode is None:
            return self._setting("ANALOGSCALE")
        if mode.upper() == "TWOPOINT":
            if minimum is None or maximum is None:
                raise ValueError("TWOPOINT scaling requires both minimum and maximum")
            return self._setting("ANALOGSCALE", "TWOPOINT", _fmt_num(minimum), _fmt_num(maximum))
        return self._setting("ANALOGSCALE", mode)

    # ---------------------------------------------------------------- #
    # Measurement
    # ---------------------------------------------------------------- #

    def target_mode(self, value: str | None = None) -> str:
        """TARGETMODE STANDARD|MULTISURFACE|PENETRATION (manual A 3.4.1)."""
        return self._setting("TARGETMODE") if value is None else self._setting("TARGETMODE", value)

    def measpeak(self, value: str | None = None) -> str:
        """MEASPEAK DISTA|DIST1|DISTL -- which video-signal peak to report (manual A 3.4.2)."""
        return self._setting("MEASPEAK") if value is None else self._setting("MEASPEAK", value)

    def measrate(self, value_khz: float | None = None) -> float:
        """MEASRATE 0.25|0.5|1|2|4|8 (kHz) (manual A 3.4.3)."""
        if value_khz is None:
            return float(self._setting("MEASRATE"))
        if value_khz not in self.MEASRATES_KHZ:
            raise ValueError(f"measrate must be one of {self.MEASRATES_KHZ} kHz")
        return float(self._setting("MEASRATE", _fmt_num(value_khz)))

    def laser_power(self, value: str | None = None) -> str:
        """LASERPOW FULL|OFF (manual A 3.4.4)."""
        return self._setting("LASERPOW") if value is None else self._setting("LASERPOW", value)

    def roi(self, start: int | None = None, end: int | None = None) -> tuple[int, int]:
        """ROI <Start> <End> -- masks the video signal region of interest, 0..511 (manual A 3.4.5)."""
        if start is None and end is None:
            reply = self._setting("ROI")
        else:
            if start is None or end is None:
                raise ValueError("roi() requires both start and end")
            reply = self._setting("ROI", int(start), int(end))
        parts = reply.split()
        if len(parts) == 2:
            return int(parts[0]), int(parts[1])
        raise RuntimeError(f"unexpected ROI reply: {reply!r}")

    def average(self, mode: str | None = None, depth: int | None = None) -> str:
        """AVERAGE NONE|(MOVING|RECURSIVE|MEDIAN [<depth>]) (manual A 3.4.6.1)."""
        if mode is None:
            return self._setting("AVERAGE")
        args = [mode] if depth is None else [mode, int(depth)]
        return self._setting("AVERAGE", *args)

    def mastermv(self) -> str:
        """MASTERMV -- query the current mastering state (manual A 3.4.6.2)."""
        return self._setting("MASTERMV")

    def master(self, value_mm: float | None = None, timeout: float = 3.0) -> str:
        """Master the sensor (manual A 3.4.6.2).

        With no value, masters to the next live measurement
        (``MASTERMV MASTER``). With a numeric value in mm (0 to 2x the
        measuring range), masters to that explicit value directly
        (``MASTERMV <value>``). Can take a couple of seconds while the
        sensor waits for a fresh sample; raises :class:`ILD1420Error`
        (E104/E220) on timeout.
        """
        self._mastered = True
        if value_mm is None:
            return self._setting("MASTERMV", "MASTER", timeout=timeout)
        return self._setting("MASTERMV", _fmt_num(value_mm), timeout=timeout)

    def zero(self, timeout: float = 3.0) -> str:
        """Zero the output at the current position (equivalent to ``master(0)``)."""
        return self.master(0, timeout=timeout)

    def unmaster(self) -> str:
        """MASTERMV NONE -- cancel mastering, back to absolute distance output."""
        self._mastered = False
        return self._setting("MASTERMV", "NONE")

    # ---------------------------------------------------------------- #
    # Data output
    # ---------------------------------------------------------------- #

    def output(self, value: str | None = None, timeout: float | None = None) -> str:
        """OUTPUT NONE|RS422|ANALOG -- selects the measurement output channel (manual A 3.5.1)."""
        if value is None:
            return self._setting("OUTPUT")
        self._purge_input()
        return self._setting("OUTPUT", value, timeout=timeout)

    def output_reduce_device(self, *devices: str) -> tuple[str, ...]:
        """OUTREDUCEDEVICE NONE|([RS422][ANALOG]) (manual A 3.5.2)."""
        if not devices:
            reply = self._setting("OUTREDUCEDEVICE")
            return tuple(tok for tok in reply.split() if tok in ("RS422", "ANALOG"))
        if len(devices) == 1 and devices[0].upper() == "NONE":
            self._setting("OUTREDUCEDEVICE", "NONE")
            return ()
        wanted = {d.upper() for d in devices}
        ordered = [d for d in ("RS422", "ANALOG") if d in wanted]
        self._setting("OUTREDUCEDEVICE", *ordered)
        return tuple(ordered)

    def output_reduce_count(self, value: int | None = None) -> int:
        """OUTREDUCECOUNT <n> -- output every n-th measurement value, 1..3000000 (manual A 3.5.3)."""
        if value is None:
            return int(self._setting("OUTREDUCECOUNT"))
        return int(self._setting("OUTREDUCECOUNT", int(value)))

    def out_hold(self, value: "str | int | None" = None) -> "str | int":
        """OUTHOLD NONE|INFINITE|<1..1024> -- error-hold behavior (manual A 3.5.4)."""
        if value is None:
            reply = self._setting("OUTHOLD")
            return int(reply) if reply.isdigit() else reply
        return self._setting("OUTHOLD", value)

    def rs422_additional_values(self, *fields: str) -> list[str]:
        """OUTADD_RS422 -- select which additional values ride along with each
        distance measurement on the RS422 stream (manual A 3.5.5.2).

        Choose any combination of ``SHUTTER``, ``COUNTER``, ``TIMESTAMP``,
        ``INTENSITY``, ``STATE``, ``DIST_RAW`` (sent in that canonical
        order regardless of the order given here), or call with no
        arguments to query the current selection, or with ``"NONE"`` to
        clear it.
        """
        if not fields:
            reply = self._setting("OUTADD_RS422")
            return [tok for tok in reply.split() if tok in ADDITIONAL_FIELD_ORDER]
        if len(fields) == 1 and fields[0].upper() == "NONE":
            self._setting("OUTADD_RS422", "NONE")
            return []
        wanted = {f.upper() for f in fields}
        unknown = wanted - set(ADDITIONAL_FIELD_ORDER)
        if unknown:
            raise ValueError(f"unknown OUTADD_RS422 field(s): {sorted(unknown)}")
        ordered = [f for f in ADDITIONAL_FIELD_ORDER if f in wanted]
        self._setting("OUTADD_RS422", *ordered)
        return ordered

    def rs422_output_info(self) -> list[str]:
        """GETOUTINFO_RS422 -- the actual output composition and order
        (manual A 3.5.5.1). Refreshes the field layout used to decode
        :meth:`measurements`."""
        reply = self.command("GETOUTINFO_RS422")
        tokens = [tok for tok in reply.split() if tok in PRIMARY_FIELDS or tok in ADDITIONAL_FIELD_ORDER]
        if tokens:
            self._output_fields = tokens
        return list(self._output_fields)

    def rs422_video_output(self, value: str | None = None) -> str:
        """OUTVIDEO_RS422 NONE|VIDEO_RAW (manual A 3.5.5.3).

        Not decoded by :meth:`measurements` -- this driver only decodes the
        per-cycle measurement values, not raw video image bursts.
        """
        return self._setting("OUTVIDEO_RS422") if value is None else self._setting("OUTVIDEO_RS422", value)

    # ---------------------------------------------------------------- #
    # Binary measurement stream
    # ---------------------------------------------------------------- #

    def measurements(self, max_count: int | None = None, stop_event=None) -> Generator[Measurement, None, None]:
        """Stream decoded :class:`~ild1420.protocol.Measurement` objects from
        the RS422 binary output (manual chapter 8).

        Switches the sensor to ``OUTPUT RS422`` and turns the laser on
        (``LASERPOW FULL``) for the duration of iteration, restoring both
        to their previous state when the generator finishes, is exhausted
        (``max_count`` reached), or is closed/garbage collected. No other
        ASCII commands can be sent while this generator is active (see
        :meth:`command`) -- configure everything (``measpeak``,
        ``rs422_additional_values``, ``measrate``, ...) beforehand.

        :param max_count: stop after this many measurements (default: unbounded).
        :param stop_event: an optional ``threading.Event``; stops when set,
            checked between reads (useful for background streaming, e.g. from
            :meth:`oscilloscope`).
        """
        if self._streaming:
            raise RuntimeError("A measurement stream is already active")
        if self.measuring_range_mm is None:
            self.get_info()
        self.rs422_output_info()
        if not self._output_fields:
            raise RuntimeError(
                "No RS422 output fields selected; call measpeak() and/or "
                "rs422_additional_values() before streaming"
            )
        # Turn the laser on (and let it settle) *before* switching to RS422
        # output, so the stream doesn't open with a burst of stale "Laser is
        # off" cycles captured during the transition, and the ASCII exchange
        # isn't competing with an already-flowing binary stream. Set it
        # unconditionally rather than trusting a preceding query, in case
        # that query's reply gets misread amid stray protocol noise. This is
        # best-effort: a failure here (e.g. insufficient user level) must
        # not prevent the OUTPUT switch below from being attempted.
        previous_laser_power = None
        try:
            previous_laser_power = self.laser_power()
            self.laser_power("FULL")
            if previous_laser_power != "FULL":
                time.sleep(0.2)
        except Exception as exc:
            warnings.warn(f"could not confirm/enable the laser before streaming: {exc}", ILD1420Warning)

        # On at least some units, switching OUTPUT to RS422 makes the sensor
        # dedicate the line to the binary stream immediately, with no ASCII
        # reply at all (not even the bare "->" prompt) -- so a normal
        # confirmed _setting() call can hang for the full command_timeout
        # reading nothing but measurement bytes. Try a short, tolerant wait
        # for a textual reply; if that times out, fall back to treating the
        # arrival of a validly framed measurement cycle as confirmation.
        actual_output: str | None
        try:
            actual_output = self._setting("OUTPUT", "RS422", timeout=min(2.0, self._command_timeout))
        except TimeoutError:
            actual_output = None
        if actual_output is not None and actual_output != "RS422":
            raise RuntimeError(
                f"sensor did not confirm RS422 output (reply: {actual_output!r}); "
                "check the user level (see user_level()/login()) and that no other "
                "interface is holding the output"
            )

        # Serial data arrives in bursts (whatever accumulated during one
        # read()), not one measurement at a time, so timestamping each word
        # with the host arrival time bunches a whole burst onto nearly the
        # same instant and then jumps at the next read -- a staircase
        # artifact when plotted. Rather than trust a declared MEASRATE
        # (another ASCII round trip that can itself go unanswered or get
        # misparsed, silently reintroducing the same bug), spread each
        # burst's samples evenly across the real time elapsed since the
        # previous burst -- self-calibrating to whatever the sensor is
        # actually doing, no extra query required.
        self._streaming = True
        sync = RS422FrameSync()
        decoder = MeasurementDecoder(self._output_fields, self.measuring_range_mm, lambda: self._mastered)
        start = time.monotonic()
        count = 0
        last_batch_end_t = 0.0
        confirmed = actual_output == "RS422"
        confirm_deadline = time.monotonic() + 3.0
        try:
            while stop_event is None or not stop_event.is_set():
                data = self._serial.read(4096)
                now = time.monotonic() - start
                if not data:
                    if not confirmed and time.monotonic() > confirm_deadline:
                        raise RuntimeError(
                            "sensor did not confirm RS422 output and no measurement "
                            "data arrived after switching; check the user level (see "
                            "user_level()/login()) and that no other interface is "
                            "holding the output"
                        )
                    continue
                confirmed = True
                decoded = sync.feed(data)
                n_cycles = sum(1 for _, is_first in decoded if is_first)
                step = (now - last_batch_end_t) / n_cycles if n_cycles else 0.0
                cycle_i = 0
                for value, is_first in decoded:
                    if is_first:
                        t = last_batch_end_t + step * cycle_i
                        cycle_i += 1
                    else:
                        t = 0.0  # only the first word's t is kept, see MeasurementDecoder.push
                    measurement = decoder.push(value, is_first, t)
                    if measurement is not None:
                        count += 1
                        yield measurement
                        if max_count is not None and count >= max_count:
                            return
                if n_cycles:
                    last_batch_end_t = now
        finally:
            self._streaming = False
            try:
                # output("NONE") purges the backlog itself before sending.
                # Same reasoning as the switch-on above: don't let a possibly
                # reply-less OUTPUT NONE stall cleanup for the full command
                # timeout -- best effort is enough here.
                self.output("NONE", timeout=min(2.0, self._command_timeout))
                if previous_laser_power is not None and previous_laser_power != "FULL":
                    self.laser_power(previous_laser_power)
            except Exception:
                pass

    # ---------------------------------------------------------------- #
    # Live oscilloscope
    # ---------------------------------------------------------------- #

    def oscilloscope(self, **kwargs):
        """Open a live, scrolling Matplotlib plot of the distance signal.
        Blocks until the plot window is closed. See
        :func:`ild1420.scope.oscilloscope` for parameters."""
        from .scope import oscilloscope

        return oscilloscope(self, **kwargs)
