"""RS422 binary measurement protocol for the Micro-Epsilon optoNCDT ILD1420.

Reference: optoNCDT 1420 manual, chapter 8 "Digital Interfaces RS422".

Wire format
-----------
Every measurement value (distance, timestamp, intensity, ...) is transmitted
as an 18-bit unsigned word split across three bytes, little endian:

    L-Byte: 0 0 D5  D4  D3  D2  D1  D0
    M-Byte: 0 1 D11 D10 D9  D8  D7  D6
    H-Byte: 1 x D17 D16 D15 D14 D13 D12

The top two bits of each byte are a preamble that identifies its position
(L/M/H) and is used to (re-)synchronize to the byte stream. The second bit
of the H-Byte is 0 for the *first* value of a measurement cycle (the primary
distance value) and 1 for every subsequent value in that same cycle. This
is the only framing the protocol has -- there is no length field or
checksum -- so a decoder must track this "first" flag to find cycle
boundaries.

A measurement cycle always starts with the primary distance value
(selected by ``MEASPEAK``: DISTA/DIST1/DISTL) followed by whichever
additional values were selected with ``OUTADD_RS422``, always in this
fixed order: SHUTTER, COUNTER, TIMESTAMP, INTENSITY, STATE, DIST_RAW.
TIMESTAMP occupies two consecutive 18-bit words (low word, then high word).
"""

from __future__ import annotations

from dataclasses import dataclass, field

# Order mandated by the OUTADD_RS422 command grammar:
#   OUTADD_RS422 NONE|([SHUTTER][COUNTER][TIMESTAMP][INTENSITY][STATE][DIST_RAW])
ADDITIONAL_FIELD_ORDER: tuple[str, ...] = (
    "SHUTTER",
    "COUNTER",
    "TIMESTAMP",
    "INTENSITY",
    "STATE",
    "DIST_RAW",
)

# Number of 18-bit words each field occupies on the wire.
FIELD_SLOTS: dict[str, int] = {
    "SHUTTER": 1,
    "COUNTER": 1,
    "TIMESTAMP": 2,
    "INTENSITY": 1,
    "STATE": 1,
    "DIST_RAW": 1,
}

PRIMARY_FIELDS: tuple[str, ...] = ("DISTA", "DIST1", "DISTL")

# Sentinel raw distance values that carry a status/error meaning instead of
# an actual distance (manual, 8.4 "Additional information transmitted in the
# distance value").
DISTANCE_STATUS_VALUES: dict[int, str] = {
    262075: "data amount too big for selected baud rate",
    262076: "no peak available",
    262077: "peak before the measurement range (MR)",
    262078: "peak behind the measurement range (MR)",
    262080: "measurement can not be evaluated, global error",
    262081: "peak is too large",
    262082: "Laser is off",
}

_LED_STATES = {0: "off", 1: "green", 2: "red", 3: "yellow"}


def decode_distance(raw: int, measuring_range_mm: float, mastered: bool) -> tuple[float | None, str | None]:
    """Convert a raw 16/18-bit distance word into millimetres.

    Returns ``(distance_mm, status)``. If the raw value is one of the
    reserved status/error codes, ``distance_mm`` is ``None`` and ``status``
    describes the condition (see :data:`DISTANCE_STATUS_VALUES`).
    """
    status = DISTANCE_STATUS_VALUES.get(raw)
    if status is not None:
        return None, status
    offset = 51 if mastered else 1
    distance_mm = (1.0 / 100.0) * ((102.0 / 65520.0) * raw - offset) * measuring_range_mm
    return distance_mm, None


def decode_shutter(raw: int) -> float:
    """Exposure time in microseconds."""
    return raw / 10.0


def decode_intensity(raw: int) -> float:
    """Intensity in percent."""
    return (25.0 / 16368.0) * raw


def decode_timestamp(lo: int, hi: int) -> float:
    """Sensor timestamp in milliseconds (wraps at ~11h55m49.67s)."""
    return (65536 * hi + lo) / 100.0


@dataclass(frozen=True)
class SensorStatus:
    """Decoded STATE word (manual, 8.4 "Sensor status")."""

    raw: int
    peak_starts_before_roi: bool
    peak_ends_after_roi: bool
    no_peak_found: bool
    distance_before_smr: bool
    distance_after_emr: bool
    triggered: bool
    led: str  # "off" | "green" | "red" | "yellow"

    @classmethod
    def decode(cls, raw: int) -> "SensorStatus":
        led_code = (raw >> 16) & 0b11
        return cls(
            raw=raw,
            peak_starts_before_roi=bool(raw & (1 << 0)),
            peak_ends_after_roi=bool(raw & (1 << 1)),
            no_peak_found=bool(raw & (1 << 2)),
            distance_before_smr=bool(raw & (1 << 5)),
            distance_after_emr=bool(raw & (1 << 6)),
            triggered=bool(raw & (1 << 15)),
            led=_LED_STATES[led_code],
        )


@dataclass
class Measurement:
    """A single decoded measurement cycle from the RS422 binary stream."""

    t: float  # host receipt time, time.monotonic() seconds
    distance_mm: float | None
    distance_raw: int
    distance_status: str | None = None
    shutter_us: float | None = None
    counter: int | None = None
    timestamp_ms: float | None = None
    intensity_pct: float | None = None
    status: SensorStatus | None = None
    dist_raw_mm: float | None = None


class RS422FrameSync:
    """Byte-level synchronizer for the RS422 L/M/H-Byte preamble scheme.

    Feed it raw bytes as they arrive from the serial port; it yields
    ``(value, is_first)`` tuples for each fully decoded 18-bit word, where
    ``is_first`` marks the start of a new measurement cycle. Bytes that
    don't fit the expected preamble at the expected position are dropped
    and resynchronization is retried from the next byte, so the parser
    recovers automatically from any corruption or interleaved ASCII bytes.
    """

    def __init__(self) -> None:
        self._state = "L"
        self._low = 0
        self._mid = 0

    def feed(self, data: bytes) -> list[tuple[int, bool]]:
        out: list[tuple[int, bool]] = []
        for byte in data:
            out.extend(self._feed_byte(byte))
        return out

    def _feed_byte(self, byte: int) -> list[tuple[int, bool]]:
        # Loop so a byte rejected in one state can be retried in another
        # (e.g. a byte with preamble "00" arriving while we expected "01").
        while True:
            if self._state == "L":
                if (byte & 0xC0) == 0x00:
                    self._low = byte & 0x3F
                    self._state = "M"
                    return []
                return []  # noise, stay in "L" and wait for a valid L-Byte
            if self._state == "M":
                if (byte & 0xC0) == 0x40:
                    self._mid = byte & 0x3F
                    self._state = "H"
                    return []
                self._state = "L"
                continue  # retry this byte as a possible new L-Byte
            # self._state == "H"
            if (byte & 0x80) == 0x80:
                is_first = (byte & 0x40) == 0
                high = byte & 0x3F
                value = self._low | (self._mid << 6) | (high << 12)
                self._state = "L"
                return [(value, is_first)]
            self._state = "L"
            continue  # retry this byte as a possible new L-Byte


class MeasurementDecoder:
    """Groups synchronized 18-bit words into :class:`Measurement` objects.

    ``fields`` is the ordered list of value names for one measurement
    cycle, e.g. ``["DIST1", "TIMESTAMP", "INTENSITY"]`` as reported by
    ``GETOUTINFO_RS422``.
    """

    def __init__(self, fields: list[str], measuring_range_mm: float, is_mastered) -> None:
        self._measuring_range_mm = measuring_range_mm
        self._is_mastered = is_mastered
        self._slots: list[str] = []
        for name in fields:
            if name == "TIMESTAMP":
                self._slots.extend(("TIMESTAMP_LO", "TIMESTAMP_HI"))
            else:
                self._slots.append(name)
        self._buffer: list[int] = []
        self._buffer_t: float = 0.0

    def push(self, value: int, is_first: bool, t: float) -> Measurement | None:
        """Feed one decoded word; returns a completed Measurement, if any."""
        if is_first:
            result = self._finalize() if self._buffer else None
            self._buffer = [value]
            self._buffer_t = t
            return result
        self._buffer.append(value)
        return None

    def flush(self) -> Measurement | None:
        """Finalize whatever is currently buffered (e.g. when stopping)."""
        return self._finalize() if self._buffer else None

    def _finalize(self) -> Measurement | None:
        buf, self._buffer = self._buffer, []
        t = self._buffer_t
        if len(buf) != len(self._slots):
            # Lost sync or mid-stream reconfiguration; drop this cycle and
            # let the next "is_first" word re-establish alignment.
            return None
        values = dict(zip(self._slots, buf))
        distance_raw = buf[0]
        distance_mm, status = decode_distance(distance_raw, self._measuring_range_mm, self._is_mastered())
        measurement = Measurement(t=t, distance_mm=distance_mm, distance_raw=distance_raw, distance_status=status)
        if "SHUTTER" in values:
            measurement.shutter_us = decode_shutter(values["SHUTTER"])
        if "COUNTER" in values:
            measurement.counter = values["COUNTER"]
        if "TIMESTAMP_LO" in values:
            measurement.timestamp_ms = decode_timestamp(values["TIMESTAMP_LO"], values["TIMESTAMP_HI"])
        if "INTENSITY" in values:
            measurement.intensity_pct = decode_intensity(values["INTENSITY"])
        if "STATE" in values:
            measurement.status = SensorStatus.decode(values["STATE"])
        if "DIST_RAW" in values:
            dist_raw_mm, _ = decode_distance(values["DIST_RAW"], self._measuring_range_mm, self._is_mastered())
            measurement.dist_raw_mm = dist_raw_mm
        return measurement
