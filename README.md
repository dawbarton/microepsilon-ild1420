# microepsilon

A pyserial-based Python driver for the Micro-Epsilon optoNCDT **ILD1420**
laser displacement sensor, covering both the ASCII command interface and
the binary RS422 measurement data stream, plus a live Matplotlib
oscilloscope view.

Based on the sensor's serial interface manual (`ILD1420-serial-interface.pdf`,
Appendix A3 "ASCII Communication with Sensor") and the full manual
(`man--optoNCDT-1420--en.pdf`, chapter 8 "Digital Interfaces RS422").

## Install

```bash
uv sync
```

## Quick start

```python
from ild1420 import ILD1420

with ILD1420("/dev/tty.usbserial-010987") as sensor:
    print(sensor.info)              # parsed GETINFO reply
    print(sensor.measuring_range_mm)

    sensor.measrate(2)              # kHz: 0.25|0.5|1|2|4|8
    sensor.average("MEDIAN", 5)
    sensor.rs422_additional_values("TIMESTAMP", "INTENSITY")

    for m in sensor.measurements(max_count=100):
        print(m.t, m.distance_mm, m.intensity_pct)

    sensor.oscilloscope()           # live scrolling plot, blocks until closed
```

Or from the command line:

```bash
uv run main.py /dev/tty.usbserial-010987 --scope
```

## API shape

Every ASCII command from the manual is exposed as one method that mirrors
the device's own convention: call it with **no arguments to query** the
current value, or **with arguments to set** it. The sensor always echoes
back the resulting setting, which is what these methods return, e.g.:

```python
sensor.laser_power()          # -> "FULL"
sensor.laser_power("OFF")     # -> "OFF"
sensor.roi(0, 511)            # -> (0, 511)
sensor.trigger("SOFTWARE")
sensor.trigger_software()
```

Anything not wrapped explicitly can still be sent with the low-level
escape hatch, which handles error/warning parsing the same way:

```python
sensor.command("BASICSETTINGS", "STORE")
```

Method groups (see docstrings for the exact grammar and manual section):
general (`help`, `get_info`, `print_settings`, `reset`, `echo`, ...), user
level (`login`, `logout`, `user_level`, ...), triggering (`trigger`,
`trigger_at`, `trigger_count`, `trigger_software`, `mfi_level`),
interfaces (`baudrate`, `mfi_func`, `error_out1`, ...), setups
(`setdefault`, `basic_settings`, `meas_settings`), key function
(`key_func`, `key_lock`), analog scaling (`analog_scale`), measurement
(`target_mode`, `measpeak`, `measrate`, `laser_power`, `roi`, `average`,
`master`/`zero`/`unmaster`), and data output (`output`,
`output_reduce_device`, `output_reduce_count`, `out_hold`,
`rs422_additional_values`, `rs422_output_info`, `rs422_video_output`).

`IMPORT`/`EXPORT` (JSON setup transfer) aren't wrapped -- the manual
doesn't specify the transfer framing precisely enough to implement
reliably without hardware to test against; use `sensor.command(...)`
directly if you need them.

## Binary measurement stream

`sensor.measurements()` is a generator of `Measurement` objects
(`distance_mm`, `distance_raw`, `distance_status`, plus whichever of
`shutter_us`, `counter`, `timestamp_ms`, `intensity_pct`, `status`,
`dist_raw_mm` you selected via `rs422_additional_values(...)`). It:

1. Confirms the RS422 output composition with `GETOUTINFO_RS422`.
2. Switches to `OUTPUT RS422`.
3. Synchronizes to the wire format (see `ild1420/protocol.py`): each value
   is 18 bits across three bytes, and a 2-bit preamble per byte both
   identifies byte position (low/mid/high) and marks the start of each
   measurement cycle -- there's no length field or checksum, so the
   parser resynchronizes automatically from any corruption.
4. Restores `OUTPUT NONE` when the generator stops (exhausted, exception,
   `break`, or an optional `threading.Event`).

Because the ASCII and binary protocols share one wire, `sensor.command()`
raises `RuntimeError` while a `measurements()` generator is active --
configure everything beforehand.

`sensor.oscilloscope(field="distance_mm", window_seconds=5.0)` runs the
stream on a background thread and renders a scrolling, dark-themed live
plot with Matplotlib; closing the window stops the stream cleanly.

## Known limitations / assumptions

The serial-interface PDF has no physical sensor to test against, so a few
details are best-effort interpretations of the manual text:

- **`MASTERMV` grammar**: the manual prints `MASTERMV NONE|MASTER <MV>`,
  which is ambiguous between "`MASTER` then a value" and a three-way
  `NONE | MASTER | <MV>` alternative. This driver assumes the latter:
  `master()` sends `MASTERMV MASTER` (master to live value) or
  `MASTERMV <value>` (master to an explicit value); `unmaster()` sends
  `MASTERMV NONE`.
- **`GETOUTINFO_RS422` reply format**: the manual describes the reply as
  "lists all selected output data ... in the output sequence" without a
  worked example. The parser just extracts known field tokens from the
  reply text in order, so it tolerates either a single line or multiple
  lines.
- **`ECHO`** is switched `OFF` at connect time so replies are just the
  value echo + prompt; `ECHO ON`'s extra command-echo line isn't modeled.
- Video image bursts (`OUTVIDEO_RS422 VIDEO_RAW`) are not decoded by
  `measurements()` -- only the per-cycle scalar values are.
