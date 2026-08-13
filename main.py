"""Quick CLI for exercising the ILD1420 driver.

Examples:
    uv run main.py /dev/tty.usbserial-010987
    uv run main.py /dev/tty.usbserial-010987 --scope
    uv run main.py /dev/tty.usbserial-010987 --scope --field intensity_pct
"""

import argparse

from ild1420 import ILD1420


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="serial port, e.g. /dev/tty.usbserial-010987")
    parser.add_argument("--baudrate", type=int, default=921600)
    parser.add_argument("--scope", action="store_true", help="open a live oscilloscope plot")
    parser.add_argument(
        "--field", default="distance_mm",
        help="value to plot/print: distance_mm, intensity_pct, shutter_us, ...",
    )
    parser.add_argument("--count", type=int, default=20, help="measurements to print when not using --scope")
    args = parser.parse_args()

    with ILD1420(args.port, baudrate=args.baudrate) as sensor:
        print(sensor)
        print("Sensor info:", sensor.info)

        if args.scope:
            if args.field == "intensity_pct":
                sensor.rs422_additional_values("INTENSITY")
            elif args.field == "shutter_us":
                sensor.rs422_additional_values("SHUTTER")
            sensor.oscilloscope(field=args.field)
        else:
            for measurement in sensor.measurements(max_count=args.count):
                print(f"{measurement.t:8.3f}s  {measurement.distance_mm} mm")


if __name__ == "__main__":
    main()
