"""Command-line maintenance for the AR gripper, without ROS.

One command per step, each printing what it read or did, line by line:

    # Read-only. Writes nothing to the servo or the record; nothing moves.
    python3 -m ar_gripper.gripper_check check

    # Mark the record invalid (use when maintenance starts). Nothing moves.
    python3 -m ar_gripper.gripper_check nullify

    # Home the gripper: measure first, commit last. MOVES THE FINGERS.
    python3 -m ar_gripper.gripper_check calibrate [--jaws-empty]

The serial bus has one owner at a time: stop the ROS driver first.

``check`` builds the gripper without its configuration writes and runs the
same six start checks the driver runs, so its output is exactly what the
driver would decide at start. It does not nullify anything even when a check
says the record is wrong; that is left to the driver (or ``nullify``).
"""

import argparse
import logging
import sys

from ar_gripper.calibration import CalibrationStore, run_start_checks
from ar_gripper.feetech import USB2FeetechDevice
from ar_gripper.gripper import Gripper
from ar_gripper.standalone import ARGripperStandalone


def _describe_record(record):
    if record is None:
        return "record: none"
    return (
        f"record: {'valid' if record.valid else 'NOT valid'} ({record.note}, "
        f"{record.time}), closed stop {record.closed_stop_ticks}, zero offset "
        f"{record.zero_offset}, model {' '.join(f'{b:02x}' for b in record.model)}"
    )


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="python3 -m ar_gripper.gripper_check", description=__doc__.split("\n")[0]
    )
    parser.add_argument("command", choices=("check", "nullify", "calibrate"))
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--id", type=int, default=0, help="servo ID (default 0)")
    parser.add_argument("--name", default="primary")
    parser.add_argument(
        "--record",
        default=ARGripperStandalone.DEFAULT_CALIBRATION_PATH,
        help="calibration record file; {name} is the gripper name",
    )
    parser.add_argument(
        "--jaws-empty",
        action="store_true",
        help="calibrate: state that nothing is between the fingers",
    )
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.WARNING, format="%(message)s")

    path = args.record.format(name=args.name)
    store = CalibrationStore(path)
    print(f"record file: {path}")
    print(_describe_record(store.load()))

    device = USB2FeetechDevice(args.port, baudrate=args.baud)
    if args.command == "check":
        gripper = Gripper(device, args.name, args.id, store=store)
        report = run_start_checks(
            gripper.servo,
            store.load(),
            open_ticks=Gripper._POSITION_MIN,
            stroke_ticks=Gripper._TOTAL_STEPS,
            margin_ticks=Gripper.RANGE_MARGIN_TICKS,
        )
        for line in report.lines():
            print(line)
        if report.nullify:
            print("(the driver would nullify the record on this result)")
        return 0 if report.ready else 1

    standalone = ARGripperStandalone(
        servo_id=args.id,
        name=args.name,
        device=device,
        calibration_path=path,
        start_checks=False,
    )
    if args.command == "nullify":
        standalone.nullify_calibration()
        print(_describe_record(store.load()))
        return 0

    for line in standalone.run_start_checks().lines():
        print(line)
    print("calibrating...")
    result = standalone.calibrate(jaws_empty=args.jaws_empty)
    for line in result.steps:
        print(line)
    print(("OK: " if result else "NOT CALIBRATED: ") + result.message)
    print(_describe_record(store.load()))
    return 0 if result else 1


if __name__ == "__main__":
    sys.exit(main())
