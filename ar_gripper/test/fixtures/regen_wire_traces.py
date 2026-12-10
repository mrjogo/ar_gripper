"""Recapture the two wire-trace goldens whose behaviour changed on purpose.

    python3 test/fixtures/regen_wire_traces.py

Rewrites ``construct`` (what bringing a gripper up puts on the bus: the
read-only start checks, then the configuration writes of a gripper found
ready) and ``ops.calibrate`` (a calibration with no record, on the statement
that the jaws are empty) in ``wire_traces_golden.json``. Every other golden is
left exactly as captured: a change there is a regression, not a recapture.
Run it only for a deliberate change to one of those two, and read the diff.
"""

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))

from ar_gripper import gripper as gripper_module  # noqa: E402
from ar_gripper.feetech import USB2FeetechDevice  # noqa: E402
from ar_gripper.gripper import Gripper  # noqa: E402
from ar_gripper.mock import (
    FakeTime,
    install_fake_serial,
    valid_record_for,
)  # noqa: E402


def _capture(sid, prepare, run):
    created, restore = install_fake_serial(None)
    original_time = gripper_module.time
    gripper_module.time = FakeTime()
    try:
        device = USB2FeetechDevice("/dev/fake")
        fake = created[-1]
        gripper = Gripper(device, "primary", sid)
        prepare(gripper, fake)
        fake.trace.clear()
        run(gripper)
        return [packet.hex() for packet in fake.trace]
    finally:
        gripper_module.time = original_time
        restore()


def main():
    path = HERE / "wire_traces_golden.json"
    golden = json.loads(path.read_text())
    sid = golden["servo_id"]

    golden["construct"] = _capture(
        sid,
        lambda g, fake: g.store.save(valid_record_for(fake.servo(sid))),
        lambda g: g.start_checks(),
    )

    def seed_homing(g, fake):
        fake.servo(sid).load_sequence = [5, 15, 15, 0]

    golden["ops"]["calibrate"] = _capture(
        sid, seed_homing, lambda g: g.calibrate(jaws_empty=True)
    )
    path.write_text(json.dumps(golden, indent=2) + "\n")
    print(
        f"rewrote construct ({len(golden['construct'])} packets) and "
        f"ops.calibrate ({len(golden['ops']['calibrate'])} packets)"
    )


if __name__ == "__main__":
    main()
