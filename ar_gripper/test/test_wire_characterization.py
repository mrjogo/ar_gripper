"""Level 2 (characterization): the unchanged feetech/gripper stack emits exactly
the golden byte traces captured from this branch's baseline.

These tests pin the *current* wire behaviour so the standalone layer can be
proven byte-identical against the same goldens (see test_standalone.py). They
exercise only ``ar_gripper.feetech`` / ``ar_gripper.gripper`` (no ROS).
``construct`` and ``ops.calibrate`` were recaptured when start-up became
read-only checks and calibration became measure-first
(fixtures/regen_wire_traces.py); the rest are the original captures.
"""

import json

import pytest
from conftest import FIXTURES_DIR

GOLDEN = json.loads((FIXTURES_DIR / "wire_traces_golden.json").read_text())
SID = GOLDEN["servo_id"]


def _hex(trace):
    return [packet.hex() for packet in trace]


def test_construction_puts_nothing_on_the_bus(make_gripper):
    """Building a Gripper reads nothing and writes nothing: no probe, no config."""
    _gripper, fake = make_gripper(servo_id=SID)
    assert fake.trace == []


def test_start_checks_and_configuration_trace(make_gripper):
    """The read-only start checks, then -- found ready -- the configuration.

    Reads only until the checks are done, and the configuration never writes
    the torque limit (the old start-up raised it to 100 % with the previous
    goal still standing, squeezing whatever was in the jaws).
    """
    _gripper, fake = make_gripper(servo_id=SID, calibrated=True)
    assert _hex(fake.trace) == GOLDEN["construct"]
    torque_limit_write = "ffff01050330"
    assert not any(p.startswith(torque_limit_write) for p in _hex(fake.trace))


@pytest.mark.parametrize("name", sorted(GOLDEN["reads"]))
def test_register_read_packets(make_gripper, name):
    """Each servo register read emits its exact golden request packet."""
    gripper, fake = make_gripper(servo_id=SID)
    fake.trace.clear()
    getattr(gripper.servo, name)
    assert _hex(fake.trace) == GOLDEN["reads"][name]


def test_release_trace(make_gripper):
    gripper, fake = make_gripper(servo_id=SID)
    fake.trace.clear()
    gripper.release()
    assert _hex(fake.trace) == GOLDEN["ops"]["release"]


def test_halt_trace(make_gripper):
    gripper, fake = make_gripper(servo_id=SID)
    fake.trace.clear()
    gripper.halt()
    assert _hex(fake.trace) == GOLDEN["ops"]["halt"]


def test_set_torque_trace(make_gripper):
    gripper, fake = make_gripper(servo_id=SID)
    fake.trace.clear()
    gripper.set_torque(50)
    assert _hex(fake.trace) == GOLDEN["ops"]["set_torque_50"]


def test_write_goal_position_trace(make_gripper):
    gripper, fake = make_gripper(servo_id=SID)
    fake.trace.clear()
    gripper.servo.goal_position = 2048
    assert _hex(fake.trace) == GOLDEN["ops"]["write_goal_2048"]


def test_open_trace(make_gripper):
    gripper, fake = make_gripper(servo_id=SID, calibrated=True)
    fake.trace.clear()
    gripper.open()
    assert _hex(fake.trace) == GOLDEN["ops"]["open"]


def test_goto_position_trace(make_gripper):
    gripper, fake = make_gripper(servo_id=SID, calibrated=True)
    fake.trace.clear()
    gripper.goto_position(50, 50)
    assert _hex(fake.trace) == GOLDEN["ops"]["goto_50_50"]


def test_calibrate_trace(make_gripper):
    gripper, fake = make_gripper(servo_id=SID, load_sequence=[5, 15, 15, 0])
    fake.trace.clear()
    assert gripper.calibrate(jaws_empty=True).success is True
    assert _hex(fake.trace) == GOLDEN["ops"]["calibrate"]
