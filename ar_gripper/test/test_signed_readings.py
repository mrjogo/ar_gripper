"""Signed servo readings: load, speed and current carry a direction bit.

The SMS servo reports these registers as a size plus a direction bit (bit 10 for
load, bit 15 for speed and current), not two's complement. Read unsigned, a 4 %
push one way reads 106.4 %. These tests pin the decoding, and pin that
everything which judges a reading by its size (homing, the close-side stall
detector, the grasp state) behaves the same whichever way the servo pushes.
"""

import json
from pathlib import Path

import pytest
from ar_gripper.mock import checksum

SID = 1
OBSTRUCTION = 3000  # ticks; between the open (150) and closed (4095) extremes
GOLDEN = json.loads(
    (Path(__file__).parent / "fixtures" / "wire_traces_golden.json").read_text()
)


def _hex(trace):
    return [packet.hex() for packet in trace]


def _read_packet(addr, n):
    body = [SID, 4, 0x02, addr, n]
    return bytes([0xFF, 0xFF] + body + [checksum(body)])


def _write_word_packet(addr, value):
    body = [SID, 5, 0x03, addr, value & 0xFF, (value >> 8) & 0xFF]
    return bytes([0xFF, 0xFF] + body + [checksum(body)])


MOVING_SIGN_READ = _read_packet(0x42, 1)
HOLDING_TORQUE_WRITE = _write_word_packet(0x30, 100)  # 10 % at 0.1 %/LSB


def _moving_reads_after_holding_torque(trace):
    if HOLDING_TORQUE_WRITE not in trace:
        return None
    start = trace.index(HOLDING_TORQUE_WRITE) + 1
    return sum(1 for packet in trace[start:] if packet == MOVING_SIGN_READ)


@pytest.fixture
def make_servo(fake_serials, fast_clock):
    """A calibrated Gripper over a FakeServo configured for this test."""
    from ar_gripper.feetech import USB2FeetechDevice
    from ar_gripper.gripper import Gripper
    from ar_gripper.mock import FakeServo, make_ready

    def _make(**servo_kwargs):
        device = USB2FeetechDevice("/dev/fake")
        fake = fake_serials[-1]
        fake.servos[SID] = FakeServo(**servo_kwargs)
        gripper = Gripper(device, "primary", SID)
        make_ready(gripper, fake.servos[SID])
        fake.trace.clear()
        return gripper, fake.servos[SID], fake

    return _make


@pytest.mark.parametrize(
    "raw, bit, expected",
    [
        (0, 10, 0),
        (40, 10, 40),
        (1000, 10, 1000),
        (1024 + 40, 10, -40),  # the -4 % load once reported as 106.4 %
        (1024, 10, 0),
        (0x8000 + 100, 15, -100),
        (0x7FFF, 15, 0x7FFF),
    ],
)
def test_decode_sign_magnitude(raw, bit, expected):
    from ar_gripper.feetech import decode_sign_magnitude

    assert decode_sign_magnitude(raw, bit) == expected


def test_load_direction_bit_reads_negative(make_servo):
    gripper, servo, _ = make_servo()
    servo.load_sequence = [-4.0]
    assert gripper.servo.present_load == pytest.approx(-4.0)


def test_current_direction_bit_reads_negative(make_servo):
    gripper, servo, _ = make_servo()
    servo.current_value = -65.0
    assert gripper.servo.present_current == pytest.approx(-65.0)


def test_velocity_is_signed_steps_per_second(make_servo):
    gripper, servo, _ = make_servo()
    servo.reg[0x3A:0x3C] = bytes([100, 0x80])
    assert gripper.servo.present_velocity == -100
    servo.reg[0x3A:0x3C] = bytes([0xFC, 0x02])
    assert gripper.servo.present_velocity == 764


def test_voltage_reads_the_voltage_register(make_servo):
    gripper, servo, _ = make_servo()
    servo.reg[0x3A] = 0xFC  # speed register: not the voltage
    servo.reg[0x3E] = 121
    assert gripper.servo.present_voltage == pytest.approx(12.1)


@pytest.mark.parametrize(
    "percent, raw", [(2.3, 23), (6.0, 60), (0.7, 7), (100.0, 1000)]
)
def test_torque_limit_rounds_to_the_register(make_servo, percent, raw):
    """2.3 * 10 is 22.999...: truncating it wrote 2.2 %."""
    gripper, _, fake = make_servo()
    gripper.servo.torque_limit = percent
    assert _write_word_packet(0x30, raw) in fake.trace


def test_close_stall_fires_the_same_whichever_way_current_reads(make_servo):
    """The close-side detector compares sizes, so a negative current changes nothing.

    Same obstruction, same current model, mirrored sign: the holding torque must
    land at the same point in the wire trace as the positive case does in
    test_mock_motor_current.test_closing_onto_an_obstruction_stalls_at_it.
    """
    traces = []
    for sign in (1, -1):
        gripper, servo, fake = make_servo(
            travel_ticks_per_read=100, obstruction_ticks=OBSTRUCTION
        )
        servo.no_load_current_ma *= sign
        servo.current_per_load_ma *= sign
        assert gripper.goto_position(0, 50) is True
        assert gripper.servo.present_position == OBSTRUCTION
        assert _moving_reads_after_holding_torque(fake.trace) == 4
        traces.append(list(fake.trace))
    assert traces[0] == traces[1]


@pytest.mark.parametrize("sign", [1, -1])
def test_homing_is_the_same_whichever_way_load_reads(make_gripper, sign):
    """A mirrored load sequence writes exactly the golden calibration trace."""
    gripper, fake = make_gripper(
        servo_id=SID, load_sequence=[sign * v for v in (5, 15, 15, 0)]
    )
    fake.trace.clear()
    assert gripper.calibrate(jaws_empty=True).success is True
    assert _hex(fake.trace) == GOLDEN["ops"]["calibrate"]


def test_small_negative_load_at_rest_still_homes(make_gripper):
    """Read unsigned, -0.5 % was 102.9 %: homing saw "contact" and never closed."""
    gripper, fake = make_gripper(servo_id=SID, load_sequence=[-0.5, 15, 15, 0])
    fake.trace.clear()
    assert gripper.calibrate(jaws_empty=True).success is True
    goal_closed = bytes(
        [0xFF, 0xFF] + (body := [SID, 5, 0x03, 0x2A, 0xFF, 0x0F]) + [checksum(body)]
    )
    assert goal_closed in fake.trace


@pytest.mark.parametrize("effort_N", [41.6, -41.6])
def test_grasp_stall_does_not_depend_on_push_direction(effort_N):
    from ar_gripper.standalone import ARGripperStandalone

    state = ARGripperStandalone.derive_grasp_state(0.02, effort_N, 0.0, True)
    assert state.stalled is True
    assert (
        state.object_detection_status
        == ARGripperStandalone.OBJECT_DETECTION_DETECTED_CLOSING
    )


def test_negative_load_maps_to_negative_effort():
    from ar_gripper.standalone import ARGripperStandalone

    assert ARGripperStandalone.percent_to_effort(-4.0) == pytest.approx(-41.65)


def test_contact_one_count_under_the_limit_homes_in_one_close(make_gripper):
    """A stalled close reads the limit (-10.0 %); one count of sag must still count."""
    gripper, fake = make_gripper(servo_id=SID, load_sequence=[-9.9, 0])
    fake.trace.clear()
    assert gripper.calibrate(jaws_empty=True).success is True
    goal_closed = bytes(
        [0xFF, 0xFF] + (body := [SID, 5, 0x03, 0x2A, 0xFF, 0x0F]) + [checksum(body)]
    )
    assert fake.trace.count(goal_closed) == 1
