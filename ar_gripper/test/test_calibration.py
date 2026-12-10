"""Start checks, locks, the calibration record, and calibrate -- every start state.

The states are the ones agreed for the driver (S1-S10):

* S1  never calibrated (no record)
* S2  calibrated, nothing changed, jaws empty
* S3  calibrated, object still held (servo driving a hold)
* S3b object clamped by friction only (torque off, no load): not visible, accepted
* S4  fingers moved while off, mesh intact
* S5  fingers refitted while off: declared by the person (nullify), not detected
* S6  teeth skipped: not designed for (a held object after a jam is S3)
* S7  finger service was the last thing done (the record was nullified)
* S8  position reads outside the stroke
* S9  servo fault, or servo not answering
* S10 servo replaced or its zero rewritten elsewhere

All against the in-memory Feetech bus, no ROS, no hardware.
"""

import json

import pytest

from ar_gripper.calibration import (
    CalibrationRecord,
    CalibrationStore,
    LockReason,
    StartCheckReport,
)
from ar_gripper.feetech import USB2FeetechDevice
from ar_gripper.gripper import Gripper
from ar_gripper.mock import FakeServo, valid_record_for

SID = 0  # the servo answers as ID 0 on the real gripper
TORQUE_SWITCH = 0x28
STATUS = 0x41
OVERLOAD = 1 << 5
OVERHEAT = 1 << 2


def _writes(fake):
    return [p for p in fake.trace if len(p) > 4 and p[4] == 0x03]


def _write_addresses(fake):
    return [p[5] for p in _writes(fake)]


@pytest.fixture
def rig(fake_serials, fast_clock, tmp_path):
    """Build a Gripper with a file-backed record over a configurable FakeServo.

    ``rig(record=..., **servo_kwargs)``: ``record`` is ``"valid"`` (matching the
    servo), ``None`` (no file), or a ``CalibrationRecord``. ``setup(servo)`` runs
    before the gripper is built, to put the servo in the state under test.
    Returns ``(gripper, servo, fake, store)``; the trace is cleared, so it
    holds exactly what the code under test put on the bus.
    """

    def _make(record="valid", setup=None, **servo_kwargs):
        device = USB2FeetechDevice("/dev/fake")
        fake = fake_serials[-1]
        servo = FakeServo(**servo_kwargs)
        fake.servos[SID] = servo
        if setup is not None:
            setup(servo)
        store = CalibrationStore(str(tmp_path / "primary_calibration.json"))
        if record == "valid":
            store.save(valid_record_for(servo))
        elif record is not None:
            store.save(record)
        gripper = Gripper(device, "primary", SID, store=store)
        fake.trace.clear()
        return gripper, servo, fake, store

    return _make


def _hold(servo, load=-10.0, goal=4095, present=1501):
    """The servo as found holding a bottle (bench, 2026-12-09)."""
    servo.reg[TORQUE_SWITCH] = 1
    servo.load_sequence = [load]
    servo.present_position_value = present
    servo.reg[0x2A] = goal & 0xFF
    servo.reg[0x2B] = (goal >> 8) & 0x7F


# --------------------------------------------------------------------------- #
# The start states
# --------------------------------------------------------------------------- #
def test_s1_no_record_locks_not_calibrated_and_writes_nothing(rig):
    gripper, _servo, fake, store = rig(record=None)
    report = gripper.start_checks()
    assert report.lock.reason is LockReason.NOT_CALIBRATED
    assert report.lock.reason.way_out == "calibrate"
    assert gripper.calibrated is False
    assert _writes(fake) == []
    assert store.load() is None


def test_s2_valid_record_is_ready_and_nothing_moves(rig):
    gripper, _servo, fake, _store = rig()
    report = gripper.start_checks()
    assert report.ready and gripper.lock is None and gripper.calibrated
    assert [c.passed for c in report.checks] == [True] * 6
    # No goal, no torque switch, no torque limit: nothing that moves anything.
    assert not {0x2A, TORQUE_SWITCH, 0x30} & set(_write_addresses(fake))


def test_s2_a_configured_servo_gets_no_eeprom_writes(rig):
    # The mock holds what the bench servo reads back, e.g. protection_time
    # register 30 (10 ms units) for the configured 300 ms: an unchanged
    # configuration must not rewrite EEPROM at every start.
    gripper, _servo, fake, _store = rig()
    assert gripper.start_checks().ready
    eeprom = {0x10, 0x18, 0x21, 0x22, 0x23, 0x24}
    assert not eeprom & set(_write_addresses(fake))


def test_s3_a_one_count_load_at_rest_is_not_a_hold(rig):
    gripper, _servo, _fake, _store = rig(setup=lambda s: _hold(s, load=0.1))
    report = gripper.start_checks()
    assert report.ready, report.lines()


def test_s3_a_load_at_the_threshold_is_a_hold(rig):
    gripper, _servo, _fake, _store = rig(setup=lambda s: _hold(s, load=-1.0))
    assert gripper.start_checks().lock.reason is LockReason.HOLDING_AT_START


def test_s3_holding_at_start_locks_and_leaves_the_servo_exactly_as_found(rig):
    gripper, servo, fake, store = rig(setup=_hold)
    report = gripper.start_checks()
    assert report.lock.reason is LockReason.HOLDING_AT_START
    assert "load -10.0, -10.0, -10.0 %" in report.lock.detail
    assert _writes(fake) == []  # not one write: torque left exactly as found
    assert servo.reg[TORQUE_SWITCH] == 1
    assert gripper.calibrated is True  # calibration kept
    assert store.load().valid is True


def _closed_empty(servo, loads=(-6.2, 0.0, 0.0, 5.4, 5.4)):
    """Closed with nothing in the jaws, torque on, as read off the bench."""
    servo.reg[TORQUE_SWITCH] = 1
    servo.load_sequence = list(loads)
    servo.present_position_value = 4094
    servo.reg[0x2A] = 4095 & 0xFF
    servo.reg[0x2B] = (4095 >> 8) & 0x7F


def test_s3_closed_and_empty_with_torque_on_is_not_a_hold(rig):
    """Bench: loads -6.2, 0, 0, +5.4, +5.4 % at 4094 against a goal of 4095."""
    gripper, _servo, _fake, _store = rig(setup=_closed_empty)
    report = gripper.start_checks()
    assert report.ready, report.lines()


def test_s3_steady_load_at_the_goal_is_not_a_hold(rig):
    """Even three same-sign reads past the threshold: the goal is reached."""
    gripper, _servo, _fake, _store = rig(
        setup=lambda s: _closed_empty(s, loads=(5.4, 5.4, 5.4))
    )
    assert gripper.start_checks().ready


def test_s3_a_load_that_changes_sign_is_not_a_hold(rig):
    gripper, _servo, _fake, _store = rig(
        setup=lambda s: _hold(s) or setattr(s, "load_sequence", [-10.0, 10.0, -10.0])
    )
    assert gripper.start_checks().ready


def test_calibrate_is_allowed_closed_and_empty_with_torque_on(rig):
    gripper, _servo, _fake, _store = rig(setup=_closed_empty)
    gripper.start_checks()
    result = gripper.calibrate(jaws_empty=True)
    assert "driving a hold" not in result.message


def test_s3_holding_is_checked_before_the_record(rig):
    gripper, _servo, _fake, _store = rig(record=None, setup=_hold)
    assert gripper.start_checks().lock.reason is LockReason.HOLDING_AT_START


def test_s3_acknowledge_keeps_calibration_and_opens_the_regular_channel(rig):
    """A crashed stack restarts and puts the bottle down in a controlled way."""
    gripper, servo, fake, _store = rig(setup=_hold)
    gripper.start_checks()
    accepted, message = gripper.acknowledge("holding at start")
    assert accepted, message
    assert gripper.lock is None and gripper.calibrated
    assert servo.reg[TORQUE_SWITCH] == 1  # still holding
    assert gripper.goto_position(100, 50) is True  # and the regular channel works


def test_s3_acknowledge_without_a_record_lands_in_not_calibrated(rig):
    gripper, _servo, _fake, _store = rig(record=None, setup=_hold)
    gripper.start_checks()
    accepted, message = gripper.acknowledge("holding at start")
    assert accepted
    assert gripper.lock.reason is LockReason.NOT_CALIBRATED
    assert "not calibrated" in message


def test_s3_leaving_by_a_maintenance_action_nullifies(rig):
    gripper, _servo, _fake, store = rig(setup=_hold)
    gripper.start_checks()
    gripper.maintenance_release()
    assert gripper.lock.reason is LockReason.NOT_CALIBRATED
    assert gripper.calibrated is False
    assert store.load().valid is False


def test_s3b_friction_clamp_with_torque_off_is_not_seen(rig):
    """Accepted limit: a gripper that lost power exerts no force to detect."""

    def clamped(servo):
        servo.reg[TORQUE_SWITCH] = 0
        servo.present_position_value = 1500

    gripper, _servo, _fake, _store = rig(setup=clamped)
    assert gripper.start_checks().ready


def test_torque_on_with_no_load_is_not_a_hold(rig):
    """Idle with torque on reads load 0 on every read (bench)."""

    def idle(servo):
        servo.reg[TORQUE_SWITCH] = 1
        servo.load_sequence = [0.0]

    gripper, _servo, _fake, _store = rig(setup=idle)
    assert gripper.start_checks().ready


@pytest.mark.parametrize("position", [150, 1200, 2500, 4095, 4146])
def test_s4_a_moved_position_alone_never_locks(rig, position):
    def moved(servo):
        servo.present_position_value = position

    gripper, _servo, _fake, _store = rig(setup=moved)
    assert gripper.start_checks().ready


def test_s7_nullify_marks_the_record_invalid_now_and_keeps_its_values(rig):
    gripper, _servo, _fake, store = rig()
    gripper.start_checks()
    before = store.load()
    gripper.nullify("finger swap")
    after = store.load()
    assert after.valid is False and "finger swap" in after.note
    assert after.closed_stop_ticks == before.closed_stop_ticks
    assert after.zero_offset == before.zero_offset
    assert gripper.lock.reason is LockReason.NOT_CALIBRATED


def test_s7_next_start_after_a_nullify_is_not_calibrated(rig):
    record = valid_record_for(FakeServo()).nullified("finger service open drive")
    gripper, _servo, _fake, _store = rig(record=record)
    report = gripper.start_checks()
    assert report.lock.reason is LockReason.NOT_CALIBRATED
    assert "nullified by finger service" in report.lock.detail


@pytest.mark.parametrize("position", [-48, 4344, 9000])
def test_s8_out_of_range_nullifies_and_locks(rig, position):
    def outside(servo):
        servo.present_position_value = position

    gripper, _servo, fake, store = rig(setup=outside)
    report = gripper.start_checks()
    assert report.lock.reason is LockReason.POSITION_OUT_OF_RANGE
    assert report.nullify
    assert store.load().valid is False
    assert gripper.calibrated is False
    assert _writes(fake) == []


@pytest.mark.parametrize("position", [-47, 4343])
def test_s8_the_margin_is_five_percent_of_the_stroke(rig, position):
    def edge(servo):
        servo.present_position_value = position

    gripper, _servo, _fake, _store = rig(setup=edge)
    assert gripper.start_checks().ready


@pytest.mark.parametrize(
    "where", ["status", "reply"], ids=["status register", "reply error byte"]
)
def test_s9_servo_fault_locks_keeps_calibration_writes_nothing(rig, where):
    def faulted(servo):
        if where == "status":
            servo.reg[STATUS] = OVERLOAD
        else:
            servo.error_byte = OVERLOAD

    gripper, _servo, fake, store = rig(setup=faulted)
    report = gripper.start_checks()
    assert report.lock.reason is LockReason.SERVO_FAULT
    assert "overload" in report.lock.detail
    assert _writes(fake) == []
    assert store.load().valid is True
    assert gripper.calibrated is True


def test_s9_fault_ranks_above_no_record(rig):
    gripper, _servo, _fake, _store = rig(
        record=None, setup=lambda s: s.reg.__setitem__(STATUS, OVERHEAT)
    )
    assert gripper.start_checks().lock.reason is LockReason.SERVO_FAULT


def test_s9_acknowledge_is_refused_until_the_fault_clears(rig):
    gripper, servo, _fake, _store = rig(
        setup=lambda s: s.reg.__setitem__(STATUS, OVERLOAD)
    )
    gripper.start_checks()
    accepted, message = gripper.acknowledge("servo fault")
    assert not accepted and "has not cleared" in message
    assert gripper.lock.reason is LockReason.SERVO_FAULT
    servo.reg[STATUS] = 0
    accepted, message = gripper.acknowledge("servo fault")
    assert accepted and gripper.lock is None, message


def test_s9_not_answering_locks_and_the_driver_stays_up(rig):
    gripper, servo, _fake, store = rig(setup=lambda s: setattr(s, "answering", False))
    report = gripper.start_checks()
    assert report.lock.reason is LockReason.SERVO_NOT_ANSWERING
    assert store.load().valid is True
    assert not gripper.acknowledge("servo not answering")[0]
    servo.answering = True
    accepted, _message = gripper.acknowledge("servo not answering")
    assert accepted and gripper.lock is None


def test_s9_dropping_off_the_bus_while_configuring_locks_not_ready(rig):
    from ar_gripper.feetech import CommunicationError

    gripper, servo, _fake, _store = rig()

    def drop_off():
        servo.answering = False
        raise CommunicationError("no reply")

    gripper._configure_servo = drop_off
    report = gripper.start_checks()
    assert report.ready  # every read-only check passed ...
    assert (
        gripper.lock.reason is LockReason.SERVO_NOT_ANSWERING
    )  # ... the write did not
    assert "writing the configuration" in gripper.lock.detail


def test_s10_a_different_zero_offset_nullifies_servo_changed(rig):
    record = valid_record_for(FakeServo())
    record.zero_offset = -277
    gripper, _servo, _fake, store = rig(record=record)
    report = gripper.start_checks()
    assert report.lock.reason is LockReason.SERVO_CHANGED
    assert "zero offset 0 (record -277)" in report.lock.detail
    assert store.load().valid is False


def test_s10_different_model_bytes_nullify_servo_changed(rig):
    record = valid_record_for(FakeServo())
    record.model = [2, 54, 0, 6, 99]
    gripper, _servo, _fake, _store = rig(record=record)
    assert gripper.start_checks().lock.reason is LockReason.SERVO_CHANGED


# --------------------------------------------------------------------------- #
# Locks and the two channels
# --------------------------------------------------------------------------- #
def test_the_regular_channel_refuses_while_locked(rig):
    gripper, _servo, fake, _store = rig(record=None)
    gripper.start_checks()
    fake.trace.clear()
    assert gripper.goto_position(50, 50) is False
    assert gripper.goto_position(50, 0) is False  # a release too
    assert fake.trace == []


def test_a_gripper_is_locked_until_its_start_checks_have_run(rig):
    gripper, _servo, fake, _store = rig()
    assert gripper.locked and "have not run" in gripper.lock.detail
    assert gripper.goto_position(50, 50) is False
    assert fake.trace == []


@pytest.mark.parametrize(
    "reason, expected",
    [
        ("not calibrated", "cleared only by a calibration"),
        ("servo fault", "the lock in force is"),
        ("bogus", "unknown lock reason"),
    ],
)
def test_acknowledge_must_name_the_lock_in_force_and_one_it_can_clear(
    rig, reason, expected
):
    gripper, _servo, _fake, _store = rig(record=None)
    gripper.start_checks()
    accepted, message = gripper.acknowledge(reason)
    assert not accepted and expected in message
    assert gripper.lock.reason is LockReason.NOT_CALIBRATED


def test_acknowledge_with_nothing_locked_is_refused(rig):
    gripper, _servo, _fake, _store = rig()
    gripper.start_checks()
    assert gripper.acknowledge("holding at start") == (
        False,
        "nothing to acknowledge: the gripper is ready",
    )


def test_a_fault_while_running_latches_and_is_reported_not_raised(make_standalone):
    sa, fake, _path = make_standalone()
    sa.get_state()
    fake.servo(1).error_byte = OVERLOAD
    state = sa.get_state()
    assert state["locked"] and state["lock_reason"] == "servo fault"
    assert state["calibrated"] is True
    fake.servo(1).error_byte = 0
    accepted, message = sa.acknowledge("servo fault")
    assert accepted and sa.lock is None, message


def test_a_runtime_fault_acknowledge_does_not_trip_the_hold_check(make_standalone):
    """A running driver knows it commanded the hold it is in."""
    sa, fake, _path = make_standalone()
    servo = fake.servo(1)
    _hold(servo, present=1500)
    servo.reg[STATUS] = OVERLOAD
    sa.get_state()
    servo.reg[STATUS] = 0
    accepted, _message = sa.acknowledge("servo fault")
    assert accepted and sa.lock is None


def test_maintenance_move_works_while_locked_and_nullifies(rig):
    gripper, servo, _fake, store = rig(record=None)
    gripper.start_checks()
    outcome = gripper.maintenance_move(3000, 10, wait_s=1.0)
    assert outcome["position_ticks"] == 3000 and outcome["stopped"] is True
    assert gripper.lock.reason is LockReason.NOT_CALIBRATED
    assert "maintenance move" in gripper.lock.detail


def test_maintenance_move_rejects_out_of_range_arguments(rig):
    gripper, _servo, _fake, _store = rig()
    with pytest.raises(ValueError):
        gripper.maintenance_move(5000, 10)
    with pytest.raises(ValueError):
        gripper.maintenance_move(2000, 0)


# --------------------------------------------------------------------------- #
# Calibrate: measure first, commit last
# --------------------------------------------------------------------------- #
def _with_stop(stop=4146):
    return dict(travel_ticks_per_read=400, obstruction_ticks=stop)


def test_calibrate_without_a_record_needs_the_jaws_empty_statement(rig):
    gripper, _servo, fake, _store = rig(record=None, **_with_stop())
    gripper.start_checks()
    fake.trace.clear()
    result = gripper.calibrate()
    assert not result and "jaws_empty" in result.message
    assert _writes(fake) == []  # refused before anything moved


def test_calibrate_first_time_records_the_stop(rig):
    gripper, servo, _fake, store = rig(record=None, **_with_stop())
    gripper.start_checks()
    result = gripper.calibrate(jaws_empty=True)
    assert result, result.message
    assert [line.split(" ")[0] for line in result.steps] == [
        "1/6",
        "2/6",
        "3/6",
        "4/6",
        "5/6",
        "6/6",
    ]
    record = store.load()
    assert record.valid and record.closed_stop_ticks == 4146
    assert record.zero_offset == servo.zero_offset
    assert gripper.lock is None
    assert servo.present_position_value == Gripper._POSITION_MIN
    # And the next start finds it.
    assert gripper.start_checks().ready


def test_calibrate_accepts_a_stop_where_the_record_says(rig):
    gripper, _servo, _fake, store = rig(**_with_stop())
    gripper.start_checks()
    result = gripper.calibrate()
    assert result, result.message
    assert "plausible" in result.steps[3]
    assert store.load().valid


def test_calibrate_rejects_a_stop_on_something_in_the_jaws_and_changes_nothing(rig):
    gripper, servo, fake, store = rig(**_with_stop())
    gripper.start_checks()
    before = store.load()
    offset_before = list(servo.reg[0x1F:0x21])
    servo.obstruction_ticks = 2500  # a bottle between the fingers
    result = gripper.calibrate()
    assert not result
    assert "something is in the jaws" in result.message
    assert "zero is back exactly as it was" in result.message
    assert list(servo.reg[0x1F:0x21]) == offset_before
    assert servo.reg[TORQUE_SWITCH] == 0  # released
    assert store.load() == before  # record untouched
    assert gripper.lock is None and gripper.calibrated  # as it was


def test_calibrate_a_refused_stop_is_accepted_on_the_jaws_empty_statement(rig):
    """After a finger refit the stop can move; the person says the jaws are empty."""
    gripper, servo, _fake, store = rig(**_with_stop())
    gripper.start_checks()
    servo.obstruction_ticks = 4146 + 400
    result = gripper.calibrate(jaws_empty=True)
    assert result, result.message
    assert "accepted on the statement" in result.steps[3]
    assert store.load().valid


def test_calibrate_is_checked_against_a_nullified_record(rig):
    """A nullified record keeps its values so the next calibration is checked."""
    gripper, servo, _fake, _store = rig(**_with_stop())
    gripper.start_checks()
    gripper.nullify("maintenance start")
    servo.obstruction_ticks = 2500
    result = gripper.calibrate()
    assert not result and "something is in the jaws" in result.message


def test_calibrate_is_refused_while_driving_a_hold(rig):
    gripper, _servo, fake, _store = rig(setup=_hold)
    gripper.start_checks()
    fake.trace.clear()
    result = gripper.calibrate(jaws_empty=True)
    assert not result and "driving a hold" in result.message
    assert _writes(fake) == []


def test_calibrate_is_refused_on_a_fault(rig):
    gripper, _servo, fake, _store = rig(
        setup=lambda s: s.reg.__setitem__(STATUS, OVERLOAD)
    )
    gripper.start_checks()
    fake.trace.clear()
    result = gripper.calibrate(jaws_empty=True)
    assert not result and "fault" in result.message
    assert _writes(fake) == []


def test_calibrate_that_finds_no_stop_restores_and_stays_locked(rig):
    gripper, servo, _fake, store = rig(record=None)  # no obstruction, no load
    gripper.start_checks()
    offset_before = list(servo.reg[0x1F:0x21])
    result = gripper.calibrate(jaws_empty=True)
    assert not result and "no stop found" in result.message
    assert list(servo.reg[0x1F:0x21]) == offset_before
    assert gripper.lock.reason is LockReason.NOT_CALIBRATED
    assert store.load() is None


def test_calibrate_clears_a_servo_changed_lock(rig):
    record = valid_record_for(FakeServo())
    record.zero_offset = -277
    gripper, _servo, _fake, store = rig(record=record, **_with_stop())
    assert gripper.start_checks().lock.reason is LockReason.SERVO_CHANGED
    result = gripper.calibrate(jaws_empty=True)
    assert result, result.message
    assert gripper.lock is None and store.load().valid


# --------------------------------------------------------------------------- #
# The record and the register codecs
# --------------------------------------------------------------------------- #
def test_record_round_trips_through_its_file(tmp_path):
    store = CalibrationStore(str(tmp_path / "x" / "c.json"))
    record = CalibrationRecord(True, 4146, -277, [2, 54, 0, 6, 24], "t", "calibrate")
    store.save(record)
    assert store.load() == record
    assert json.loads((tmp_path / "x" / "c.json").read_text())["zero_offset"] == -277
    assert [p.name for p in (tmp_path / "x").iterdir()] == ["c.json"]  # no temp left


def test_memory_store_writes_no_file(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    store = CalibrationStore(None)
    store.save(CalibrationRecord(True, 1, 2))
    assert store.load().closed_stop_ticks == 1
    assert list(tmp_path.iterdir()) == []


@pytest.mark.parametrize("value", [-2047, -277, -1, 0, 1, 277, 2047])
def test_zero_offset_register_round_trips(rig, value):
    """The setter used to write two's complement low bits: -277 read back -1003."""
    gripper, _servo, _fake, _store = rig()
    gripper.servo.position_correction = value
    assert gripper.servo.position_correction == value


def test_zero_offset_matches_the_bench_reading(rig):
    """Bench, 2026-12-09: raw 2325 (0x0915) decodes to -277."""
    gripper, servo, _fake, _store = rig()
    servo.reg[0x1F], servo.reg[0x20] = 0x15, 0x09
    assert gripper.servo.position_correction == -277
    assert gripper.servo.position_correction_raw == [0x15, 0x09]


def test_report_lines_are_one_per_check_then_the_verdict(rig):
    gripper, _servo, _fake, _store = rig(record=None)
    report = gripper.start_checks()
    assert isinstance(report, StartCheckReport)
    lines = report.lines()
    assert lines[0].startswith("[ok  ] 1. servo answers")
    assert lines[3].startswith("[TRIP] 4. calibration record")
    assert lines[-1] == "=> LOCKED: not calibrated: no record (way out: calibrate)"


# --------------------------------------------------------------------------- #
# What survives a servo power cycle
# --------------------------------------------------------------------------- #
LOCK = 0x37


def _limits(servo):
    return (
        servo.reg[0x09] | servo.reg[0x0A] << 8,
        servo.reg[0x0B] | servo.reg[0x0C] << 8,
    )


def test_a_plain_write_to_the_eeprom_area_is_lost_at_power_cycle():
    """The mock models the bench: written with the lock set, gone after."""
    servo = FakeServo()
    servo.write(0x09, [0, 0])
    assert _limits(servo)[0] == 0
    servo.power_cycle()
    assert _limits(servo)[0] == 150


def test_calibration_survives_a_power_cycle(rig):
    gripper, servo, fake, _store = rig(record=None, **_with_stop())
    gripper.start_checks()
    assert gripper.calibrate(jaws_empty=True), "calibrate failed"
    offset = servo.zero_offset
    servo.power_cycle()
    assert _limits(servo) == (Gripper._POSITION_MIN, Gripper._POSITION_MAX)
    assert servo.zero_offset == offset
    assert gripper.start_checks().ready


def test_a_ready_start_puts_back_a_lost_open_limit_and_stores_it(rig):
    def lost(servo):
        servo._set_word(0x09, 0)  # what the bench read after a power cycle

    gripper, servo, fake, _store = rig(setup=lost)
    assert gripper.start_checks().ready
    assert _limits(servo)[0] == Gripper._POSITION_MIN
    writes = [(p[5], list(p[6:-1])) for p in _writes(fake)]
    i = writes.index((0x09, [150, 0]))
    assert writes[i - 1] == (LOCK, [0]) and writes[i + 1] == (LOCK, [1])
    servo.power_cycle()
    assert _limits(servo)[0] == Gripper._POSITION_MIN


def test_a_ready_start_with_the_limits_in_place_writes_no_lock(rig):
    gripper, _servo, fake, _store = rig()
    assert gripper.start_checks().ready
    assert LOCK not in _write_addresses(fake)


def test_a_rejected_calibration_restores_a_zero_that_survives_power_cycle(rig):
    gripper, servo, _fake, _store = rig(**_with_stop())
    gripper.start_checks()
    offset_before = servo.zero_offset
    servo.obstruction_ticks = 2500  # a bottle between the fingers
    assert not gripper.calibrate()
    servo.power_cycle()
    assert servo.zero_offset == offset_before
    assert _limits(servo) == (Gripper._POSITION_MIN, Gripper._POSITION_MAX)
    assert gripper.start_checks().lock is None
