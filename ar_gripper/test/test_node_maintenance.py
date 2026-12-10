"""The node's two channels: nothing moves at start, maintenance always works.

The regular channel (the gripper_cmd action) is locked whenever the gripper's
state is in doubt; the maintenance services are always advertised and always
work, and every one that moves or frees the fingers nullifies the calibration.
Finger service is part of the maintenance channel now, not a mode the driver
has to be restarted into.

The real ``ARGripperNode`` is built in-process over a FakeSerial and its
callbacks are driven directly -- the same harness test_node_parity.py uses. The
motions themselves are pinned at the ``Gripper`` level in test_finger_service.py
and test_calibration.py.
"""

import time as real_time

import pytest

rclpy = pytest.importorskip("rclpy")

SID = 1
GOAL_POSITION = 0x2A
TORQUE_SWITCH = 0x28
RESET_MIDPOINT = 128
TORQUE_OFF = 0

# The names an operator types into `ros2 service call`, which is the thing
# worth pinning: rclpy keeps the unexpanded "~/..." on the service object, so
# the test resolves it rather than asserting on the private form.
OPEN_SERVICE = "/ar_gripper/primary/finger_service_open"
CLOSE_SERVICE = "/ar_gripper/primary/finger_service_close"


def _writes(fake, servo_id=SID):
    out = []
    for packet in fake.trace:
        if len(packet) < 6 or packet[0] != 0xFF or packet[1] != 0xFF:
            continue
        if packet[2] != servo_id:
            continue
        instruction = packet[4 : 4 + (packet[3] - 1)]
        if not instruction or instruction[0] != 0x03:
            continue
        out.append((instruction[1], list(instruction[2:])))
    return out


def _moved(fake):
    """Any write that could have turned the motor."""
    return [
        (addr, data)
        for addr, data in _writes(fake)
        if addr == GOAL_POSITION or (addr == TORQUE_SWITCH and data == [RESET_MIDPOINT])
    ]


def _wait_for(predicate, timeout_s=10.0):
    deadline = real_time.monotonic() + timeout_s
    while real_time.monotonic() < deadline:
        if predicate():
            return True
        real_time.sleep(0.005)
    return False


MAINTENANCE_SERVICES = {
    f"/ar_gripper/primary/{name}"
    for name in (
        "calibrate",
        "acknowledge",
        "nullify_calibration",
        "maintenance_move",
        "maintenance_release",
        "finger_service_open",
        "finger_service_close",
        "describe",
    )
}


def _write_params(tmp_path, record_path):
    params = tmp_path / "params.yaml"
    params.write_text(
        "/**:\n"
        "  ros__parameters:\n"
        "    port: /dev/fake\n"
        '    baud: "115200"\n'
        "    grippers: '{\"primary\": [1]}'\n"
        f"    calibration_path: {record_path}\n"
    )
    return params


@pytest.fixture
def make_node(fake_serials, fast_clock, tmp_path):
    """Build a real ARGripperNode over FakeSerial. Yields a factory.

    ``calibrated`` writes a valid record for the fake servo first; ``setup``
    gets the FakeSerial's servo before the node is built.
    """
    import ar_gripper.scripts.ar_gripper as nodemod
    from ar_gripper.calibration import CalibrationStore
    from ar_gripper.mock import FakeServo, valid_record_for

    built = []

    def _make(calibrated=True, setup=None):
        record = tmp_path / "primary_calibration.json"
        if calibrated:
            CalibrationStore(str(record)).save(valid_record_for(FakeServo()))
        params = _write_params(tmp_path, record)
        if setup is not None:
            # The FakeSerial is only created when the node opens the device, so
            # the servo is set up through the factory's first-use hook.
            import ar_gripper.mock as mock

            original = mock.FakeSerial.servo

            def servo(self, servo_id):
                fresh = servo_id not in self.servos
                result = original(self, servo_id)
                if fresh:
                    setup(result)
                return result

            mock.FakeSerial.servo = servo
        rclpy.init(args=["--ros-args", "--params-file", str(params)])
        try:
            node = nodemod.ARGripperNode()
        finally:
            if setup is not None:
                mock.FakeSerial.servo = original
        built.append(node)
        return node, fake_serials[-1], record

    # A test that tears a node down itself drops it from here, so teardown does
    # not destroy it twice.
    _make.built = built

    yield _make
    for node in built:
        node._grippers[0].gripper.finger_service_open_stop()
        node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def _gripper(node):
    return node._grippers[0]


def _service_names(node):
    return {node.resolve_service_name(service.srv_name) for service in node.services}


# --------------------------------------------------------------------------- #
# Bring-up: nothing moves, whatever the state
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("calibrated", [True, False])
def test_startup_moves_nothing(make_node, calibrated):
    node, fake, _record = make_node(calibrated=calibrated)
    assert _moved(fake) == []
    assert _gripper(node).gripper.calibrated is calibrated


def test_startup_never_raises_the_torque_limit(make_node):
    node, fake, _record = make_node()
    assert 0x30 not in [addr for addr, _ in _writes(fake)]


def test_no_record_stays_up_locked_not_calibrated(make_node):
    """The driver no longer exits when it is not calibrated; it says so."""
    node, _fake, _record = make_node(calibrated=False)
    lock = _gripper(node).gripper.lock
    assert lock.reason.value == "not calibrated"


def test_a_servo_holding_at_start_locks_and_is_left_as_found(make_node):
    def holding(servo):
        servo.reg[TORQUE_SWITCH] = 1
        servo.load_sequence = [-10.0]

    node, fake, _record = make_node(setup=holding)
    assert _gripper(node).gripper.lock.reason.value == "holding at start"
    assert _writes(fake) == []


def test_the_maintenance_services_are_always_advertised(make_node):
    node, _fake, _record = make_node()
    assert MAINTENANCE_SERVICES <= _service_names(node)


# --------------------------------------------------------------------------- #
# The regular channel while locked
# --------------------------------------------------------------------------- #
def test_goals_are_rejected_while_locked(make_node):
    from control_msgs.action import GripperCommand
    from rclpy.action import GoalResponse

    node, _fake, _record = make_node(calibrated=False)
    assert _gripper(node)._goal_callback(GripperCommand.Goal()) == GoalResponse.REJECT


def test_goals_are_accepted_when_ready(make_node):
    from control_msgs.action import GripperCommand
    from rclpy.action import GoalResponse

    node, _fake, _record = make_node()
    assert _gripper(node)._goal_callback(GripperCommand.Goal()) == GoalResponse.ACCEPT


def test_gripper_state_carries_the_lock(make_node):
    node, _fake, _record = make_node(calibrated=False)
    captured = []
    node._gripper_state_pub.publish = lambda msg: captured.append(msg)
    node.publish_status()
    state = captured[-1]
    assert state.locked is True
    assert state.lock_reason == "not calibrated"
    assert state.calibrated is False


# --------------------------------------------------------------------------- #
# The maintenance services
# --------------------------------------------------------------------------- #
def test_calibrate_service_needs_the_jaws_empty_statement_without_a_record(make_node):
    from ar_gripper_interfaces.srv import Calibrate

    node, fake, _record = make_node(calibrated=False)
    fake.trace.clear()
    response = _gripper(node)._handle_calibrate(
        Calibrate.Request(), Calibrate.Response()
    )
    assert response.success is False
    assert "jaws_empty" in response.message
    assert _moved(fake) == []


def test_calibrate_service_with_jaws_empty_unlocks(make_node):
    from ar_gripper_interfaces.srv import Calibrate

    def homeable(servo):
        servo.load_sequence = [5, 15, 15, 0]

    node, _fake, record = make_node(calibrated=False, setup=homeable)
    request = Calibrate.Request()
    request.jaws_empty = True
    response = _gripper(node)._handle_calibrate(request, Calibrate.Response())
    assert response.success is True, response.message
    assert response.steps[0].startswith("1/6")
    assert _gripper(node).gripper.lock is None
    assert record.exists()


def test_acknowledge_service_clears_a_hold(make_node):
    from ar_gripper_interfaces.srv import Acknowledge

    def holding(servo):
        servo.reg[TORQUE_SWITCH] = 1
        servo.load_sequence = [-10.0]

    node, _fake, _record = make_node(setup=holding)
    request = Acknowledge.Request()
    request.reason = "holding at start"
    response = _gripper(node)._handle_acknowledge(request, Acknowledge.Response())
    assert response.success is True, response.message
    assert _gripper(node).gripper.lock is None
    assert _gripper(node).gripper.calibrated is True


def test_nullify_service_locks_and_invalidates_the_record(make_node):
    import json

    from std_srvs.srv import Trigger

    node, _fake, record = make_node()
    response = _gripper(node)._handle_nullify(Trigger.Request(), Trigger.Response())
    assert response.success is True
    assert json.loads(record.read_text())["valid"] is False
    assert _gripper(node).gripper.lock.reason.value == "not calibrated"


def test_maintenance_move_works_while_locked(make_node):
    from ar_gripper_interfaces.srv import MaintenanceMove

    node, _fake, _record = make_node(calibrated=False)
    request = MaintenanceMove.Request()
    request.goal_ticks = 3000
    request.torque = 10.0
    request.wait_s = 1.0
    response = _gripper(node)._handle_maintenance_move(
        request, MaintenanceMove.Response()
    )
    assert response.success is True, response.message
    assert response.position_ticks == 3000


def test_describe_lists_every_start_check(make_node):
    from std_srvs.srv import Trigger

    node, _fake, _record = make_node(calibrated=False)
    response = _gripper(node)._handle_describe(Trigger.Request(), Trigger.Response())
    assert "LOCKED: not calibrated" in response.message
    assert "[TRIP] 4. calibration record" in response.message


# --------------------------------------------------------------------------- #
# Finger service: the two motions, over the node's own callbacks
# --------------------------------------------------------------------------- #
def test_open_true_then_false_leaves_the_fingers_slack(make_node, frozen_clock):
    from std_srvs.srv import SetBool

    node, fake, record = make_node()
    gripper = _gripper(node)

    start = gripper._handle_finger_service_open(
        _set_bool(SetBool, True), SetBool.Response()
    )
    assert start.success is True
    assert _wait_for(lambda: _moved(fake))
    assert gripper.gripper.finger_service_open_active is True
    assert gripper.gripper.calibrated is False  # nullified as it started

    stop = gripper._handle_finger_service_open(
        _set_bool(SetBool, False), SetBool.Response()
    )
    assert stop.success is True
    assert gripper.gripper.finger_service_open_active is False
    assert _writes(fake)[-1] == (TORQUE_SWITCH, [TORQUE_OFF])
    assert stop.message


def test_close_returns_promptly_with_the_fingers_slack(make_node):
    """Nothing is driven, so this is a bus write and a read, not a wait."""
    from std_srvs.srv import Trigger

    node, fake, _record = make_node()
    gripper = _gripper(node)
    fake.trace.clear()  # drop bring-up traffic

    started = real_time.monotonic()
    response = gripper._handle_finger_service_close(
        Trigger.Request(), Trigger.Response()
    )
    elapsed = real_time.monotonic() - started

    assert response.success is True
    assert response.message
    assert elapsed < 0.5
    assert _moved(fake) == []  # no goal, no re-reference -- the pinion is free
    assert _writes(fake) == [(TORQUE_SWITCH, [TORQUE_OFF])]
    assert gripper.gripper.calibrated is False


def test_close_is_refused_while_the_open_drive_is_running(make_node, frozen_clock):
    from std_srvs.srv import SetBool, Trigger

    node, fake, _record = make_node()
    gripper = _gripper(node)

    gripper._handle_finger_service_open(_set_bool(SetBool, True), SetBool.Response())
    assert _wait_for(lambda: _moved(fake))

    response = gripper._handle_finger_service_close(
        Trigger.Request(), Trigger.Response()
    )

    assert response.success is False
    gripper._handle_finger_service_open(_set_bool(SetBool, False), SetBool.Response())


# --------------------------------------------------------------------------- #
# Accepted and refused replies from the same running node. rclpy fixes the
# severity of each logging call site on its first call, so a reply helper that
# logs both outcomes from one line raises inside the service callback on the
# first reply with the other outcome. Each service gets both, in one process.
# --------------------------------------------------------------------------- #
def test_calibrate_service_refuses_then_accepts(make_node):
    from ar_gripper_interfaces.srv import Calibrate

    def homeable(servo):
        servo.load_sequence = [5, 15, 15, 0]

    node, _fake, _record = make_node(calibrated=False, setup=homeable)
    gripper = _gripper(node)
    refused = gripper._handle_calibrate(Calibrate.Request(), Calibrate.Response())
    assert refused.success is False
    request = Calibrate.Request()
    request.jaws_empty = True
    accepted = gripper._handle_calibrate(request, Calibrate.Response())
    assert accepted.success is True, accepted.message


def test_acknowledge_service_refuses_then_accepts(make_node):
    from ar_gripper_interfaces.srv import Acknowledge

    def holding(servo):
        servo.reg[TORQUE_SWITCH] = 1
        servo.load_sequence = [-10.0]

    node, _fake, _record = make_node(setup=holding)
    gripper = _gripper(node)
    wrong = Acknowledge.Request()
    wrong.reason = "servo fault"
    assert gripper._handle_acknowledge(wrong, Acknowledge.Response()).success is False
    right = Acknowledge.Request()
    right.reason = "holding at start"
    accepted = gripper._handle_acknowledge(right, Acknowledge.Response())
    assert accepted.success is True, accepted.message


def test_maintenance_move_service_accepts_then_refuses(make_node):
    from ar_gripper_interfaces.srv import MaintenanceMove

    node, _fake, _record = make_node()
    gripper = _gripper(node)
    request = MaintenanceMove.Request()
    request.goal_ticks = 3000
    request.torque = 10.0
    request.wait_s = 0.0
    accepted = gripper._handle_maintenance_move(request, MaintenanceMove.Response())
    assert accepted.success is True, accepted.message
    request.torque = 0.0
    refused = gripper._handle_maintenance_move(request, MaintenanceMove.Response())
    assert refused.success is False
    assert "refused" in refused.message


def test_finger_services_accept_and_refuse_on_one_node(make_node, frozen_clock):
    from std_srvs.srv import SetBool, Trigger

    node, fake, _record = make_node()
    gripper = _gripper(node)

    opened = gripper._handle_finger_service_open(
        _set_bool(SetBool, True), SetBool.Response()
    )
    assert opened.success is True, opened.message
    assert _wait_for(lambda: _moved(fake))
    again = gripper._handle_finger_service_open(
        _set_bool(SetBool, True), SetBool.Response()
    )
    assert again.success is False
    refused = gripper._handle_finger_service_close(
        Trigger.Request(), Trigger.Response()
    )
    assert refused.success is False
    stopped = gripper._handle_finger_service_open(
        _set_bool(SetBool, False), SetBool.Response()
    )
    assert stopped.success is True, stopped.message
    closed = gripper._handle_finger_service_close(Trigger.Request(), Trigger.Response())
    assert closed.success is True, closed.message


def test_shutting_the_node_down_stops_a_drive_that_is_still_pushing(
    make_node, frozen_clock
):
    """Ctrl-C kills the daemon thread; the servo would never hear about it."""
    from std_srvs.srv import SetBool

    node, fake, _record = make_node()
    gripper = _gripper(node)

    gripper._handle_finger_service_open(_set_bool(SetBool, True), SetBool.Response())
    assert _wait_for(lambda: _moved(fake))

    make_node.built.remove(node)
    node.destroy_node()

    assert gripper.gripper.finger_service_open_active is False
    assert _writes(fake)[-1] == (TORQUE_SWITCH, [TORQUE_OFF])


def test_shutdown_cuts_torque_even_when_stopping_the_drive_fails(
    make_node, frozen_clock
):
    """The release must not depend on the stop having got as far as its own."""
    from std_srvs.srv import SetBool

    node, fake, _record = make_node()
    gripper = _gripper(node)
    gripper._handle_finger_service_open(_set_bool(SetBool, True), SetBool.Response())
    assert _wait_for(lambda: _moved(fake))

    real_stop = gripper.gripper.finger_service_open_stop

    def explode():
        raise RuntimeError("the bus went away")

    gripper.gripper.finger_service_open_stop = explode
    fake.trace.clear()

    make_node.built.remove(node)
    try:
        node.destroy_node()  # must not raise
        assert (TORQUE_SWITCH, [TORQUE_OFF]) in _writes(fake)
    finally:
        real_stop()


def test_shutdown_does_not_release_a_gripper_that_may_be_holding(make_node):
    """Outside a finger-service drive, shutdown leaves torque alone."""
    node, fake, _record = make_node()
    fake.trace.clear()
    make_node.built.remove(node)
    node.destroy_node()
    assert (TORQUE_SWITCH, [TORQUE_OFF]) not in _writes(fake)


def _set_bool(SetBool, value):
    request = SetBool.Request()
    request.data = value
    return request
