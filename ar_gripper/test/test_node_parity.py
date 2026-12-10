"""Level 4: the ROS node behaves identically before and after the refactor.

Builds the real ``ARGripperNode`` in-process (params via a file, FakeSerial under
it) and drives its methods directly — no executor, no real bus. Asserts the
GripperCommand result fields, /joint_states values, and diagnostics equal the
golden captured from the pre-refactor node. These are characterization tests:
they passed on ``main`` before the shim refactor and pin the node's regular
channel; start-up itself changed on purpose (read-only checks against a
calibration record), so the fixtures seed a valid record.

Skipped automatically where rclpy is unavailable (e.g. a bare LeRobot venv).
"""

import pytest

rclpy = pytest.importorskip("rclpy")

SID = 1
JOINT_NAME = "primary_ar_gripper_body_finger1"


class _FakeGoalHandle:
    """Stand-in for an rclpy action goal handle (bypasses the action server)."""

    def __init__(self, position, max_effort, GripperCommand):
        self.request = GripperCommand.Goal()
        self.request.command.position = position
        self.request.command.max_effort = max_effort
        self.is_active = True
        self.is_cancel_requested = False
        self.succeeded = False
        self.canceled_flag = False

    def succeed(self):
        self.succeeded = True

    def canceled(self):
        self.canceled_flag = True


def _write_record(tmp_path, name):
    """A valid record matching a default FakeServo, so the start checks pass."""
    from ar_gripper.calibration import CalibrationStore
    from ar_gripper.mock import FakeServo, valid_record_for

    path = tmp_path / f"{name}_calibration.json"
    CalibrationStore(str(path)).save(valid_record_for(FakeServo()))
    return path


@pytest.fixture
def ros_node(fake_serials, fast_clock, tmp_path):
    """A real ARGripperNode wired to FakeSerial. Yields (node, fake, nodemod)."""
    import ar_gripper.scripts.ar_gripper as nodemod

    record = _write_record(tmp_path, "primary")
    params = tmp_path / "params.yaml"
    params.write_text(
        "/**:\n"
        "  ros__parameters:\n"
        "    port: /dev/fake\n"
        '    baud: "115200"\n'
        "    grippers: '{\"primary\": [1]}'\n"
        f"    calibration_path: {record}\n"
    )
    rclpy.init(args=["--ros-args", "--params-file", str(params)])
    node = nodemod.ARGripperNode()
    try:
        yield node, fake_serials[-1], nodemod
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _gripper(node):
    return node._grippers[0]


def test_node_builds_single_gripper(ros_node):
    node, _fake, _nodemod = ros_node
    assert [g.gripper.name for g in node._grippers] == ["primary"]
    assert _gripper(node).gripper.calibrated is True


def test_action_goto_result_fields(ros_node):
    node, _fake, nodemod = ros_node
    from control_msgs.action import GripperCommand

    handle = _FakeGoalHandle(0.0, 500.0, GripperCommand)
    result = _gripper(node)._gripper_action_execute(handle)
    assert result.position == 0.0
    assert result.effort == 0.0
    assert result.reached_goal is True
    assert result.stalled is False
    assert handle.succeeded is True


def test_action_release_result_fields(ros_node):
    node, fake, _nodemod = ros_node
    from control_msgs.action import GripperCommand

    fake.servo(SID).present_position_value = 2122  # 50% -> 0.025 m
    handle = _FakeGoalHandle(0.03, 0.0, GripperCommand)  # max_effort 0 -> release
    result = _gripper(node)._gripper_action_execute(handle)
    assert result.position == pytest.approx(0.025)
    assert result.effort == 0.0
    assert result.reached_goal is False  # 0.025 != requested 0.03
    assert result.stalled is False


def test_aborted_goal_returns_without_crashing(ros_node):
    """A preempted goal (is_active False on entry) returns cleanly, not AttributeError.

    _handle_accepted_callback aborts an in-flight goal before the new one runs; when
    the aborted execute callback unblocks it takes the early-return path. Regression:
    that path logged via self.get_logger(), but ARGripper is a shim (no get_logger) --
    an AttributeError that killed the action executor. It must use self._node.
    """
    node, _fake, _nodemod = ros_node
    from control_msgs.action import GripperCommand

    handle = _FakeGoalHandle(0.0, 500.0, GripperCommand)
    handle.is_active = False  # simulate a goal aborted by a newer one
    result = _gripper(node)._gripper_action_execute(handle)
    assert isinstance(result, GripperCommand.Result)
    assert handle.succeeded is False


def test_joint_states_publish(ros_node):
    node, fake, _nodemod = ros_node
    fake.servo(SID).present_position_value = 2122  # 50% -> 0.025 m
    captured = []
    node._joint_state_pub.publish = lambda msg: captured.append(msg)
    node.publish_status()
    msg = captured[-1]
    assert list(msg.name) == [JOINT_NAME]
    assert list(msg.position) == pytest.approx([0.025])


def test_diagnostics_ok(ros_node):
    node, _fake, _nodemod = ros_node
    from diagnostic_msgs.msg import DiagnosticStatus

    captured = []
    node._diagnostics_pub.publish = lambda msg: captured.append(msg)
    node._send_diagnostics()
    status = captured[-1].status[0]
    assert status.name == "Gripper 'primary' servo 1"
    assert status.level == DiagnosticStatus.OK
    assert status.message == "OK"
    values = {kv.key: kv.value for kv in status.values}
    assert values == {"Temperature": "25", "Voltage": "12.0"}


def test_diagnostics_overheating(ros_node):
    node, fake, _nodemod = ros_node
    from diagnostic_msgs.msg import DiagnosticStatus

    fake.servo(SID).reg[0x3F] = 75  # present_temperature
    captured = []
    node._diagnostics_pub.publish = lambda msg: captured.append(msg)
    node._send_diagnostics()
    status = captured[-1].status[0]
    assert status.level == DiagnosticStatus.ERROR
    assert status.message == "OVERHEATING"


def _write_params(tmp_path, grippers, calibration_path):
    params = tmp_path / "params.yaml"
    params.write_text(
        "/**:\n"
        "  ros__parameters:\n"
        "    port: /dev/fake\n"
        '    baud: "115200"\n'
        f"    grippers: '{grippers}'\n"
        f"    calibration_path: {calibration_path}\n"
    )
    return params


def test_no_record_comes_up_locked_instead_of_exiting(
    fake_serials, fast_clock, tmp_path
):
    """No record: the driver stays up, moves nothing, and refuses every goal.

    It used to home at once and exit the process if that failed.
    """
    import ar_gripper.scripts.ar_gripper as nodemod
    from control_msgs.action import GripperCommand
    from rclpy.action import GoalResponse

    params = _write_params(tmp_path, '{"primary": [1]}', tmp_path / "none.json")
    rclpy.init(args=["--ros-args", "--params-file", str(params)])
    node = None
    try:
        node = nodemod.ARGripperNode()
        gripper = _gripper(node)
        assert gripper.gripper.lock.reason.value == "not calibrated"
        assert gripper._goal_callback(GripperCommand.Goal()) == GoalResponse.REJECT
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_multiple_grippers_share_one_serial_bus(fake_serials, fast_clock, tmp_path):
    """Two grippers on one bus open exactly one USB2FeetechDevice (shared)."""
    import ar_gripper.scripts.ar_gripper as nodemod

    for name in ("a", "b"):
        _write_record(tmp_path, name)
    params = _write_params(
        tmp_path, '{"a": [1], "b": [2]}', tmp_path / "{name}_calibration.json"
    )
    rclpy.init(args=["--ros-args", "--params-file", str(params)])
    node = None
    try:
        node = nodemod.ARGripperNode()
        assert len(fake_serials) == 1  # single shared serial device
        assert len(node._grippers) == 2
        assert all(g.gripper.lock is None for g in node._grippers)
        assert sorted(g.gripper.name for g in node._grippers) == ["a", "b"]
        # Both servos (ids 1 and 2) round-trip over the one bus.
        captured = []
        node._diagnostics_pub.publish = lambda msg: captured.append(msg)
        node._send_diagnostics()
        assert len(captured[-1].status) == 2
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
