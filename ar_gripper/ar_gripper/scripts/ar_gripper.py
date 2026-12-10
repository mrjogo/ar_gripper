#!/usr/bin/env python
import json
import logging
import sys
from threading import Lock, Thread
from time import monotonic, sleep

import rclpy
from control_msgs.action import GripperCommand
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger

from ar_gripper import tracing
from ar_gripper.calibration import LockReason
from ar_gripper.feetech import USB2FeetechDevice
from ar_gripper.helpers import ConnectPythonLoggingToROS
from ar_gripper.standalone import ARGripperStandalone
from ar_gripper_interfaces.msg import GripperState
from ar_gripper_interfaces.srv import (
    Acknowledge,
    Calibrate,
    MaintenanceMove,
    SetHoldingTorque,
)

#: Prefix of every log line that refuses a regular-channel goal because the
#: gripper is locked. The GripperCommand action has no field for a reason, so
#: the log and ~/gripper_state are where a caller finds out why.
LOCKED_REFUSAL = "Rejecting goal, gripper is locked"


class ARGripper:
    """ROS action/service/diagnostics shim over ARGripperStandalone.

    All gripper logic (serial device, grasp state machine, unit maps, the
    calibration record and start checks) lives in ARGripperStandalone and
    below; this class only bridges it to ROS.

    Two channels, as the driver's calibration design has it:

    * The REGULAR channel is what programs and the motion planner use: the
      ``gripper_cmd`` action (position and effort; effort 0 releases) and
      ``set_holding_torque``. While the gripper is locked every goal is
      rejected, and ``~/gripper_state`` carries ``locked`` and the reason.
    * The MAINTENANCE channel is a set of services, always advertised and never
      used by normal programs, with full control whatever the lock:
      ``acknowledge``, ``calibrate``, ``nullify_calibration``,
      ``maintenance_move``, ``maintenance_release``, ``finger_service_open``
      and ``finger_service_close``. Every one that moves or frees the fingers
      nullifies the calibration. ``describe`` reports, read-only, what the
      last start checks found and what the gripper is now.

    Nothing moves at startup. The start checks only read.
    """

    def __init__(
        self,
        device,
        gripper_name,
        servo_id,
        calibration_path,
        node,
        homing="close",
        calibrate_model_at_start=False,
    ):
        """
        :param calibrate_model_at_start: for the hardware-free backends only.
            Their record is kept in memory, so every start finds "not
            calibrated"; with this set the node calibrates the MODEL right after
            the start checks, on the statement that its jaws are empty -- which
            for a model they are. Never set for real hardware.
        """
        self._node = node
        self._name = gripper_name
        # Built WITHOUT running the start checks yet, so every endpoint is
        # advertised before the first bus read -- a gripper that turns out to
        # be locked can be asked why, and acknowledged, straight away.
        self._standalone = ARGripperStandalone(
            servo_id=servo_id,
            name=gripper_name,
            device=device,
            calibration_path=calibration_path,
            start_checks=False,
            homing=homing,
        )
        # The underlying Gripper is driven directly by the action/diagnostics code.
        self.gripper = self._standalone.gripper
        self._holding_torque = self.gripper.HOLDING_TORQUE

        self._set_holding_torque = self._node.create_service(
            SetHoldingTorque,
            f"~/{gripper_name}/set_holding_torque",
            self._handle_set_holding_torque,
        )

        # The maintenance services share one callback group of their own: a
        # calibration holds its callback for seconds and stopping the open
        # drive can block for up to _FINGER_SERVICE_JOIN_S, and in the node's
        # default group either would hold off the status and diagnostics
        # timers -- exactly when someone is watching them. One group for all of
        # them, so two maintenance requests can never run at once.
        self._maintenance_group = MutuallyExclusiveCallbackGroup()
        maintenance = [
            (Calibrate, "calibrate", self._handle_calibrate),
            (Acknowledge, "acknowledge", self._handle_acknowledge),
            (Trigger, "nullify_calibration", self._handle_nullify),
            (MaintenanceMove, "maintenance_move", self._handle_maintenance_move),
            (Trigger, "maintenance_release", self._handle_maintenance_release),
            (SetBool, "finger_service_open", self._handle_finger_service_open),
            (Trigger, "finger_service_close", self._handle_finger_service_close),
        ]
        self._maintenance_srvs = [
            self._node.create_service(
                srv_type,
                f"~/{gripper_name}/{name}",
                handler,
                callback_group=self._maintenance_group,
            )
            for srv_type, name, handler in maintenance
        ]
        # Reads only cached state, so it can live in the default group and
        # answer even while a calibration is running.
        self._describe_srv = self._node.create_service(
            Trigger, f"~/{gripper_name}/describe", self._handle_describe
        )

        self._goal_lock = Lock()
        self._commanding_lock = Lock()
        self._goal_handle = None
        # A grasp occupies its execute callback for as long as the move takes,
        # up to Gripper._goto_position's whole timeout. In the node's default
        # MutuallyExclusiveCallbackGroup that would also hold off the status
        # and diagnostics timers that share it, so joint_states and diagnostics
        # would go silent for the duration of every grasp -- exactly when a
        # consumer most wants to see them. Its own group lets the action run
        # concurrently with them.
        self._action_callback_group = MutuallyExclusiveCallbackGroup()
        self._action_server = ActionServer(
            self._node,
            GripperCommand,
            f"~/{gripper_name}/gripper_cmd",
            execute_callback=self._gripper_action_execute,
            handle_accepted_callback=self._handle_accepted_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._action_callback_group,
        )

        report = self._standalone.run_start_checks()
        log = self._node.get_logger()
        # The gripper's lock, not the report's: a configuration write that
        # fails after every check passed locks it too.
        lock = self.gripper.lock
        if lock is None:
            log.info(f"Gripper '{gripper_name}' passed its start checks: ready")
        else:
            log.warn(
                f"Gripper '{gripper_name}' is LOCKED: {lock}. Nothing has "
                f"moved. See ~/{gripper_name}/describe for every check."
            )
        if (
            calibrate_model_at_start
            and report.lock is not None
            and report.lock.reason is LockReason.NOT_CALIBRATED
        ):
            # Real homing, on the model: calibrate() is also what sets the
            # position limits and the zero offset the rest of the driver reads,
            # so a backend that marked itself calibrated instead would need a
            # second implementation of that setup, free to drift from the real
            # one. What the simulator needed to make this possible was a way to
            # feel a hard stop that reports no force; see
            # isaac_servo.StallDetector.
            result = self._standalone.calibrate(jaws_empty=True)
            message = (
                f"Gripper '{gripper_name}' (hardware-free backend) calibrated its "
                f"model at start: {result.message}"
            )
            # Separate call sites: see _reply.
            if result:
                log.info(message)
            else:
                log.error(message)

    # -- regular channel helpers -----------------------------------------------------
    def _handle_set_holding_torque(self, request, response):
        if request.torque < 0 or request.torque >= self.gripper.OVERLOAD_TORQUE:
            response.success = False
            response.msg = (
                f"Max holding torque {request.torque} must be between 0 and "
                f"{self.gripper.OVERLOAD_TORQUE}"
            )
            self._node.get_logger().error(response.msg)
            return response

        self._holding_torque = request.torque
        self._node.get_logger().info(f"Set holding torque to {request.torque}")
        response.success = True
        return response

    # -- maintenance channel ---------------------------------------------------------
    def _reply(self, response, success, message):
        response.success = bool(success)
        response.message = message
        # One call site per severity: rclpy fixes the severity of each logging
        # call site on its first call and raises ("Logger severity cannot be
        # changed between calls") if the same line later logs another one.
        if success:
            self._node.get_logger().info(f"{self._name}: {message}")
        else:
            self._node.get_logger().warning(f"{self._name}: {message}")
        self._node.publish_status()
        return response

    def _handle_calibrate(self, request, response):
        if self._goal_active():
            return self._reply(
                response,
                False,
                "calibrate refused, nothing moved: a gripper goal "
                "is executing; wait for it or cancel it",
            )
        result = self._standalone.calibrate(jaws_empty=request.jaws_empty)
        response.steps = list(result.steps)
        return self._reply(response, result.success, result.message)

    def _handle_acknowledge(self, request, response):
        accepted, message = self._standalone.acknowledge(request.reason)
        return self._reply(response, accepted, message)

    def _handle_nullify(self, _request, response):
        self._standalone.nullify_calibration()
        return self._reply(
            response, True, f"calibration nullified; now {self._describe_lock()}"
        )

    def _handle_maintenance_move(self, request, response):
        try:
            outcome = self._standalone.maintenance_move(
                request.goal_ticks, request.torque, wait_s=request.wait_s
            )
        except ValueError as exc:
            return self._reply(response, False, f"refused: {exc}")
        response.position_ticks = int(outcome["position_ticks"])
        response.load = float(outcome["load"])
        stopped = outcome["stopped"]
        return self._reply(
            response,
            True,
            f"goal {request.goal_ticks} at {request.torque:g}% written; position "
            f"{outcome['position_ticks']}, load {outcome['load']:+.1f}%"
            + (
                ""
                if stopped is None
                else f", {'stopped' if stopped else 'still moving'}"
            )
            + "; calibration nullified",
        )

    def _handle_maintenance_release(self, _request, response):
        self._standalone.maintenance_release()
        return self._reply(response, True, "torque off; calibration nullified")

    def _handle_describe(self, _request, response):
        gripper = self.gripper
        lines = [f"gripper {self._name}: {self._describe_lock()}"]
        record = gripper.record
        lines.append(
            "record: none"
            if record is None
            else f"record: {'valid' if record.valid else 'NOT valid'} ({record.note}, "
            f"{record.time}), closed stop {record.closed_stop_ticks}, zero offset "
            f"{record.zero_offset}"
        )
        report = gripper.last_report
        if report is not None:
            lines.append("last start checks:")
            lines.extend("  " + line for line in report.lines())
        response.success = True
        response.message = "\n".join(lines)
        return response

    def _describe_lock(self):
        lock = self.gripper.lock
        return "READY" if lock is None else f"LOCKED: {lock}"

    def _handle_finger_service_open(self, request, response):
        """``true`` drives the fingers open past the stop; ``false`` stops, slack.

        Held open-ended rather than given a distance, because how far the
        carriage has to travel to let a finger out is a property of the jam,
        not of the gripper. The driver's own ``FINGER_SERVICE_MAX_S`` is the
        backstop for a ``false`` that never arrives. Nullifies the calibration.
        """
        gripper = self.gripper
        if request.data:
            if self._goal_active():
                return self._reply(
                    response, False, "a gripper goal is executing; cancel it first"
                )
            if not gripper.finger_service_open():
                return self._reply(
                    response,
                    False,
                    "finger-service open drive is already running; send data: "
                    "false to stop it",
                )
            self._standalone.goal_position_m = None
            return self._reply(
                response,
                True,
                f"driving open at {gripper.FINGER_SERVICE_TORQUE:g}% torque for up "
                f"to {gripper.FINGER_SERVICE_MAX_S:g} s -- pull the fingers out, "
                "then call this service again with data: false; calibration "
                "nullified",
            )
        position = gripper.finger_service_open_stop()
        # Success reports the state of the FINGERS, which is what the operator
        # is asking about; a position that could not be read back does not
        # make them any less slack.
        return self._reply(
            response,
            True,
            "open drive stopped, torque off; "
            + (
                "the servo position could not be read back (see the log)"
                if position is None
                else f"servo position {position} (re-referenced during the "
                "drive, so this is a raw count and not a calibrated position)"
            ),
        )

    def _handle_finger_service_close(self, _request, response):
        """Free the pinion (torque off) so both fingers can be pushed in by hand."""
        gripper = self.gripper
        if gripper.finger_service_open_active:
            # The two are opposite requests. Refused rather than queued behind
            # the open drive, which has no end the operator has asked for yet.
            return self._reply(
                response,
                False,
                "finger-service open drive is still running; send data: false to "
                "finger_service_open first",
            )
        position = gripper.finger_service_close()
        self._standalone.goal_position_m = None
        return self._reply(
            response,
            True,
            "torque off; push the fingers in by hand, then calibrate (with "
            "jaws_empty: the old record no longer describes these fingers)"
            + (
                " (the servo position could not be read back; see the log)"
                if position is None
                else f" (servo position {position})"
            ),
        )

    def _goal_active(self):
        handle = self._goal_handle
        return handle is not None and handle.is_active

    def shutdown(self):
        """Stop anything this gripper is still doing on a thread of its own.

        Only the finger-service open drive: it is the one thing here that
        outlives the call that started it, and Ctrl-C kills its daemon thread
        without the servo ever hearing about it -- leaving the motor pushing,
        at the one moment when a person's hands are most likely to be in the
        fingers. Stopping it cuts torque.

        Deliberately NOT a blanket release otherwise: the fingers may be
        holding something at shutdown, and cutting torque would drop it.
        Nothing here may raise -- this runs from ``destroy_node``, which has to
        finish.
        """
        if not self.gripper.finger_service_open_active:
            return
        try:
            self.gripper.finger_service_open_stop()
        except Exception as exc:
            self._node.get_logger().error(
                f"Could not stop the finger-service drive cleanly: {exc!r}"
            )
        try:
            self.gripper.release()
        except Exception as exc:
            self._node.get_logger().error(
                f"Could not cut torque on shutdown: {exc!r} -- THE MOTOR MAY "
                "STILL BE DRIVING; power the servo down"
            )

    def get_state(self):
        """Live state snapshot (see ``ARGripperStandalone.get_state``)."""
        return self._standalone.get_state()

    def grasp_state(self, state=None):
        """Live grasp state (see ``ARGripperStandalone.grasp_state``)."""
        return self._standalone.grasp_state(state)

    def _handle_accepted_callback(self, goal_handle):
        with self._goal_lock:
            # This server only allows one goal at a time
            if self._goal_handle is not None and self._goal_handle.is_active:
                self._node.get_logger().info("Aborting previous goal")
                # If the gripper is in the servoing block, call abort until it finishes
                rate = self._node.create_rate(50)
                while not self._commanding_lock.acquire(blocking=False):
                    self.gripper.abort()
                    rate.sleep()
                try:
                    self._goal_handle.abort()
                finally:
                    self._commanding_lock.release()
            self._goal_handle = goal_handle
        goal_handle.execute()

    def _goal_callback(self, _goal_request):
        lock = self.gripper.lock
        if lock is not None:
            # Rejected at the gate rather than aborted in execute: the goal
            # never becomes active, so nothing downstream waits on a result
            # that was never going to come. Every goal, release included: a
            # locked gripper is one whose state something may be wrong about.
            self._node.get_logger().warn(f"{LOCKED_REFUSAL}: {lock}")
            return GoalResponse.REJECT
        self._node.get_logger().info("Received goal request")
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal):
        self._node.get_logger().info("Received cancel request")
        # This may still have a race condition if _gripper_action_execute acquires
        # _goal_lock and checks goal_handle.is_cancel_requested BEFORE the goal state
        # machine transitions the goal to CANCELLING, but the result should just be that
        # goal_handle.success() will be called on a canceled goal.
        with self._goal_lock:
            # If the gripper is in the servoing block, call abort until it finishes
            rate = self._node.create_rate(50)
            while not self._commanding_lock.acquire(blocking=False):
                self.gripper.abort()
                rate.sleep()
            self._commanding_lock.release()
            return CancelResponse.ACCEPT

    def _gripper_action_execute(self, goal_handle):
        self._node.get_logger().info(
            f"Execute goal: position={goal_handle.request.command.position:.1f}, "
            f"max_effort={goal_handle.request.command.max_effort:.1f}"
        )

        with self._commanding_lock:
            # Needed to prevent an aborted goal from being executed
            if not goal_handle.is_active:
                self._node.get_logger().info("Gripper goal aborted")
                return GripperCommand.Result()

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self._node.get_logger().info("Goal canceled")
                return GripperCommand.Result()

            # Locked between acceptance and execution (a fault, a maintenance
            # call): aborted below, never executed. Only noted here -- the
            # abort takes _goal_lock, which must never be taken while holding
            # _commanding_lock (_handle_accepted_callback takes them the other
            # way round).
            if self.gripper.lock is not None:
                command_msg = None
                succeeded = False
            elif (
                goal_handle.request.command.max_effort == ARGripperStandalone.MIN_EFFORT
            ):
                command_msg = "Release torque"
                self._node.get_logger().info(f"{command_msg}: start")
                # Slack fingers are not on their way anywhere, so ~/gripper_state
                # has no goal to measure "stopped short" against. The result
                # below still compares against the requested position, exactly
                # as it always has.
                self._standalone.goal_position_m = None
                succeeded = self.gripper.release()
                self._node.get_logger().info("Release torque: done")
            else:
                command_msg = "Go to position"
                self._node.get_logger().info(f"{command_msg}: start")
                # What ~/gripper_state measures "before the requested position"
                # against, for as long as this goal is the last one commanded.
                self._standalone.goal_position_m = goal_handle.request.command.position
                request_position_percent = ARGripperStandalone.stroke_to_percent(
                    goal_handle.request.command.position
                )
                max_effort_percent = ARGripperStandalone.effort_to_percent(
                    goal_handle.request.command.max_effort
                )
                # Always close "full bore"
                succeeded = self.gripper.goto_position(
                    request_position_percent,
                    max_effort_percent,
                    holding_torque=self._holding_torque,
                )

        with self._goal_lock:
            if not goal_handle.is_active:
                self._node.get_logger().info("Gripper goal aborted")
                return GripperCommand.Result()

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self._node.get_logger().info("Goal canceled")
                return GripperCommand.Result()

            if command_msg is None:
                self._node.get_logger().warn(
                    f"Aborting goal, gripper is locked: {self.gripper.lock}"
                )
                goal_handle.abort()
                self._goal_handle = None
                return GripperCommand.Result()

            self._node.get_logger().info(
                f"{command_msg}: {'done' if succeeded else 'failed'}"
            )

            if not succeeded:
                self.gripper.halt()

            result = GripperCommand.Result()
            # not necessarily the current position of the gripper
            # if the gripper did not reach its goal position.
            result_position_percent = self.gripper.get_position()
            result.position = ARGripperStandalone.percent_to_stroke(
                result_position_percent
            )
            result.effort = ARGripperStandalone.percent_to_effort(
                self.gripper.get_effort()
            )
            # The same derivation ~/gripper_state publishes, so the two cannot
            # drift into disagreeing about the same instant. Measured against
            # the position this goal asked for -- which is what it has always
            # been compared with, including for a release.
            grasp = ARGripperStandalone.derive_grasp_state(
                result.position,
                result.effort,
                goal_handle.request.command.position,
                self.gripper.calibrated,
            )
            result.reached_goal = grasp.reached_goal
            result.stalled = grasp.stalled
            goal_handle.succeed()
            self._goal_handle = None

            # Say so at once, rather than up to a tick later. The fingers have just
            # stopped, and that is the moment a consumer deciding what is in them has to
            # act on: whatever moves next is waiting on that decision, and every
            # millisecond it spends unmade is a millisecond in which the arm can leave
            # while the answer is still being worked out.
            self._node.publish_status()
            return result


class ARGripperNode(Node):
    DIAG_UPDATE_INTERVAL_S = 1.0
    STATUS_UPDATE_INTERVAL_S = 0.2

    def __init__(self, **node_kwargs):
        # node_kwargs is forwarded straight to rclpy's Node so a caller can
        # supply parameter_overrides. main() passes none; the tests that drive
        # this constructor end to end use it to configure the backend without
        # having to smuggle YAML through the global command line.
        super().__init__("ar_gripper", **node_kwargs)

        for module in (
            "ar_gripper.gripper",
            "ar_gripper.feetech",
            "ar_gripper.standalone",
        ):
            # reconnect logging calls which are children of this to the ros log system.
            # Replacing, not adding: these module loggers outlive the node, so a
            # second node in one process (the tests build dozens) would otherwise
            # print every line once per node ever built.
            python_logger = logging.getLogger(module)
            for handler in list(python_logger.handlers):
                if isinstance(handler, ConnectPythonLoggingToROS):
                    python_logger.removeHandler(handler)
            python_logger.addHandler(ConnectPythonLoggingToROS(self.get_logger()))
            # logs sent to children of trigger with a level >= this will be redirected
            # to ROS
            logging.getLogger(module).setLevel(logging.INFO)

        self.get_logger().info("ARGripper driver starting")

        port_name = self.declare_parameter(
            "port",
            "/dev/ttyUSB0",
            ParameterDescriptor(
                description=(
                    "The port to open communication with the AR Gripper(s) RS-485 bus"
                ),
                read_only=True,
            ),
        )
        baudrate = self.declare_parameter(
            "baud",
            "115200",
            ParameterDescriptor(
                description="The baud rate used to communicate with the AR Gripper(s)",
                read_only=True,
            ),
        )
        gripper_params_json = self.declare_parameter(
            "grippers",
            "{}",
            ParameterDescriptor(
                description=(
                    "The parameters for each gripper. See additional_constraints for "
                    "format"
                ),
                additional_constraints=(
                    'Must be a JSON string in the format {"gripper_1_name_string": '
                    '[1], "gripper_2_name": [5]}, where the value is the servo RS-485 '
                    "ID. Currently only one servo ID per gripper is supported"
                ),
                read_only=True,
            ),
        )
        gripper_params = json.loads(gripper_params_json.value)
        bus_trace_path = self.declare_parameter(
            "bus_trace_path",
            "",
            ParameterDescriptor(
                description=(
                    "Write a timestamped trace of every Feetech bus transaction "
                    "here on shutdown. Empty disables tracing entirely, which is "
                    "the default and costs nothing on the bus path. Use it to "
                    "profile motion: /joint_states at 5 Hz is far too coarse to "
                    "time a one-second stroke."
                ),
                read_only=True,
            ),
        ).value
        bus_trace_sample_hz = self.declare_parameter(
            "bus_trace_sample_hz",
            0.0,
            ParameterDescriptor(
                description=(
                    "With bus_trace_path set, additionally read present_position "
                    "at this rate on a background thread. 0 (default) does not. "
                    "This ADDS bus traffic rather than observing it -- each read "
                    "occupies the bus for a round trip and competes with the "
                    "control loop -- so raise resolution with it only when you "
                    "need to, and compare against an unsampled run."
                ),
                read_only=True,
            ),
        ).value

        calibration_path = self.declare_parameter(
            "calibration_path",
            ARGripperStandalone.DEFAULT_CALIBRATION_PATH,
            ParameterDescriptor(
                description=(
                    "The calibration record file; {name} is replaced by the "
                    "gripper's name. Written only by a successful calibrate or a "
                    "nullify, and read by the start checks."
                ),
                read_only=True,
            ),
        ).value
        homing = self.declare_parameter(
            "homing",
            "close",
            ParameterDescriptor(
                description=(
                    "Which hard stop a calibration homes against. 'close' (the "
                    "fingers meeting) is the only one implemented."
                ),
                read_only=True,
            ),
        ).value

        mock = self.declare_parameter(
            "mock",
            False,
            ParameterDescriptor(
                description=(
                    "Run against an in-process fake Feetech bus instead of real "
                    "serial hardware, for hardware-free bring-up (simulation / mock "
                    "e2e). The real driver, action, calibration and diagnostics code "
                    "all run unchanged -- only the serial servo bus is faked."
                ),
                read_only=True,
            ),
        ).value
        isaac = self.declare_parameter(
            "isaac",
            False,
            ParameterDescriptor(
                description=(
                    "Run against Isaac Sim's simulated finger joint instead of "
                    "real serial hardware or the offline mock. The real driver, "
                    "action, calibration and diagnostics code all run unchanged "
                    "-- only the serial servo bus is backed by Isaac's measured "
                    "joint state instead of an internal travel model."
                ),
                read_only=True,
            ),
        ).value
        if mock and isaac:
            # sys.exit(message) prints the message and exits cleanly, no
            # traceback -- what a misconfigured launch argument should look
            # like in the log instead of a raised exception's stack.
            sys.exit(
                "mock:=true and isaac:=true are mutually exclusive backends; pick one."
            )

        self._grippers = []

        self._mock_bus = None
        if mock:
            # Route every serial device onto an in-process FakeServo bus. Done
            # before the device opens (USB2FeetechDevice opens serial in __init__).
            from ar_gripper.mock import install_ros_node_loopback

            self.get_logger().warn(
                "ARGripper running in MOCK mode: in-process fake Feetech bus "
                "(no serial hardware)"
            )
            self._mock_bus, _ = install_ros_node_loopback()

        # Enabled BEFORE the first servo is built, so the start checks (and,
        # on a hardware-free backend, the model's homing) are in the trace
        # rather than missing from the front of it.
        self._bus_trace = None
        self._bus_trace_path = bus_trace_path
        self._position_sampler = None
        self._bus_trace_sample_hz = bus_trace_sample_hz
        if bus_trace_path:
            self._bus_trace = tracing.enable()
            self.get_logger().warn(
                f"Feetech bus tracing ON, writing to {bus_trace_path} on shutdown"
            )

        self._isaac_bus = None
        self._isaac_node = None
        self._isaac_executor = None
        self._isaac_spin_thread = None
        self._stamp_clock = None
        if isaac:
            from ar_gripper import gripper as gripper_module
            from ar_gripper.mock import install_fake_serial
            from ar_gripper.scripts.isaac_servo import (
                IsaacJointBus,
                IsaacServo,
                RosClock,
            )

            isaac_joint_states_topic = self.declare_parameter(
                "isaac_joint_states_topic",
                "/isaac/joint_states",
                ParameterDescriptor(
                    description="Isaac joint-state topic the servo backend reads.",
                    read_only=True,
                ),
            ).value
            isaac_command_topic = self.declare_parameter(
                "isaac_command_topic",
                "/isaac/gripper/joint_commands",
                ParameterDescriptor(
                    description=(
                        "Isaac joint-command topic the servo backend publishes."
                    ),
                    read_only=True,
                ),
            ).value
            self.get_logger().warn(
                "ARGripper running in ISAAC mode: servo bus backed by Isaac Sim's "
                "measured joint state (no serial hardware)"
            )
            # Route every serial device onto an in-process FakeServo bus, same
            # hook the mock path uses -- but via install_fake_serial(None)
            # directly rather than install_ros_node_loopback(), and done
            # before the device opens (USB2FeetechDevice opens serial in
            # __init__). install_ros_node_loopback() would ALSO swap
            # gripper.py's `time` for FakeTime, which is an INSTANT clock:
            # right for the mock's in-memory model, where the waits exist only
            # to terminate, and wrong here, where the waiting is the point.
            # The seam itself is the right one though, so it is reused just
            # below with a clock that measures simulated time instead.
            self._isaac_bus, _ = install_fake_serial(None)

            # Everything that talks to the simulator lives on its own node,
            # spun by its own SingleThreadedExecutor, for two reasons.
            #
            # Sim time. Isaac runs at a real-time factor well below 1.0, so the
            # driver's inrush window, stall baseline and move timeout, and the
            # ramp timer that paces the commanded target, all mean something
            # different measured on the wall clock than measured against the
            # motion they describe. A ramp ticking on wall time in particular
            # advances the target by the joint's full speed per WALL second
            # while the joint only manages that per SIM second, so the target
            # runs ahead of the joint -- the failure the ramp's own clamp
            # exists to prevent. This node subscribes /clock and runs on it.
            #
            # Its own executor, because rclpy's MultiThreadedExecutor cannot
            # carry a subscription at Isaac's rate. Measured in this workspace:
            # one 120-500 Hz subscription on a MultiThreadedExecutor pins a
            # core at ~0.98 and delivers a fraction of the messages, while the
            # same load on a SingleThreadedExecutor costs ~0.5 of a core and
            # delivers all of them; a MultiThreadedExecutor carrying only
            # timers costs ~0.15. The executor loop spins on an entity that is
            # ready but whose message has not been taken yet -- the take
            # happens on a pool thread -- and that spin burns the GIL, which
            # delays the very pool thread it is waiting for. The visible
            # symptom is a subscription callback that runs tens of
            # milliseconds after a message that arrived on time, which is what
            # made blocking reads here time out. Keeping /clock and
            # /isaac/joint_states, both 120 Hz, off the driver node's
            # MultiThreadedExecutor is what avoids it.
            #
            # It also removes the need for a temporary bootstrap executor:
            # the model's start-up calibration runs synchronously inside this
            # constructor, before main() ever spins the driver node, and this
            # executor is already running by then.
            self._isaac_node = rclpy.create_node(
                "ar_gripper_isaac_bus",
                parameter_overrides=[
                    Parameter("use_sim_time", Parameter.Type.BOOL, True)
                ],
            )
            self._isaac_executor = rclpy.executors.SingleThreadedExecutor()
            self._isaac_executor.add_node(self._isaac_node)
            self._isaac_spin_thread = Thread(
                target=self._isaac_executor.spin, daemon=True
            )
            self._isaac_spin_thread.start()
            # Same module-level `time` seam mock.install_ros_node_loopback()
            # uses, with the simulator node's sim-time clock behind it.
            # Installed before anything constructs a Gripper, since gripper.py
            # reads the module attribute at call time.
            gripper_module.time = RosClock(self._isaac_node)
            # This node itself stays on wall time -- adding /clock to its
            # MultiThreadedExecutor is the thing above says not to do -- so its
            # periodic publishers tick in real time, which is what a
            # diagnostics consumer wants anyway. Their message stamps still
            # have to be on the simulator's timeline, or every consumer sees
            # gripper joint states dated differently from the arm's.
            self._stamp_clock = self._isaac_node.get_clock()

        try:
            # Inside the try (not above it): if this raises, the isaac
            # executor above has already started spinning its node on its own
            # thread and must still be torn down by the handler below, or that
            # thread is left running after __init__ gave up.
            device = USB2FeetechDevice(port_name.value, baudrate=baudrate.value)
            for gripper_name, servo_ids in gripper_params.items():
                if len(servo_ids) != 1:
                    raise ValueError(
                        "Only one servo ID per gripper is supported, but gripper "
                        f"'{gripper_name}' has {len(servo_ids)}"
                    )
                if mock:
                    # Seed the fake servo so the real homing the model gets at
                    # start (Gripper.calibrate) finds contact then retreats.
                    from ar_gripper.mock import HOMING_LOAD_SEQUENCE

                    self._mock_bus[-1].servo(servo_ids[0]).load_sequence = list(
                        HOMING_LOAD_SEQUENCE
                    )
                if isaac:
                    # Replace the default in-memory register file with one backed
                    # by Isaac before the Gripper constructor probes the bus.
                    # FakeSerial.servo() uses setdefault, so pre-seeding here is
                    # enough -- no change to mock.py is required.
                    #
                    # The joint name is spelled out because tf_prefix is empty in
                    # this deployment. If that ever changes, every site that
                    # hardcodes the UNPREFIXED name has to change with it, and
                    # they are not all in this repository: here, and then in
                    # whatever integrates this driver -- its simulator stage and
                    # asset import both key on the finger's exact name, as do
                    # the controller and joint-limit configs. Do not trust a
                    # count; grep for the bare name across every tree that
                    # consumes this. The xacro is the source they all have to
                    # agree with, and a stage that identifies its articulation
                    # by exact DOF set fails loudly on a mismatch.
                    joint_bus = IsaacJointBus(
                        self._isaac_node,
                        joint_states_topic=isaac_joint_states_topic,
                        command_topic=isaac_command_topic,
                        joint_name="primary_ar_gripper_body_finger1",
                    )
                    self._isaac_bus[-1].servos[servo_ids[0]] = IsaacServo(joint_bus)
                    self._wait_for_simulator(joint_bus)
                # The hardware-free backends keep their record in memory: their
                # positions describe a model rather than a gripper, and a file
                # they wrote could later vouch for real hardware. So each of
                # their starts finds "not calibrated", and calibrates the model.
                hardware_free = mock or isaac
                gripper = ARGripper(
                    device,
                    gripper_name,
                    servo_ids[0],
                    None if hardware_free else calibration_path,
                    self,
                    homing=homing,
                    calibrate_model_at_start=hardware_free,
                )
                self._grippers.append(gripper)
        except BaseException:
            # BaseException, because a missing simulator leaves here as the
            # SystemExit that sys.exit() raises. On any failed construction the
            # simulator executor is already spinning its node on a daemon
            # thread; leaving that running while the interpreter finalizes
            # crashes on the way out. On the success path it keeps running for
            # the life of the process and destroy_node() stops it.
            if isaac:
                self._shutdown_isaac_executor()
            raise

        if self._bus_trace is not None and self._bus_trace_sample_hz > 0.0:
            self._position_sampler = tracing.PositionSampler(
                self._grippers[0].gripper.servo, self._bus_trace_sample_hz
            ).start()
            self.get_logger().warn(
                f"position sampler ON at {self._bus_trace_sample_hz:g} Hz; this "
                "adds bus traffic and will slow the control loop"
            )

        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray, "/diagnostics", 1
        )
        # Latch (TRANSIENT_LOCAL) the joint state so late-joining subscribers get
        # the current gripper angle on connect instead of waiting for the next
        # update. /joint_states has multiple publishers; rosbridge only latches its
        # shared subscription when *every* publisher is TRANSIENT_LOCAL, so a
        # VOLATILE publisher here would silently defeat latching for the whole
        # topic (e.g. the browser 3D view showing stale turntable/arm poses on
        # connect). Matches the joint_state_broadcaster and turntable publishers.
        joint_state_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._joint_state_pub = self.create_publisher(
            JointState, "joint_states", joint_state_qos
        )

        # Latch this one too, but for a reason of its own rather than by
        # analogy with the topic above. The /joint_states argument is about
        # *sharing* a topic -- one VOLATILE publisher there defeats latching
        # for everyone. Nothing else publishes ~/gripper_state; this driver is
        # the only thing that can know it. So the question is only whether a
        # subscriber that arrives late should see the current state or wait for
        # the next tick, and the answer is that it should see it: this is a
        # level, not an event, and a consumer asking "am I holding something?"
        # wants the answer on connect, not up to 200 ms later. The header stamp
        # is there for anyone who needs to know how old the latched sample is.
        #
        # RELIABLE because at 5 Hz the cost is nothing and a dropped sample is
        # a consumer reading a stale grasp. Depth is one sample per gripper,
        # because they share a topic and are told apart by `name` -- KEEP_LAST
        # 1 would latch only whichever gripper published last, and a late
        # subscriber would never hear about the others.
        gripper_state_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=max(1, len(self._grippers)),
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._gripper_state_pub = self.create_publisher(
            GripperState, "~/gripper_state", gripper_state_qos
        )

        self.create_timer(self.DIAG_UPDATE_INTERVAL_S, self._send_diagnostics)
        self.create_timer(self.STATUS_UPDATE_INTERVAL_S, self.publish_status)

    # How long startup waits for the simulator, in REAL seconds: this is the
    # one wait that cannot be measured in simulated time, because what it is
    # waiting for is the thing that makes simulated time advance. Generous,
    # since the usual reason for waiting at all is that the driver was started
    # while the stage was still coming up.
    #
    # 30 s was not generous enough, and the way it failed was expensive. A
    # simulator's start is minutes rather than seconds when its shader cache is
    # cold -- measured anywhere from 30 s to over three minutes on one machine
    # for one scene. The driver would give up, exit 1, and take the gripper out
    # of a bring-up that was otherwise seconds from succeeding, and the log line
    # blames a missing simulator, which reads like the stage failed rather than
    # like this number being short. Nothing is bought by keeping it low: the wait
    # ends on the first sample, so a fast start still proceeds immediately, and a
    # simulator that genuinely never publishes still fails here.
    SIMULATOR_WAIT_S = 300.0
    _SIMULATOR_POLL_S = 0.05

    def _wait_for_simulator(self, joint_bus):
        """Block until the simulator is publishing, before homing measures anything.

        Two things have to have arrived, and neither of them is optional.

        A joint state, because the first thing homing does is read the finger's
        position, and a read with nothing on the far end can only time out.

        And a ``/clock`` message, because until one arrives this node's sim-time
        clock reads exactly zero -- and every wait in ``gripper.py`` is a
        deadline on that clock. A deadline taken at zero against a simulator
        that is already some way into its run expires the instant the real time
        arrives, which surfaces as a 20 s homing move "timing out" three
        seconds after it started, blaming the move for the clock.

        The two get a budget each rather than sharing one. Sharing it means a
        slow first sample leaves nothing for the clock, so the clock wait
        expires without ever having waited and reports a simulator "publishing
        joint states but not /clock" that was in fact only late.
        """
        if not joint_bus.wait_for_first_sample(self.SIMULATOR_WAIT_S):
            sys.exit(
                "No /isaac/joint_states within "
                f"{self.SIMULATOR_WAIT_S:g} s: no simulator to drive"
            )
        deadline = monotonic() + self.SIMULATOR_WAIT_S
        while self._isaac_node.get_clock().now().nanoseconds == 0:
            if monotonic() >= deadline:
                sys.exit(
                    f"Simulated time still reads zero after "
                    f"{self.SIMULATOR_WAIT_S:g} s: the simulator is publishing "
                    "joint states but not /clock, so nothing the driver waits "
                    "on can ever expire correctly"
                )
            sleep(self._SIMULATOR_POLL_S)

    def _shutdown_isaac_executor(self):
        """Stop the simulator node's private executor and its spin thread."""
        if getattr(self, "_isaac_executor", None) is None:
            return
        self._isaac_executor.remove_node(self._isaac_node)
        self._isaac_executor.shutdown()
        # Guarded, rather than joined outright: this runs on the failure path
        # too, and joining a thread that was never started is itself an error,
        # which would replace whatever failure got us here with a confusing
        # one. The attribute is pre-initialised to None alongside the node and
        # the executor so that the window between creating the thread and
        # starting it is covered as well.
        if self._isaac_spin_thread is not None and self._isaac_spin_thread.is_alive():
            self._isaac_spin_thread.join(timeout=2.0)
        if self._isaac_spin_thread is not None and self._isaac_spin_thread.is_alive():
            self.get_logger().error(
                "Isaac executor thread did not stop within 2s; it may still be "
                "spinning its node."
            )
        self._isaac_node.destroy_node()
        self._isaac_executor = None
        self._isaac_node = None
        self._isaac_spin_thread = None
        self._stamp_clock = None

    def _write_bus_trace(self):
        """Stop tracing and write the CSV. Never raises: this is diagnostics."""
        if self._position_sampler is not None:
            self._position_sampler.stop()
            self._position_sampler = None
        if self._bus_trace is None:
            return
        trace, self._bus_trace = self._bus_trace, None
        tracing.disable()
        try:
            tracing.write_csv(self._bus_trace_path, trace)
            self.get_logger().info(
                f"wrote {len(trace)} bus transactions to {self._bus_trace_path}"
            )
        except (OSError, ValueError) as exc:
            # An unwritable path or an empty trace. Reported, never raised:
            # losing diagnostics must not turn a clean shutdown into a crash.
            self.get_logger().error(f"could not write bus trace: {exc}")

    def destroy_node(self):
        # First, because it is the only thing here that can still be moving
        # the motor. getattr, because destroy_node also runs on a construction
        # that failed before the list existed.
        for gripper in getattr(self, "_grippers", []):
            gripper.shutdown()
        self._write_bus_trace()
        self._shutdown_isaac_executor()
        return super().destroy_node()

    def _stamp_now(self):
        """Timestamp for outgoing messages, on the simulator's clock if there is one."""
        clock = self._stamp_clock if self._stamp_clock is not None else self.get_clock()
        return clock.now().to_msg()

    def _send_diagnostics(self):
        try:
            # See diagnostics with: rosrun rqt_runtime_monitor rqt_runtime_monitor
            msg = DiagnosticArray()
            msg.status = []
            msg.header.stamp = self._stamp_now()

            for gripper in (g.gripper for g in self._grippers):
                for servo in [gripper.servo]:
                    status = DiagnosticStatus()
                    status.name = f"Gripper '{gripper.name}' servo {servo.servo_id}"
                    status.hardware_id = f"{servo.servo_id}"
                    temperature = servo.present_temperature
                    status.values.append(
                        KeyValue(key="Temperature", value=str(temperature))
                    )
                    status.values.append(
                        KeyValue(key="Voltage", value=str(servo.present_voltage))
                    )

                    if temperature >= 70:
                        status.level = DiagnosticStatus.ERROR
                        status.message = "OVERHEATING"
                    elif temperature >= 65:
                        status.level = DiagnosticStatus.WARN
                        status.message = "HOT"
                    else:
                        status.level = DiagnosticStatus.OK
                        status.message = "OK"

                    msg.status.append(status)

            self._diagnostics_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(
                f"Exception while reading diagnostics: {e}", throttle_duration_sec=5.0
            )

    def publish_status(self):
        """Publish /joint_states and ~/gripper_state, once per gripper.

        What is published is a LEVEL -- a gripper that stopped on an object goes on
        saying so until something commands it otherwise -- and the timer keeps that level
        current for anyone watching. But the level is only interesting because of the edge
        that produced it, and the interesting edges all land at one moment: the end of a
        commanded move. So this is called there too, directly, and the timer is the
        heartbeat rather than the only way anyone hears.

        That is latency, not correctness. A consumer deciding what is in the fingers has
        to decide before whatever moves next is allowed to move, and waiting out a tick to
        be told something the driver already knew spends most of that budget on nothing.
        The header stamp still says when it happened.

        One snapshot of the bus per gripper feeds both messages, so the two
        cannot describe slightly different instants of the same gripper. That
        snapshot is ARGripperStandalone.get_state(), whole, including the two
        reads (ticks, temperature) neither message uses: one definition of
        "read the gripper's state" is worth two extra bus transactions per
        gripper per tick, which at 5 Hz is a rounding error next to the
        diagnostics timer that is already reading temperature anyway.
        """
        try:
            stamp = self._stamp_now()
            state_msg = JointState()
            state_msg.header.stamp = stamp
            for gripper in self._grippers:
                state = gripper.get_state()
                grasp = gripper.grasp_state(state)

                state_msg.name.append(f"{gripper.gripper.name}_ar_gripper_body_finger1")
                state_msg.position.append(state["position_m"])
                # The standard sensor_msgs field for the force the driver
                # already measures. Appended for every gripper, unconditionally,
                # so name/position/effort stay index-aligned.
                state_msg.effort.append(state["effort_N"])

                gripper_state = GripperState()
                gripper_state.header.stamp = stamp
                gripper_state.name = gripper.gripper.name
                gripper_state.position = state["position_m"]
                gripper_state.effort = state["effort_N"]
                gripper_state.object_detection_status = grasp.object_detection_status
                gripper_state.moving = state["moving"]
                gripper_state.calibrated = state["calibrated"]
                gripper_state.locked = state["locked"]
                gripper_state.lock_reason = state["lock_reason"]
                gripper_state.lock_detail = state["lock_detail"]
                self._gripper_state_pub.publish(gripper_state)

            self._joint_state_pub.publish(state_msg)
        except Exception as e:
            self.get_logger().error(
                f"Exception while publishing status {e}", throttle_duration_sec=5.0
            )


def main():
    rclpy.init(args=sys.argv)

    try:
        executor = rclpy.executors.MultiThreadedExecutor()
        ar_gripper_node = ARGripperNode()
        executor.add_node(ar_gripper_node)

        try:
            executor.spin()
        except KeyboardInterrupt:
            pass
        finally:
            ar_gripper_node.destroy_node()
    finally:
        # A SIGINT (e.g. launch teardown) may have already shut the context down via
        # rclpy's signal handling; guard so we don't raise on a double shutdown.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
