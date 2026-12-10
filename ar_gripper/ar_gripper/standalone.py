"""ROS-free driver for the AR gripper.

``ARGripperStandalone`` owns everything needed to drive and read the gripper
without ROS: it builds the serial device + grasp state machine, runs the
read-only start checks against the stored calibration record, and exposes the
unit maps shared with the ROS node. A non-ROS process (e.g. a LeRobot imitation-learning pipeline) can
import this from a bare venv that has only ``pyserial`` on ``PYTHONPATH`` — see
the package README's "Non-ROS usage" section.

The ROS node (``scripts/ar_gripper.py``) is a thin shim over this class; the
unit maps, the calibration record and the start checks live here (and in
``gripper`` / ``calibration``) so both consumers share one definition. This module has ZERO ROS imports.

Serial ownership is exclusive: the ROS node and an external process cannot both
hold ``/dev/ttyUSB0``. Exactly one owner at a time.
"""

import json
import logging
import os
from collections import namedtuple
from math import isclose

from ar_gripper.calibration import CalibrationStore
from ar_gripper.feetech import ResponseError, USB2FeetechDevice
from ar_gripper.gripper import Gripper, GripperLocked

logger = logging.getLogger(__name__)

#: What the fingers are doing right now, derived once and shared by every
#: consumer (see ``ARGripperStandalone.derive_grasp_state``).
GraspState = namedtuple("GraspState", "reached_goal stalled object_detection_status")


class ARGripperStandalone:
    """ROS-free owner of one AR gripper (serial device + grasp state machine).

    Positions are inverted across three conventions, preserved exactly:
    percent (100 == open, 0 == closed), servo ticks (150 == open, 4095 ==
    closed), and meters (0.05 == open, 0.0 == closed).
    """

    # One record per gripper, under XDG_STATE_HOME (~/.local/state): the
    # standard spot for state that a later run reuses. Shared by the ROS node
    # (its `calibration_path` parameter has the same default) and every non-ROS
    # consumer, so whichever process calibrated the gripper, the others trust
    # the same record. NOT ~/.cache: a cache cleaner wiping it would lock the
    # gripper "not calibrated" for no reason. `{name}` is the gripper's name.
    DEFAULT_CALIBRATION_PATH = os.path.join(
        os.environ.get("XDG_STATE_HOME") or os.path.expanduser("~/.local/state"),
        "ar_gripper",
        "{name}_calibration.json",
    )
    MIN_PERCENT = 0.0
    MAX_PERCENT = 100.0
    FINGER_CLOSED_POS = 0.0
    FINGER_OPEN_POS = 0.05
    MIN_EFFORT = 0.0
    # Approximate, not accounting for losses
    # Stall torque x gear radius
    # (85 kg*cm * 9.8 m/s^2 * 0.01 m/cm) / 0.008 m
    MAX_EFFORT = 1041.25  # Newtons
    # For reference, "rated" effort is ~1/3 of stall torque: 347.0833 N

    # How close to the commanded position counts as having reached it. 1 mm of
    # a 50 mm stroke; the value the GripperCommand action result has always
    # used, kept here so the topic cannot answer the same question differently.
    GOAL_POSITION_TOL_M = 0.001

    # Object-detection status values. These MIRROR the constants on
    # ar_gripper_interfaces/GripperState, by name and by number -- this module
    # is deliberately ROS-free (see the module docstring) so it cannot import
    # them, and a non-ROS consumer needs them just as much as the node does.
    # test_grasp_state.py asserts the two sets stay equal.
    OBJECT_DETECTION_UNKNOWN = 0
    OBJECT_DETECTION_DETECTED_OPENING = 1
    OBJECT_DETECTION_DETECTED_CLOSING = 2
    OBJECT_DETECTION_NO_OBJECT = 3
    OBJECT_DETECTION_OPENING = 4
    OBJECT_DETECTION_CLOSING = 5

    def __init__(
        self,
        port="/dev/ttyUSB0",
        baud=115200,
        servo_id=1,
        name="primary",
        calibration_path=DEFAULT_CALIBRATION_PATH,
        device=None,
        start_checks=True,
        homing=Gripper.HOMING_CLOSE,
    ):
        """Open the bus, build the gripper and run the read-only start checks.

        Nothing moves, ever, as a result of constructing this. Whatever state
        the gripper is found in, construction succeeds; a doubtful state locks
        the regular commands (``set_goal``, ``open``, ``close``, ``release``,
        ``halt``, ``write_goal_ticks``), which then raise :class:`GripperLocked`
        naming the reason and the way out. ``lock`` says what it is.

        :param port: serial port to open (ignored when ``device`` is injected).
        :param baud: baud rate for the RS-485 bus.
        :param servo_id: Feetech servo RS-485 ID for this gripper.
        :param name: gripper name (used for the joint name, logging and the
            default record file).
        :param calibration_path: the calibration record file; ``{name}`` is
            replaced by ``name``. Defaults to one file per gripper under
            XDG_STATE_HOME, the same file the ROS node uses. ``None`` keeps the
            record in memory only (hardware-free backends, tests).
        :param device: an already-open ``USB2FeetechDevice`` to share (the ROS
            node injects one device across all grippers on the bus). When
            ``None`` a new device is opened from ``port``/``baud``.
        :param start_checks: run the start checks now (default). ``False``
            leaves the gripper locked "not calibrated" until
            :meth:`run_start_checks` is called, for a caller that has to do
            something first (the ROS node advertises its endpoints).
        :param homing: which hard stop :meth:`calibrate` homes against.
        """
        self.name = name
        if calibration_path:
            calibration_path = calibration_path.format(name=name)
        self._calibration_path = calibration_path

        if device is None:
            device = USB2FeetechDevice(port, baudrate=baud)
        self._device = device
        self.gripper = Gripper(
            device,
            name,
            servo_id,
            store=CalibrationStore(calibration_path),
            homing=homing,
        )
        self._holding_torque = self.gripper.HOLDING_TORQUE
        # Last position this driver commanded, in metres, or None when nothing
        # is outstanding (nothing commanded yet, torque released, just homed).
        # Every command path below maintains it; the ROS node assigns it
        # directly because its action drives ``self.gripper`` rather than going
        # through ``set_goal``. Without it "stopped BEFORE the requested
        # position" has nothing to be measured against.
        self._goal_position_m = None
        # The last state read in full, reported again (marked locked) while
        # a servo fault makes every read fail.
        self._last_state = None

        if start_checks:
            self.run_start_checks()

    # -- start checks, locks, calibration (maintenance) ------------------------------
    def run_start_checks(self):
        """Run the read-only start checks (see ``ar_gripper.calibration``).

        :returns: the :class:`~ar_gripper.calibration.StartCheckReport`;
            ``str()`` of it is one line per check.
        """
        return self.gripper.start_checks()

    @property
    def lock(self):
        """The lock on the regular commands, or ``None`` when ready."""
        return self.gripper.lock

    @property
    def locked(self):
        return self.gripper.locked

    def acknowledge(self, reason):
        """Clear the named lock if its cause allows; see ``Gripper.acknowledge``.

        :returns: ``(accepted, message)``.
        """
        return self.gripper.acknowledge(reason)

    def calibrate(self, jaws_empty=False):
        """Home on request, measuring first and committing last.

        See ``Gripper.calibrate``. :returns: a ``CalibrationResult`` (truthy on
        success, ``.message``, ``.steps``).
        """
        # Homing re-references position, and moves the fingers itself; whatever
        # was commanded beforehand describes nothing that is still true.
        self._goal_position_m = None
        return self.gripper.calibrate(jaws_empty=jaws_empty)

    def nullify_calibration(self):
        """Mark the calibration invalid now: use it when maintenance STARTS."""
        self.gripper.nullify("nullify command")

    def maintenance_move(self, ticks, torque, wait_s=0.0):
        """Raw move regardless of lock; nullifies the calibration."""
        self._goal_position_m = None
        return self.gripper.maintenance_move(ticks, torque, wait_s=wait_s)

    def maintenance_release(self):
        """Torque off regardless of lock; nullifies the calibration."""
        self._goal_position_m = None
        return self.gripper.maintenance_release()

    def _require_unlocked(self, what):
        lock = self.gripper.lock
        if lock is not None:
            raise GripperLocked(lock, what)

    # -- state / reads ----------------------------------------------------------------
    @property
    def is_calibrated(self):
        return self.gripper.calibrated

    @property
    def holding_torque(self):
        return self._holding_torque

    @holding_torque.setter
    def holding_torque(self, value):
        if value < 0 or value >= self.gripper.OVERLOAD_TORQUE:
            raise ValueError(
                f"Holding torque {value} must be between 0 and "
                f"{self.gripper.OVERLOAD_TORQUE}"
            )
        self._holding_torque = value

    def get_position(self, unit="m"):
        """Live gripper position in ``"m"``, ``"percent"``, or ``"ticks"``."""
        if unit == "ticks":
            return self.gripper.get_servo_position()
        percent = self.gripper.get_position()
        if unit == "percent":
            return percent
        if unit == "m":
            return self.percent_to_stroke(percent)
        raise ValueError(f"unit must be 'm', 'percent', or 'ticks', not {unit!r}")

    @property
    def goal_position_m(self):
        """Last commanded position in metres, or ``None`` if none is outstanding."""
        return self._goal_position_m

    @goal_position_m.setter
    def goal_position_m(self, value):
        self._goal_position_m = None if value is None else float(value)

    @classmethod
    def derive_grasp_state(cls, position_m, effort_N, goal_position_m, calibrated):
        """Decide, from one instant's measurements, what the fingers did.

        The single definition of "reached the goal" / "stalled" / "detected an
        object" in this driver. The GripperCommand action result and the
        ``~/gripper_state`` topic both report those, about the same gripper, and
        a consumer that saw them disagree would have no way to tell which was
        right -- so there is one derivation and both call it.

        The direction is read off the goal rather than tracked separately: a
        move that stopped short stopped somewhere BETWEEN where it started and
        where it was sent, so the sign of ``goal - position`` is the sign of the
        travel that was interrupted. Closed is 0 m and open is 0.05 m, so a goal
        below the current position was a close.

        Direction is reported whether or not anything stopped the fingers, which
        is what separates ``OPENING``/``CLOSING`` from ``DETECTED_OPENING``/
        ``DETECTED_CLOSING``: the first pair says which way the fingers are being
        sent, the second adds that something is in the way. ``UNKNOWN`` is
        reserved for the cases where the question genuinely has no answer --
        nothing commanded, or a position that is not referenced to anything.

        :param position_m: measured finger position, metres.
        :param effort_N: measured effort, newtons, signed by the direction
            the servo pushes.
        :param goal_position_m: last commanded position in metres, or ``None``.
        :param calibrated: whether position means anything yet.
        :returns: a :class:`GraspState`.
        """
        commanded = goal_position_m is not None
        reached_goal = commanded and isclose(
            position_m, goal_position_m, abs_tol=cls.GOAL_POSITION_TOL_M
        )
        # Stopped short of where it was sent, while still pushing: something is
        # in the way. Effort alone does not mean contact -- holding torque at
        # the goal reads the same -- which is why both halves are required.
        # Effort is signed by the direction the servo pushes, so it is the size
        # that says whether anything is pushing.
        stalled = commanded and not reached_goal and abs(effort_N) > 0

        closing = commanded and goal_position_m < position_m
        if not commanded or not calibrated:
            status = cls.OBJECT_DETECTION_UNKNOWN
        elif reached_goal:
            status = cls.OBJECT_DETECTION_NO_OBJECT
        elif stalled:
            status = (
                cls.OBJECT_DETECTION_DETECTED_CLOSING
                if closing
                else cls.OBJECT_DETECTION_DETECTED_OPENING
            )
        else:
            # Short of the goal and pushing against nothing: the move is still in
            # flight, and nothing is decided about CONTACT until the fingers
            # settle. The direction is decided, though, and it is reported.
            #
            # This used to be UNKNOWN, which is a different claim -- "no command
            # has ever been issued" -- and collapsing the two lost the only thing
            # that distinguishes a release from a loss. Both begin with the
            # fingers leaving a stall and travelling under no load; they differ
            # solely in which way they were sent, which is known here and was
            # being thrown away.
            status = (
                cls.OBJECT_DETECTION_CLOSING if closing else cls.OBJECT_DETECTION_OPENING
            )
        return GraspState(reached_goal, stalled, status)

    def grasp_state(self, state=None):
        """Live :class:`GraspState`, measured against the last commanded goal.

        :param state: a snapshot from :meth:`get_state` to reuse. A caller that
            wants both should take one snapshot and pass it, rather than paying
            for a second round of bus reads that would describe a slightly
            different instant.
        """
        if state is None:
            state = self.get_state()
        return self.derive_grasp_state(
            state["position_m"],
            state["effort_N"],
            self._goal_position_m,
            state["calibrated"],
        )

    def get_state(self):
        """Snapshot of gripper state as a plain dict (all reads are live).

        Also the running fault check: a servo fault makes every read fail, and
        the first one that does latches the "servo fault" lock. The snapshot
        then repeats the last good readings, with the lock, rather than raising
        -- a faulted gripper still has to be able to say that it is locked.
        """
        try:
            # Status first: the one read that reports a fault instead of
            # raising on it, so a fault latches whichever way it shows up.
            self.gripper.check_status()
            percent = self.gripper.get_position()
            load = self.gripper.get_effort()
            state = {
                "position_m": self.percent_to_stroke(percent),
                "position_pct": percent,
                "ticks": self.gripper.get_servo_position(),
                "load": load,
                "effort_N": self.percent_to_effort(load),
                "temperature": self.gripper.get_temperature(),
                "moving": bool(self.gripper.servo.moving_sign),
            }
        except ResponseError as exc:
            self.gripper.latch_fault(exc.value, "reading state")
            if self._last_state is None:
                raise
            state = dict(self._last_state, moving=False)
        else:
            self._last_state = state
        lock = self.gripper.lock
        state.update(
            calibrated=self.gripper.calibrated,
            locked=lock is not None,
            lock_reason="" if lock is None else lock.reason.value,
            lock_detail="" if lock is None else lock.detail,
        )
        return state

    # -- commands ---------------------------------------------------------------------
    def set_goal(self, pos, unit="m", effort=None, blocking=True):
        """Command a position.

        :param pos: target position in ``unit``.
        :param unit: ``"m"`` (default), ``"percent"``, or ``"ticks"``.
        :param effort: closing effort in Newtons; ``None`` uses full motor torque.
        :param blocking: when ``True`` (default) run the managed grasp (waits for
            stall/stop, applies holding torque) — use for discrete grasps. When
            ``False`` set the closing torque and write the goal once without
            waiting; for tighter loop-rate control prefer ``write_goal_ticks``.
        """
        percent = self._to_percent(pos, unit)
        self._require_unlocked("set_goal")
        closing_torque = (
            self.gripper.MAX_TORQUE
            if effort is None
            else self.effort_to_percent(effort)
        )
        if blocking:
            self._goal_position_m = self.percent_to_stroke(percent)
            return self.gripper.goto_position(
                percent, closing_torque, holding_torque=self._holding_torque
            )
        # Non-blocking: honor exact ticks when the caller gave ticks (the percent
        # round-trip would quantize them to ~39-tick buckets); otherwise convert
        # the target percent to ticks.
        ticks = int(pos) if unit == "ticks" else self._percent_to_ticks(percent)
        self.gripper.set_torque(closing_torque)
        self.write_goal_ticks(ticks)
        return None

    def write_goal_ticks(self, ticks):
        """Fast, non-blocking raw goal write (thin wrapper over ``goal_position``).

        For loop-rate policy control. Assumes torque is already enabled (e.g. by a
        prior ``set_goal`` / ``close``); this only writes the target position.
        """
        ticks = int(ticks)
        self._require_unlocked("write_goal_ticks")
        self._goal_position_m = self.percent_to_stroke(self._to_percent(ticks, "ticks"))
        self.gripper.servo.goal_position = ticks

    def open(self):
        """Fully open at full torque."""
        self._require_unlocked("open")
        self._goal_position_m = self.FINGER_OPEN_POS
        return self.gripper.open()

    def close(self):
        """Fully close at full torque (holding torque applied on stall)."""
        self._require_unlocked("close")
        self._goal_position_m = self.FINGER_CLOSED_POS
        return self.gripper.goto_position(
            0, self.gripper.MAX_TORQUE, holding_torque=self._holding_torque
        )

    def release(self):
        """Disable torque so the fingers go slack (regular channel)."""
        self._require_unlocked("release")
        # Slack fingers are not on their way anywhere: no goal is outstanding,
        # and wherever they end up says nothing about what they stopped on.
        self._goal_position_m = None
        return self.gripper.release()

    def halt(self):
        """Stop motion by commanding the current position as the goal."""
        self._require_unlocked("halt")
        # The goal becomes wherever the fingers are, so nothing is outstanding
        # and nothing was stopped short of anything.
        self._goal_position_m = None
        return self.gripper.halt()

    # -- unit conversions -------------------------------------------------------------
    def _to_percent(self, pos, unit):
        if unit == "percent":
            return pos
        if unit == "m":
            return self.stroke_to_percent(pos)
        if unit == "ticks":
            # Inverse of _percent_to_ticks; matches Gripper.get_position().
            return 100.0 - Gripper._down_scale(
                pos - Gripper._POSITION_MIN, Gripper._TOTAL_STEPS
            )
        raise ValueError(f"unit must be 'm', 'percent', or 'ticks', not {unit!r}")

    @staticmethod
    def _percent_to_ticks(percent):
        # Matches the servo_position math inside Gripper.goto_position().
        return (
            Gripper._scale(100.0 - percent, Gripper._TOTAL_STEPS)
            + Gripper._POSITION_MIN
        )

    # -- unit maps (moved verbatim from the ROS node so both consumers share them) ----
    @classmethod
    def percent_to_stroke(cls, percent):
        stroke = cls.FINGER_CLOSED_POS + (percent - cls.MIN_PERCENT) * (
            cls.FINGER_OPEN_POS - cls.FINGER_CLOSED_POS
        ) / (cls.MAX_PERCENT - cls.MIN_PERCENT)

        # If the input is within range, but the output is not, it's a computation error,
        # so clamp to min or max. If the input is not, return the raw output.
        if cls.MIN_PERCENT <= percent <= cls.MAX_PERCENT:
            if stroke < cls.FINGER_CLOSED_POS:
                stroke = cls.FINGER_CLOSED_POS
            elif stroke > cls.FINGER_OPEN_POS:
                stroke = cls.FINGER_OPEN_POS

        return stroke

    @classmethod
    def stroke_to_percent(cls, stroke):
        percent = cls.MIN_PERCENT + (stroke - cls.FINGER_CLOSED_POS) * (
            cls.MAX_PERCENT - cls.MIN_PERCENT
        ) / (cls.FINGER_OPEN_POS - cls.FINGER_CLOSED_POS)

        # If the input is within range, but the output is not, it's a computation error,
        # so clamp to min or max. If the input is not, return the raw output.
        if cls.FINGER_CLOSED_POS <= stroke <= cls.FINGER_OPEN_POS:
            if percent < cls.MIN_PERCENT:
                percent = cls.MIN_PERCENT
            elif percent > cls.MAX_PERCENT:
                percent = cls.MAX_PERCENT

        return percent

    @classmethod
    def percent_to_effort(cls, percent):
        effort = cls.MIN_EFFORT + (percent - cls.MIN_PERCENT) * (
            cls.MAX_EFFORT - cls.MIN_EFFORT
        ) / (cls.MAX_PERCENT - cls.MIN_PERCENT)

        # If the input is within range, but the output is not, it's a computation error,
        # so clamp to min or max. If the input is not, return the raw output.
        if cls.MIN_PERCENT <= percent <= cls.MAX_PERCENT:
            if effort < cls.MIN_EFFORT:
                effort = cls.MIN_EFFORT
            elif effort > cls.MAX_EFFORT:
                effort = cls.MAX_EFFORT

        return effort

    @classmethod
    def effort_to_percent(cls, effort):
        percent = cls.MIN_PERCENT + (effort - cls.MIN_EFFORT) * (
            cls.MAX_PERCENT - cls.MIN_PERCENT
        ) / (cls.MAX_EFFORT - cls.MIN_EFFORT)

        # If the input is within range, but the output is not, it's a computation error,
        # so clamp to min or max. If the input is not, return the raw output.
        if cls.MIN_EFFORT <= effort <= cls.MAX_EFFORT:
            if percent < cls.MIN_PERCENT:
                percent = cls.MIN_PERCENT
            elif percent > cls.MAX_PERCENT:
                percent = cls.MAX_PERCENT

        return percent
