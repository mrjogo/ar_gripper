import logging
import time
from collections import namedtuple
from math import isclose
from threading import Event, Thread
from threading import Lock as ThreadLock
from time import monotonic as _real_monotonic

from ar_gripper.calibration import (
    NO_ANSWER_ERRORS,
    CalibrationRecord,
    CalibrationStore,
    Lock,
    LockReason,
    now_iso,
    read_hold,
    run_start_checks,
)
from ar_gripper.feetech import FeetechSMSServo, ResponseError

logger = logging.getLogger(__name__)


class CalibrationError(Exception):
    """A calibration run could not finish."""


class CalibrationRejected(CalibrationError):
    """A calibration run finished measuring, and the result was not trusted."""


class GripperLocked(RuntimeError):
    """A regular command refused because the gripper is locked.

    ``lock`` is the :class:`~ar_gripper.calibration.Lock`: its reason, the
    detail, and (in its ``str``) the way out.
    """

    def __init__(self, lock, what="command"):
        self.lock = lock
        super().__init__(f"{what} refused, gripper is locked: {lock}")


class CalibrationResult(namedtuple("CalibrationResult", "success message steps")):
    """What :meth:`Gripper.calibrate` did. Truthy on success.

    ``steps`` are the numbered progress lines, in order -- the same lines the
    log gets as they happen -- so a caller can print exactly how far it got.
    """

    def __bool__(self):
        return bool(self.success)


class Deadline:
    """A wait bounded on the driver's clock, with a real-time backstop.

    Every wait in this module is measured with the module-level ``time``, which
    a caller may replace (``mock.py`` does, and so does the Isaac backend).
    Against a simulator that clock is *simulated* time, which is the right unit
    for reasoning about a move: the simulator can run at any real-time factor,
    and a move's budget is a property of the motion, not of how fast the
    machine happens to be simulating it.

    It also means a simulator that STOPS makes the deadline unreachable. Sim
    time never advances, the wait never expires, and the move hangs forever --
    holding the action's lock, so every later goal hangs too and the driver
    needs a restart. Pausing the simulator or reloading its stage is a routine
    thing to do. So each wait also carries a real-time backstop at
    ``WALL_BACKSTOP_FACTOR`` times its budget, which cannot be reached while
    the simulator is merely slow: the worst real-time factor measured on this
    stack is 0.68, and the backstop only trips below 1 / WALL_BACKSTOP_FACTOR.

    ``expired()`` reports *which* deadline tripped, because "timed out" on its
    own does not distinguish a move that failed from a simulator that stopped,
    and those have nothing in common to investigate.
    """

    WALL_BACKSTOP_FACTOR = 3.0

    def __init__(self, seconds):
        self._seconds = seconds
        self._wall_seconds = seconds * self.WALL_BACKSTOP_FACTOR
        self._expiry = time.time() + seconds
        self._wall_expiry = _real_monotonic() + self._wall_seconds

    def elapsed(self):
        """Seconds on the driver's clock since this deadline was created."""
        return time.time() - (self._expiry - self._seconds)

    def expired(self):
        """None while both bounds hold, else a description of the one that tripped."""
        if time.time() >= self._expiry:
            return f"{self._seconds:g} s elapsed on the driver's clock"
        if _real_monotonic() >= self._wall_expiry:
            return (
                f"wall-clock backstop: {self._wall_seconds:g} s of real time passed "
                f"without {self._seconds:g} s passing on the driver's clock, so the "
                "simulator is stopped, paused, or running far below real time"
            )
        return None


class Gripper:
    _POSITION_MAX = 4095  # griper closed
    _POSITION_MIN = 150  # gripper open
    _TOTAL_STEPS = _POSITION_MAX - _POSITION_MIN

    # All torques are absolute percentages of the motor stall torque, regardless of what
    # MAX_TORQUE is set to
    MAX_TORQUE = 100
    OVERLOAD_TORQUE = 30
    HOLDING_TORQUE = 10
    _CALIBRATION_TORQUE = 10

    _WAIT_CHECK_TIME_S = 0.1
    # The inrush wait in _goto_position has nothing to read and nothing to do,
    # so it yields between checks instead of spinning. A bare `continue` loop
    # holds the GIL for whole scheduler quanta at a time, which on the ROS node
    # starves every other Python thread in the process for the length of the
    # window -- measured as the joint-state subscription callback not running
    # within 61 ms of a message that had already arrived on time. Much shorter
    # than _WAIT_CHECK_TIME_S because this one only has to bound the overshoot
    # past INRUSH_TIME.
    _INRUSH_POLL_TIME_S = 0.005

    # -- finger service ------------------------------------------------------
    # Removing and refitting the fingers. Opening is a move: driven against the
    # person pulling, for as long as the work takes, and stopped when told to.
    # Closing is not a move at all -- the two fingers are racks on one pinion,
    # so seating them evenly needs the pinion free to turn while a person
    # pushes each one in by hand, not driven toward closed (which pushes only
    # the finger already engaged and cocks the other against the carriage).
    #
    # The torque is the one calibration already uses. That value was chosen to
    # push the carriage into a hard stop without hurting anything, which is
    # the same requirement the open drive has -- enough to keep the carriage
    # moving while a finger is worked out of it, low enough that a hand can
    # hold it still. Aliased rather than copied so the two cannot drift apart
    # and leave the open drive pushing harder than the one the driver already
    # trusts against a stop.
    FINGER_SERVICE_TORQUE = _CALIBRATION_TORQUE
    # Longest the open drive will push without being told to stop. Long enough
    # for a two-handed job, short enough that a service call forgotten with the
    # operator out of the room does not leave the motor pushing all afternoon.
    FINGER_SERVICE_MAX_S = 60.0
    # Open is the LOW-count side (see _POSITION_MIN / _POSITION_MAX), and 0 is
    # below the calibrated open stop -- which is the point.
    _FINGER_SERVICE_OPEN_GOAL = 0
    # Re-reference and re-command once the encoder gets this close to the goal,
    # so the drive never runs out of travel while the operator is still pulling.
    _FINGER_SERVICE_REARM_TICKS = 100
    _FINGER_SERVICE_JOIN_S = 5.0

    # -- calibration ----------------------------------------------------------
    # How the reference is found. "close" homes against the fingers meeting,
    # which is the only stop the current fingers have. A gripper with a rigid
    # open stop would home against that instead, so it could never squeeze
    # anything; that variant is not written yet, and asking for it is refused
    # rather than approximated.
    HOMING_CLOSE = "close"
    HOMING_VARIANTS = (HOMING_CLOSE,)
    # The load (percent) that counts as the fingers meeting during homing. A
    # stalled close reads the load register at exactly the torque limit, so the
    # limit itself has no margin: one count of sag (9.9 %) would read as "not
    # touching yet".
    _CONTACT_LOAD = 0.8 * _CALIBRATION_TORQUE
    # Closing moves allowed to find the stop. Each one re-references the count
    # to 2048 and travels to 4095, so three cover more than the whole stroke.
    _HOMING_TRIES = 3
    _RETREAT_TICKS = 50
    _RETREAT_STEPS = 5
    # How far the measured closed stop may sit from the recorded one before
    # calibrate refuses to trust it. A stop on an object in the jaws lands
    # thousands of ticks short; this has to sit above how much the stop moves
    # between two clean homings. ~1.9 mm of finger travel. To be tuned on the
    # bench (finger refit vs object in the jaws).
    CLOSED_STOP_TOLERANCE_TICKS = 150
    # A start reading further than this outside [open end, closed stop] cannot
    # be a good position: 5 % of the stroke, about 2.5 mm per finger.
    RANGE_MARGIN_TICKS = round(0.05 * _TOTAL_STEPS)
    # After a rejected calibration puts the old zero back, the position must
    # read within this of where the old reference says it is.
    _RESTORE_TOLERANCE_TICKS = 20

    def __init__(self, device, name, servo_id, store=None, homing=HOMING_CLOSE):
        """Build the gripper. Nothing is read from or written to the servo here.

        The servo object is built without probing the bus, so a gripper whose
        servo is unplugged still comes up -- locked, saying why -- instead of
        taking the process down. Call :meth:`start_checks` to find out what
        state it is in; until then it is locked "not calibrated".

        :param store: where the calibration record lives
            (:class:`~ar_gripper.calibration.CalibrationStore`); in memory when
            omitted.
        :param homing: which stop :meth:`calibrate` homes against.
        """
        if homing not in self.HOMING_VARIANTS:
            raise ValueError(
                f"homing {homing!r} is not implemented; one of {self.HOMING_VARIANTS}"
            )
        self.name = name
        self.homing = homing
        self.servo = FeetechSMSServo(device, servo_id, probe=False)
        self.store = store if store is not None else CalibrationStore(None)
        self._record = None
        self._lock = Lock(LockReason.NOT_CALIBRATED, "start checks have not run")
        self._last_report = None
        self._calibrating = False
        self._ever_ready = False
        # Calibration and a managed move both drive the servo for seconds;
        # neither may start while the other runs.
        self._motion_lock = ThreadLock()
        self._aborted = False
        self._aborted_lock = ThreadLock()
        self._finger_service_lock = ThreadLock()
        self._finger_service_stop = Event()
        self._finger_service_thread = None

    @property
    def calibrated(self):
        """The calibration record is valid (whether or not a lock is in force)."""
        record = self._record
        return record is not None and record.valid and not self._calibrating

    @property
    def lock(self):
        """The :class:`~ar_gripper.calibration.Lock` on the regular channel, or None."""
        return self._lock

    @property
    def locked(self):
        return self._lock is not None

    @property
    def record(self):
        return self._record

    @property
    def last_report(self):
        """The last :class:`~ar_gripper.calibration.StartCheckReport`, or None."""
        return self._last_report

    def abort(self):
        with self._aborted_lock:
            self._aborted = True

    def _is_aborted(self):
        with self._aborted_lock:
            return self._aborted

    # -- start checks and locks -------------------------------------------------------
    def start_checks(self, skip_holding=False):
        """Run the read-only start checks and lock or unlock accordingly.

        Nothing is written to the servo before the checks have run. Only a
        gripper found READY gets its configuration registers written (and the
        torque limit is not one of them: it is set per move). A check that
        proves the record wrong (5, 6) nullifies it, on disk, at once.

        :returns: the :class:`~ar_gripper.calibration.StartCheckReport`; its
            ``lines()`` are also logged, one per check.
        """
        record = self.store.load()
        report = run_start_checks(
            self.servo,
            record,
            open_ticks=self._POSITION_MIN,
            stroke_ticks=self._TOTAL_STEPS,
            margin_ticks=self.RANGE_MARGIN_TICKS,
            skip_holding=skip_holding,
        )
        if report.nullify and record is not None and record.valid:
            record = record.nullified(f"start check ({report.lock.reason.value})")
            self.store.save(record)
        self._record = record
        self._lock = report.lock
        self._last_report = report
        for line in report.lines():
            (logger.info if report.ready else logger.warning)(
                f"gripper {self.name} start check {line}"
            )
        if report.ready:
            try:
                self._configure_servo()
                self._apply_calibrated_limits()
            except ResponseError as exc:
                self.latch_fault(exc.value, "writing the configuration")
                return report
            except NO_ANSWER_ERRORS as exc:
                self._lock = Lock(
                    LockReason.SERVO_NOT_ANSWERING,
                    f"stopped answering while writing the configuration ({exc})",
                )
                return report
            self._ever_ready = True
        return report

    def acknowledge(self, reason):
        """Clear the named lock, if its cause allows it; then re-run the checks.

        Only the three locks whose way out is "acknowledge" can be cleared this
        way, and only by naming the one in force: an acknowledge is a statement
        about one specific doubt, not a reset. "Servo not answering" and "servo
        fault" clear only if the cause has gone (the checks run again from the
        top). "Holding at start" clears with the hold still there: that is its
        point -- the calibration is kept, and the regular channel can put the
        item down in a controlled way.

        The remaining checks run again afterwards, so an acknowledged hold on a
        gripper with no record lands in "not calibrated" next.

        :returns: ``(accepted, message)``. ``accepted`` says the named lock was
            cleared; ``message`` says what the gripper is now.
        """
        current = self._lock
        wanted = LockReason.parse(reason)
        if current is None:
            return False, "nothing to acknowledge: the gripper is ready"
        if wanted is None:
            return False, (
                f"unknown lock reason {reason!r}; the lock in force is: {current}"
            )
        if wanted is not current.reason:
            return False, f"the lock in force is: {current}; not {wanted.value!r}"
        if wanted.way_out != "acknowledge":
            return False, f"{wanted.value!r} is cleared only by a calibration"
        report = self.start_checks(
            skip_holding=wanted is LockReason.HOLDING_AT_START or self._ever_ready
        )
        if report.lock is not None and report.lock.reason is wanted:
            return False, f"still {report.lock} -- the cause has not cleared"
        state = "ready" if report.ready else f"now locked: {report.lock}"
        return True, f"{wanted.value} acknowledged; {state}"

    def nullify(self, by="nullify command"):
        """Mark the calibration record invalid, on disk, now.

        For the start of any maintenance: the next start is then "not
        calibrated" whatever happens in between, so a recalibration cannot be
        forgotten. Every maintenance-channel action calls this itself.

        The regular channel locks "not calibrated", replacing a "holding at
        start" (leaving that lock by a maintenance action gives up the
        calibration). A "servo fault" or "servo not answering" lock stays: its
        cause still has to be acknowledged.
        """
        record = self._record if self._record is not None else self.store.load()
        if record is not None and record.valid:
            record = record.nullified(by)
            self.store.save(record)
            logger.warning(f"gripper {self.name}: calibration nullified by {by}")
        self._record = record
        lock = self._lock
        if lock is None or lock.reason not in (
            LockReason.SERVO_NOT_ANSWERING,
            LockReason.SERVO_FAULT,
        ):
            self._lock = Lock(LockReason.NOT_CALIBRATED, f"nullified by {by}")

    def latch_fault(self, bits, where=""):
        """Lock "servo fault" after a fault seen while running.

        Same lock and same rules as start check 2: calibration kept, no retry,
        no rehome; acknowledge once the fault has cleared.
        """
        detail = FeetechSMSServo.describe_status(bits)
        if where:
            detail += f" ({where})"
        lock = self._lock
        if lock is not None and lock.reason is LockReason.SERVO_FAULT:
            return
        self._lock = Lock(LockReason.SERVO_FAULT, detail)
        logger.error(
            f"gripper {self.name}: servo fault, regular channel locked: {detail}"
        )

    def check_status(self):
        """Read the servo's status register once; latch a fault if one is set.

        :returns: the fault bits (0 when clear). Raises only if the servo does
            not answer.
        """
        status, err = self.servo.read_status()
        bits = status | err
        if bits:
            self.latch_fault(bits, "status register")
        return bits

    # -- calibrate --------------------------------------------------------------------
    def calibrate(self, jaws_empty=False):
        """Home the gripper, measuring first and committing last.

        Only ever on request. The stop is found at low torque in the servo's
        EXISTING reference, checked against the last record where there is one
        (a nullified record still counts), and only then is the servo re-zeroed
        and a new record written. A rejected run puts the servo's zero back
        exactly as it was, releases torque, and says why.

        Refused before anything moves while the servo reports a fault or is
        driving a hold.

        :param jaws_empty: the caller's statement that nothing is between the
            fingers. Required when there is no record in this servo's reference
            to check the stop against (first calibration, a new servo), and to
            accept a stop outside the tolerance of the recorded one (fingers
            refitted). Without it, both are refused.
        :returns: :class:`CalibrationResult`, truthy on success. Its ``steps``
            are also logged as they happen.
        """
        if not self._motion_lock.acquire(blocking=False):
            return CalibrationResult(
                False, "refused: a move or another calibration is running", []
            )
        try:
            return self._calibrate(jaws_empty)
        finally:
            self._motion_lock.release()

    def _calibrate(self, jaws_empty):
        servo = self.servo
        steps = []

        def step(text):
            steps.append(text)
            logger.info(f"calibrate {self.name}: {text}")

        def refuse(text):
            logger.warning(f"calibrate {self.name}: refused: {text}")
            return CalibrationResult(False, f"refused, nothing moved: {text}", steps)

        if self.finger_service_open_active:
            return refuse("the finger-service open drive is running; stop it first")

        # -- preconditions, read-only ---------------------------------------------
        try:
            status, err = servo.read_status()
        except NO_ANSWER_ERRORS as exc:
            return refuse(f"servo not answering ({exc})")
        if status | err:
            return refuse(
                f"servo reports a fault ({servo.describe_status(status | err)}); "
                "acknowledge it once it has cleared"
            )
        try:
            hold = read_hold(servo)
            if hold.holding:
                return refuse(f"the servo is driving a hold ({hold}); release it first")
            start = servo.present_position
            offset = servo.position_correction
            offset_raw = servo.position_correction_raw
            model = servo.model_bytes
            limits = (servo.min_position_limit, servo.max_position_limit)
            limits_raw = servo.position_limits_raw
        except ResponseError as exc:
            return refuse(f"servo reports a fault ({servo.describe_status(exc.value)})")
        except NO_ANSWER_ERRORS as exc:
            return refuse(f"servo not answering ({exc})")
        record = self.store.load()
        comparable = (
            record is not None
            and record.zero_offset == offset
            and (not record.model or record.model == model)
        )
        step(
            f"1/6 read-only: position {start}, zero offset {offset}, limits "
            f"{limits[0]}..{limits[1]}, record: "
            + (
                "none"
                if record is None
                else f"{'valid' if record.valid else record.note}, closed stop "
                f"{record.closed_stop_ticks}, zero offset {record.zero_offset}"
                + ("" if comparable else " (different zero: not comparable)")
            )
        )
        if not comparable and not jaws_empty:
            return refuse(
                "there is no record in this servo's reference to check the stop "
                "against, so a stop on something in the jaws would look exactly "
                "like a good calibration. Make sure the jaws are empty, then call "
                "again with jaws_empty"
            )

        previous = (self._record, self._lock)
        self._calibrating = True
        self._lock = Lock(LockReason.NOT_CALIBRATED, "calibration in progress")
        # Ticks to add to a reading in the temporary reference to get the same
        # point in the reference the servo had when this started.
        delta = 0
        committed = False
        try:
            self._configure_servo()
            servo.torque_limit = self._CALIBRATION_TORQUE
            self._set_if_different(servo, "min_position_limit", 0)
            self._set_if_different(servo, "max_position_limit", self._POSITION_MAX)

            # -- measure: close until the fingers meet --------------------------
            # Each closing move re-references the count to 2048 so there is
            # 2047 ticks of travel to command, and the change is folded into
            # `delta` so the stop can still be stated in the old reference.
            # The zero offset this overwrites is put back if the result is
            # rejected (see _undo_measurement).
            found = False
            for attempt in range(1, self._HOMING_TRIES + 1):
                before = servo.present_position
                servo.reset_current_position()
                delta += before - 2048
                servo.goal_position = self._POSITION_MAX
                if not self._wait_for_stop(servo):
                    raise CalibrationError(f"closing move {attempt} timed out")
                load = servo.present_load
                if abs(load) >= self._CONTACT_LOAD:
                    found = True
                    break
            if not found:
                raise CalibrationError(
                    f"no stop found in {self._HOMING_TRIES} closing moves"
                )
            stop_tmp = servo.present_position
            stop_old = stop_tmp + delta
            step(
                f"2/6 fingers met at {stop_old} (previous reference), load "
                f"{load:+.1f} %, after {attempt} closing move(s)"
            )

            for _ in range(self._RETREAT_STEPS):
                if not servo.present_load:
                    break
                servo.goal_position = servo.present_position - self._RETREAT_TICKS
                if not self._wait_for_stop(servo):
                    raise CalibrationError("retreat move timed out")
            else:
                if servo.present_load:
                    raise CalibrationError("could not retreat off the stop")
            retreat_tmp = servo.present_position
            step(
                f"3/6 backed off the stop by {stop_tmp - retreat_tmp} ticks to no load"
            )

            # -- check the result before anything is committed -------------------
            if comparable:
                deviation = stop_old - record.closed_stop_ticks
                tolerance = self.CLOSED_STOP_TOLERANCE_TICKS
                if abs(deviation) <= tolerance:
                    step(
                        f"4/6 stop is {deviation:+d} ticks from the recorded "
                        f"{record.closed_stop_ticks} (tolerance {tolerance}): plausible"
                    )
                elif jaws_empty:
                    step(
                        f"4/6 stop is {deviation:+d} ticks from the recorded "
                        f"{record.closed_stop_ticks}, outside {tolerance}; accepted "
                        "on the statement that the jaws are empty"
                    )
                else:
                    likely = (
                        "something is in the jaws, or the fingers were refitted"
                        if deviation < 0
                        else "the fingers were refitted, or the mesh changed"
                    )
                    raise CalibrationRejected(
                        f"the fingers met {deviation:+d} ticks from the recorded "
                        f"closed stop {record.closed_stop_ticks} (tolerance "
                        f"{tolerance}): {likely}. If the jaws are empty, call "
                        "again with jaws_empty"
                    )
            else:
                step(
                    "4/6 no comparable record; accepted on the statement that the "
                    "jaws are empty"
                )

            # -- commit -------------------------------------------------------------
            # From the first reset on, the old reference is gone; a failure from
            # here nullifies instead of restoring.
            committed = True
            servo.reset_current_position()  # the no-load point reads 2048
            self.set_torque(0.5 * self.MAX_TORQUE)
            servo.goal_position = 0
            if not self._wait_for_stop(servo):
                raise CalibrationError("move to the middle of the stroke timed out")
            servo.reset_current_position()  # ...and now reads 4096
            # The retreat point now reads 4096, so 4095 (the closing goal and
            # the max limit) sits _RETREAT_TICKS short of where the fingers
            # met: an empty close stops there, never pressed into the stop.
            closed_stop = 4096 + (stop_tmp - retreat_tmp)
            servo.goal_position = self._POSITION_MIN
            if not self._wait_for_stop(servo):
                raise CalibrationError("could not open the fingers")
            self._apply_calibrated_limits()
            self.set_torque(self.HOLDING_TORQUE)
            new_record = CalibrationRecord(
                valid=True,
                closed_stop_ticks=closed_stop,
                zero_offset=servo.position_correction,
                model=model,
                time=now_iso(),
                note="calibrate",
            )
            self.store.save(new_record)
            step(
                f"5/6 re-zeroed: closed stop now reads {closed_stop}, zero offset "
                f"{new_record.zero_offset}; fingers open at {self._POSITION_MIN}"
            )
            self._record = new_record
            self._calibrating = False
            self._lock = None
            self._ever_ready = True
            step(
                f"6/6 record written{'' if self.store.path is None else ' to ' + self.store.path}; ready"
            )
            return CalibrationResult(True, "calibrated", steps)
        except Exception as exc:
            self._calibrating = False
            text = str(exc) if isinstance(exc, CalibrationError) else repr(exc)
            if committed:
                self._release_quietly()
                self._record = previous[0]
                self.nullify(f"a calibration that failed after re-zeroing ({text})")
                outcome = "the servo was already re-zeroed, so the record is nullified"
            else:
                restored = self._undo_measurement(offset_raw, limits_raw, delta)
                self._record, self._lock = previous
                if restored:
                    outcome = "the servo's zero is back exactly as it was"
                else:
                    self.nullify("a calibration whose zero could not be restored")
                    outcome = (
                        "the old zero could NOT be verified, so the record is nullified"
                    )
            if isinstance(exc, ResponseError):
                self.latch_fault(exc.value, "during calibration")
            verb = "rejected" if isinstance(exc, CalibrationRejected) else "failed"
            message = f"{verb}: {text}; torque released; {outcome}"
            logger.error(f"calibrate {self.name}: {message}")
            return CalibrationResult(False, message, steps)

    def _undo_measurement(self, offset_raw, limits_raw, delta):
        """Put the zero and the limits back as found; True if verified.

        Torque comes off first, so nothing drives while the reference changes
        under it. The check is the arithmetic the measurement kept all along:
        a reading in the temporary reference plus ``delta`` is where the same
        point reads in the old one.
        """
        servo = self.servo
        self._release_quietly()
        try:
            reading_tmp = servo.present_position
            # Stored, not just written: the temporary re-zero stored ITS
            # offset (the re-zero command always does), so a plain write would
            # bring the temporary one back at the next power cycle.
            with servo.persistent_writes():
                servo.position_correction_raw = offset_raw
                if servo.position_limits_raw != limits_raw:
                    servo.position_limits_raw = limits_raw
            reading_old = servo.present_position
        except Exception as exc:
            logger.error(f"calibrate {self.name}: could not restore the zero: {exc!r}")
            return False
        expected = reading_tmp + delta
        # Compared around the circle: the offset register holds less than a
        # turn, so a reference that was counting past a turn may come back a
        # whole turn away and still be exactly the same reference.
        error = (reading_old - expected + 2048) % 4096 - 2048
        if abs(error) > self._RESTORE_TOLERANCE_TICKS:
            logger.error(
                f"calibrate {self.name}: zero restored but the position reads "
                f"{reading_old}, expected {expected}"
            )
            return False
        return True

    def _release_quietly(self):
        try:
            self.release()
        except Exception as exc:
            logger.exception(
                f"gripper {self.name}: could not cut torque: {exc!r} -- THE MOTOR "
                "MAY STILL BE DRIVING; power the servo down"
            )

    # -- maintenance channel ---------------------------------------------------------
    def maintenance_move(self, goal_ticks, torque, wait_s=0.0):
        """Raw move: any goal in 0..4095 at any torque, regardless of lock.

        The calibrated position limits come off, and the calibration is
        nullified first: after an arbitrary move nothing vouches for it.

        :param wait_s: 0 writes the goal and returns; more waits up to that long
            for the servo to stop.
        :returns: dict with ``position_ticks``, ``load`` and ``stopped``.
        """
        if not 0 <= goal_ticks <= self._POSITION_MAX:
            raise ValueError(f"goal {goal_ticks} outside 0..{self._POSITION_MAX}")
        if not 0 < torque <= self.MAX_TORQUE:
            raise ValueError(f"torque {torque} outside (0, {self.MAX_TORQUE}]")
        self.nullify("maintenance move")
        servo = self.servo
        self._configure_servo()
        self._set_if_different(servo, "min_position_limit", 0)
        self._set_if_different(servo, "max_position_limit", self._POSITION_MAX)
        self.set_torque(torque)
        servo.goal_position = int(goal_ticks)
        stopped = None
        if wait_s > 0:
            stopped = self._wait_for_stop(servo, timeout=wait_s)
        return {
            "position_ticks": servo.present_position,
            "load": servo.present_load,
            "stopped": stopped,
        }

    def maintenance_release(self):
        """Torque off, regardless of lock. Nullifies the calibration."""
        self.nullify("maintenance release")
        return self.release()

    # -- finger service -------------------------------------------------------------
    @property
    def finger_service_open_active(self):
        """Whether an open drive is currently pushing."""
        thread = self._finger_service_thread
        return thread is not None and thread.is_alive()

    def finger_service_open(self):
        """Keep driving the fingers open, past the calibrated stop, until stopped.

        For pulling the fingers out of the carriage: the servo has to go on
        pushing the carriage toward open for as long as the operator needs to
        work them free, which is neither a distance nor a duration the driver
        can know in advance. So this starts a background push and returns; the
        caller ends it with :meth:`finger_service_open_stop`, or
        ``FINGER_SERVICE_MAX_S`` ends it on its own.

        "Toward open" is the low-count side -- ``_POSITION_MIN`` (150) is open
        and ``_POSITION_MAX`` (4095) is closed -- so the goal is 0, below the
        calibrated open stop.

        Getting there needs the same two things ``_calibrate`` needs before its
        own hunt for the hard stop, for the same reasons:

        * The calibrated limits come off (see :meth:`_prepare_finger_service`).
          While ``min_position_limit`` is 150 the servo will not accept a goal
          below it, and 150 is exactly where this has to go past.
        * The encoder is re-referenced (``reset_current_position``) before each
          goal is written. The servo counts multi-turn, so after a jam --
          which is how the gripper got here -- ``present_position`` may be a
          long way outside the calibrated stroke, and "0" would then be a goal
          the carriage is already past, or thousands of ticks from. Resetting
          first makes the count 2048 whatever happened, so writing 0 is always
          a request to travel 2048 ticks toward open, and always means the same
          thing. It is what ``_calibrate``'s homing loop does before every
          attempt at 4095.

        Re-referencing is also what makes the push unbounded rather than one
        2048-tick move. When the encoder gets within ``_FINGER_SERVICE_REARM_TICKS``
        of the goal the loop resets and commands again, so there is always more
        travel available. A drive that is stalled against something does not
        re-arm and does not need to -- it is already pushing.

        :returns: ``True`` if a drive was started, ``False`` if one was already
            running (this does not restart or extend it).
        """
        with self._finger_service_lock:
            if self.finger_service_open_active:
                logger.warning("finger service: open drive already running")
                return False
            logger.info(
                f"finger service: driving gripper {self.name} open at "
                f"{self.FINGER_SERVICE_TORQUE:g}% torque for up to "
                f"{self.FINGER_SERVICE_MAX_S:g} s"
            )
            self._prepare_finger_service()
            self._finger_service_stop.clear()
            self._finger_service_thread = Thread(
                target=self._drive_finger_service_open,
                name=f"finger_service_open:{self.name}",
                daemon=True,
            )
            self._finger_service_thread.start()
            return True

    def finger_service_open_stop(self):
        """Stop the open drive and cut torque; report where the servo ended up.

        Safe to call when nothing is running: torque comes off either way. That
        is deliberate rather than defensive -- "stop" is what an operator with
        their hands in the machine reaches for, and it has to mean slack
        fingers whether or not the driver agrees that something was moving.

        :returns: the servo's present position, which is NOT a calibrated
            position: the drive re-references the encoder as it goes, so the
            number says where the count stands, not where the fingers are in a
            stroke that no longer exists. ``None`` if it could not be read --
            the stop itself still succeeded, and never raises.
        """
        with self._finger_service_lock:
            self._finger_service_stop.set()
            thread, self._finger_service_thread = self._finger_service_thread, None
        # Joined outside the lock: the drive loop never takes it, but holding a
        # lock across a join is how that stops being true by accident later.
        if thread is not None:
            thread.join(timeout=self._FINGER_SERVICE_JOIN_S)
            if thread.is_alive():
                logger.error(
                    "finger service: open drive did not stop within "
                    f"{self._FINGER_SERVICE_JOIN_S:g} s; cutting torque anyway"
                )
        # Unconditional, and after the join rather than instead of the loop's
        # own release: the loop cuts torque when it ends on its own bound, and
        # this covers the case where there was no loop at all.
        self._release_after_service("open drive")
        try:
            return self.servo.present_position
        except Exception as exc:
            # Reported, never raised. Torque is already off by this point, so
            # the fingers are safe and the stop SUCCEEDED -- failing the call
            # over a read would tell an operator the opposite of the truth at
            # the moment they most need to believe it.
            logger.exception(
                f"finger service: torque is off, but the servo position could "
                f"not be read back: {exc!r}"
            )
            return None

    def finger_service_close(self):
        """Release torque so the pinion freewheels; report where the servo is.

        Not a move: the two fingers are racks on one pinion, so inserting them
        squarely needs the pinion free to turn while the operator pushes each
        finger in by hand, not driven -- a driven close only pushes the finger
        already engaged and cocks the other one against the carriage. So there
        is nothing to wait for and nothing to command; this just cuts torque
        and returns.

        Callable repeatedly and safe to call whether or not anything is
        currently driving, same as :meth:`finger_service_open_stop` -- "close"
        here means "let the pinion turn", and that is true no matter what came
        before it. Assumes no open drive is running (the caller refuses that
        combination; the two are opposite requests and must not be issued at
        once).

        :returns: the servo's present position, on whatever reference was
            already in force -- this does not re-reference the encoder, so the
            number is only as meaningful as the calibration that was true a
            moment ago and is now gone. ``None`` if it could not be read -- the
            release itself still succeeded, and this never raises.
        """
        logger.info(
            f"finger service: releasing gripper {self.name} so the pinion is "
            "free -- push both fingers in by hand"
        )
        self.nullify("finger service close")
        self._release_after_service("release")
        try:
            return self.servo.present_position
        except Exception as exc:
            # Reported, never raised, for the same reason
            # finger_service_open_stop gives: torque is already off, so the
            # release SUCCEEDED, and failing the call over a read would tell
            # the operator the opposite of the truth.
            logger.exception(
                f"finger service: torque is off, but the servo position could "
                f"not be read back: {exc!r}"
            )
            return None

    def _prepare_finger_service(self):
        """Lift the calibrated limits, set the service torque, drop calibration.

        Exactly what ``_calibrate`` does before it goes looking for the hard
        stop, and for the same reason: the limits describe a stroke that is
        about to stop being true, and while they are in force the servo will
        not accept a goal outside them. ``position_correction`` goes with them
        -- it is the offset that calibrated stroke is expressed in, so leaving
        it set would silently shift every goal written afterwards.
        """
        # Nothing the driver knows about position survives this: the fingers
        # are about to leave the carriage. Nullified first, on disk, so the
        # next start is "not calibrated" whatever happens in between.
        self.nullify("finger service open drive")
        servo = self.servo
        servo.torque_limit = self.FINGER_SERVICE_TORQUE
        # Working-copy writes only (the write lock stays set), so they are
        # gone after a power cycle, which brings back the stored calibrated
        # limits and offset -- harmless, since the record is already nullified
        # and the next start locks "not calibrated" whatever the registers say.
        # Read first and written only on a change, because an open drive may
        # be stopped and started more than once in one service session.
        self._set_if_different(servo, "min_position_limit", 0)
        self._set_if_different(servo, "max_position_limit", self._POSITION_MAX)
        self._set_if_different(servo, "position_correction", 0)

    def _release_after_service(self, what):
        """Cut torque, and make a failure to do so impossible to miss.

        Called from the open drive's ``finally`` (so it runs on the failure
        path too -- exactly when the bus is most likely to be the thing that
        failed) and directly from the close release, which has no drive to
        guard and nothing else to do. A release that fails must not replace an
        original error in flight (that one says what actually went wrong) and
        must not pass silently either, because it can mean the motor is still
        driving against a person. So: logged at error, loudly, and swallowed.

        The exception's repr is in the MESSAGE as well, which ruff's TRY401
        calls redundant and which is not redundant here: the handler that
        forwards this module's logging to ROS
        (``helpers.ConnectPythonLoggingToROS``) passes on ``record.msg`` and
        reads nothing else, so ``exc_info`` never reaches the log the operator
        is actually looking at. Without the repr they get "could not cut
        torque" and no way to tell a serial timeout from a bad checksum. The
        same applies to the other two ``logger.exception`` calls below.
        """
        try:
            self.release()
        except Exception as exc:
            logger.exception(
                f"finger service: could not cut torque after the {what}: {exc!r} "
                "-- THE MOTOR MAY STILL BE DRIVING; power the servo down"
            )

    def _drive_finger_service_open(self):
        """The open drive's background loop (see :meth:`finger_service_open`)."""
        servo = self.servo
        deadline = Deadline(self.FINGER_SERVICE_MAX_S)
        armed = False
        try:
            while not self._finger_service_stop.is_set():
                reason = deadline.expired()
                if reason:
                    logger.warning(
                        f"finger service: open drive ended by itself ({reason})"
                    )
                    break
                if (
                    not armed
                    or servo.present_position <= self._FINGER_SERVICE_REARM_TICKS
                ):
                    # Re-checked here rather than only at the top of the loop.
                    # The read just above can block for as long as the bus's
                    # retries take, and a stop landing inside that window would
                    # otherwise be followed by one more reset + goal -- putting
                    # torque back on after finger_service_open_stop() had
                    # already cut it and returned. The window is not closed
                    # outright (nothing between a check and a write can be),
                    # but it shrinks from a retry timeout to a few
                    # instructions, and the release below is the backstop for
                    # what is left.
                    if self._finger_service_stop.is_set():
                        break
                    servo.reset_current_position()
                    servo.goal_position = self._FINGER_SERVICE_OPEN_GOAL
                    armed = True
                time.sleep(self._WAIT_CHECK_TIME_S)
        except Exception as exc:
            # A dying bus, most likely. Caught rather than left to threading's
            # excepthook: without this the thread disappears with torque
            # enabled and goal 0 still standing, the 60 s bound gone with it,
            # and nothing anywhere saying so.
            logger.exception(f"finger service: open drive failed: {exc!r}")
        finally:
            self._release_after_service("open drive")
        # Deliberately not reporting the servo position here. A drive that is
        # ending because the bus failed should not touch the bus again beyond
        # the one write that makes it safe -- and the position is already on
        # ~/gripper_state, and in what finger_service_open_stop() returns.
        logger.info("finger service: open drive stopped, torque off")

    def set_torque(self, torque):
        # Sets only the limit. Nothing in the driver writes torque_enable on:
        # the servo drives once a goal is written, and every path writes the
        # goal it wants. Keep it that way -- after a power-up the goal register
        # reads 0 (below the open limit), so enabling torque before writing a
        # goal would drive the fingers toward that stale 0.
        if torque > self.MAX_TORQUE:
            raise ValueError(f"torque {torque} exceeds max torque {self.MAX_TORQUE}")
        self.servo.torque_limit = torque

    def get_position(self):
        position = self.servo.present_position - self._POSITION_MIN
        return 100.0 - self._down_scale(position, self._TOTAL_STEPS)

    def get_servo_position(self):
        return self.servo.present_position

    def goto_position(self, position, closing_torque, holding_torque=None):
        """
        :param position: 0..100%, 0% - close, 100% - open
        :param closing_torque: 0..100%
        :param holding_torque: 0..100%. Defaults to Gripper.HOLDING_TORQUE
        """
        if holding_torque is None:
            holding_torque = self.HOLDING_TORQUE
        if holding_torque >= self.OVERLOAD_TORQUE:
            logger.error(
                "holding torque exceeds or equals overload torque, aborting move"
            )
            return False
        if closing_torque > self.MAX_TORQUE:
            logger.error("closing torque exceeds max torque, aborting move")
            return False
        lock = self._lock
        if lock is not None:
            logger.error(f"gripper {self.name} is locked, refusing the move: {lock}")
            return False
        if closing_torque <= 0.0:
            self.release()
            return True
        if not self._motion_lock.acquire(blocking=False):
            logger.error(
                f"gripper {self.name}: a calibration is running, refusing the move"
            )
            return False
        try:
            return self._goto_percent(position, closing_torque, holding_torque)
        finally:
            self._motion_lock.release()

    def _goto_percent(self, position, closing_torque, holding_torque):

        servo_position = (
            self._scale(100.0 - position, self._TOTAL_STEPS) + self._POSITION_MIN
        )
        logger.info(
            f"goto position {position} (servo: {servo_position}), closing torque: "
            f"{closing_torque}, holding torque: {holding_torque}"
        )

        if not self._goto_position(servo_position, closing_torque, holding_torque):
            if not self._is_aborted():
                logger.error("goto position failed")
            return False

        logger.info("goto position done")
        return True

    def release(self):
        logger.info("Releasing gripper")
        self.servo.torque_enable = False
        return True

    def open(self):
        return self.goto_position(100, 100)

    def halt(self):
        logger.info("Halting gripper")
        self.servo.goal_position = self.servo.present_position

    def get_temperature(self):
        return self.servo.present_temperature

    def get_effort(self):
        return self.servo.present_load

    def _configure_servo(self):
        """Write the configuration registers the driver relies on.

        Never at construction and never before the start checks: only once the
        gripper is found ready, and before a calibration or a maintenance move.
        The torque limit is NOT written here. Raising it at start, with the old
        goal still standing, squeezes whatever is in the jaws (measured: a
        full-torque squeeze of about 0.3 s on a held bottle); it is set per move
        instead.
        """
        servo = self.servo
        if self.OVERLOAD_TORQUE > self.MAX_TORQUE:
            raise Exception(
                f"Overload torque {self.OVERLOAD_TORQUE} exceeds max torque "
                f"{self.MAX_TORQUE}"
            )

        # EEPROM area: read first, written (and stored) only on a change, so a
        # configured servo gets no writes at all.
        self._persist_if_different(
            servo,
            (
                ("minimum_startup_force", 5),
                ("max_torque", self.MAX_TORQUE),
                ("overload_torque", self.OVERLOAD_TORQUE),
                ("protection_torque", 20),
                ("protection_time", 300),
                ("drive_mode", 0),
            ),
        )

        servo.drive_speed = 122500

    def _wait_for_stop(self, servo, timeout=20.0, stop_delay=3):
        with self._aborted_lock:
            self._aborted = False
        deadline = Deadline(timeout)
        last_position = 5000
        stop_count = 0
        while not self._is_aborted():
            current_position = servo.present_position
            if current_position == last_position and not servo.moving_sign:
                stop_count += 1
                if stop_count >= stop_delay:
                    return True
            else:
                stop_count = 0
            last_position = current_position
            time.sleep(self._WAIT_CHECK_TIME_S)
            reason = deadline.expired()
            if reason:
                logger.warning(f"wait for stop timed out ({reason})")
                return False
        # Stop movement if the move was aborted
        self.halt()
        return False

    def _wait_for_no_load(self, servo, timeout=5.0):
        with self._aborted_lock:
            self._aborted = False
        deadline = Deadline(timeout)
        last_load = 1000
        while not self._is_aborted():
            current_load = servo.present_load
            if current_load == last_load and current_load == 0:
                return True
            last_load = current_load
            time.sleep(self._WAIT_CHECK_TIME_S)
            reason = deadline.expired()
            if reason:
                logger.warning(f"wait for no load timed out ({reason})")
                return False
        return False

    def _goto_position(self, position, closing_torque, holding_torque):
        TIMEOUT = 20.0  # seconds
        INRUSH_TIME = 0.3  # seconds
        BASELINE_SAMPLES = 4
        CURRENT_THRESHOLD = 1.4  # multiplier
        STALL_SAMPLES = 2

        with self._aborted_lock:
            self._aborted = False
        # Closed is the HIGH-count side (_POSITION_MAX). Only a close watches the
        # current. The fingers are compliant: on contact they compress like
        # springs, and current climbs before they reach full stopping torque.
        # Dropping to holding torque on that first rise is what keeps a
        # full-torque close from jamming shut, so it has to stay early.
        #
        # An open has nothing to protect that way. What it did have was false
        # triggers: the baseline is sampled 0.3 s in, while a long stroke from
        # fully closed is still accelerating, so ordinary cruise current read as
        # a stall, and the open finished at holding torque in about 10 s
        # instead of about 2 s (a quarter of the opens from fully closed, in
        # three days of robot logs). An open now keeps the commanded torque
        # until the servo reports it has stopped, then holds, like any other
        # move. Hitting something while opening is the planner's problem. The
        # servo's own overload protection (_configure_servo) still caps a blocked
        # open after 300 ms.
        closing = position > self.servo.present_position
        # Turn off the torque momentarily to prevent jerking and not apply new torque to
        # previous position
        self.servo.torque_enable = False
        # essentially sets velocity of movement,
        # but also sets max_effort for initial moments of grasp (until stall is detected
        # and torque drops down to holding_torque)
        self.set_torque(closing_torque)

        holding_torque_applied = False
        num_samples = 0
        current_baseline = 0
        current_stall_count = 0
        # Start move
        self.servo.goal_position = position
        deadline = Deadline(TIMEOUT)
        while not self._is_aborted():
            # Check for timeout
            reason = deadline.expired()
            if reason:
                logger.error(f"goto position timed out ({reason})")
                break
            # Wait for initial current spike to subside
            if deadline.elapsed() < INRUSH_TIME:
                time.sleep(self._INRUSH_POLL_TIME_S)
                continue
            # The register is signed by direction; the detector compares sizes.
            # A reading with the direction bit clear is exactly what it was
            # before the driver decoded the sign.
            current = abs(self.servo.present_current)
            # Accumulate samples to average for baseline
            if num_samples <= BASELINE_SAMPLES:
                num_samples += 1
                current_baseline = (
                    current_baseline * (num_samples - 1) + current
                ) / num_samples
                continue
            # Once baseline is set, count consecutive samples above threshold
            if current > current_baseline * CURRENT_THRESHOLD:
                current_stall_count += 1
            else:
                current_stall_count = 0
            # Apply holding torque if a closing stall is detected or if motion has
            # stopped
            stopped = not self.servo.moving_sign
            stalled = closing and current_stall_count >= STALL_SAMPLES
            if not holding_torque_applied and (stalled or stopped):
                logger.info(
                    f"holding torque {holding_torque} applied while "
                    f"{'closing' if closing else 'opening'} "
                    f"({'current stall' if stalled else 'stopped'}) after "
                    f"{deadline.elapsed():.2f} s: current {current:.1f} mA, "
                    f"baseline {current_baseline:.1f} mA"
                )
                self.set_torque(holding_torque)
                holding_torque_applied = True

            if stopped:
                return True
        # Stop movement if the move failed or was aborted
        self.halt()
        return False

    @staticmethod
    def _scale(n, to_max):
        # Scale from 0..100 to 0..to_max
        result = int(n * to_max / 100)
        result = min(result, to_max)
        result = max(result, 0)
        return result

    @staticmethod
    def _down_scale(n, to_max):
        # Scale from 0..to_max to 0..100
        result = int(round(n * 100.0 / to_max))
        result = min(result, 100)
        result = max(result, 0)
        return result

    def _apply_calibrated_limits(self):
        """Verify the calibrated position limits, and store them if they differ.

        Run on the ready path (after every start check has passed) and at the
        end of a calibration. The open limit is what keeps the racks in mesh:
        the servo refuses a goal past it. It is stored, not just written,
        because a plain write to the EEPROM area is lost at the next power
        cycle (bench: 150 came back 0); and it is verified at every ready start
        anyway, so a servo that lost it for any other reason gets it back
        before the first command.

        Deliberately not ``_RETREAT_TICKS`` past 4095 at the closed end: the
        commit puts 4095 that far short of where the fingers meet, so the
        servo is never commanded into the closed stop. ``closed_stop_ticks``
        in the record is a position it can never be commanded to; it is a
        measurement, kept to check the next calibration against.
        """
        return self._persist_if_different(
            self.servo,
            (
                ("min_position_limit", self._POSITION_MIN),
                ("max_position_limit", self._POSITION_MAX),
            ),
        )

    @staticmethod
    def _persist_if_different(servo, settings):
        """Store each ``(attribute, value)`` that differs, under one unlock.

        For EEPROM-area registers: see ``FeetechSMSServo.persistent_writes``.
        Nothing is written -- not even the lock -- when everything matches.
        """
        pending = [
            (attribute, value)
            for attribute, value in settings
            if not isclose(getattr(servo, attribute), value)
        ]
        if pending:
            with servo.persistent_writes():
                for attribute, value in pending:
                    setattr(servo, attribute, value)
        return bool(pending)

    @staticmethod
    def _set_if_different(servo, attribute, value):
        if not isclose(getattr(servo, attribute), value):
            setattr(servo, attribute, value)
            return True
        return False
