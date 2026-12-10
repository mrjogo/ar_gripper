"""Calibration record, start checks and lock reasons for the AR gripper.

What this module guarantees: the gripper can never be used uncalibrated or
miscalibrated, and the driver never moves the fingers on its own to find out.

The calibration is the link between the servo's encoder count and where the
fingers are. The servo's magnetic encoder is absolute over the whole finger
stroke (3945 ticks of a 4096-tick turn), so that link survives power cycles and
restarts; it only breaks when the rack-to-pinion mesh changes (fingers refitted)
or the servo's zero offset is rewritten. So it is kept as a stored RECORD that
stays valid until one of a short list of events invalidates it -- never
re-derived at start by moving, and never inferred from "the position matches
last time".

At start, :func:`run_start_checks` reads (never writes) the servo and the
record, in a fixed order, and the first check that trips decides the outcome.
Anything doubtful LOCKS the regular command channel with a :class:`Lock` that
names the reason and the way out. A separate maintenance channel keeps full
control at all times; see ``Gripper``.

This module is ROS-free and touches the servo only through ``FeetechSMSServo``
reads.
"""

import datetime
import enum
import json
import logging
import os
import tempfile
from collections import namedtuple
from dataclasses import asdict, dataclass, field

import serial

from ar_gripper.feetech import CommunicationError, ResponseError

logger = logging.getLogger(__name__)

#: Errors that mean the servo did not answer at all, as opposed to answering
#: with a fault.
NO_ANSWER_ERRORS = (CommunicationError, serial.SerialException, OSError)


class LockReason(enum.Enum):
    """Why the regular channel is locked. The value is what the reason is called
    on the wire: in ``~/gripper_state``, in refusals, and in an acknowledge."""

    SERVO_NOT_ANSWERING = "servo not answering"
    SERVO_FAULT = "servo fault"
    HOLDING_AT_START = "holding at start"
    NOT_CALIBRATED = "not calibrated"
    SERVO_CHANGED = "servo changed"
    POSITION_OUT_OF_RANGE = "position out of range"

    @property
    def way_out(self):
        """``"acknowledge"`` or ``"calibrate"``: the one thing that clears it."""
        if self in (
            LockReason.SERVO_NOT_ANSWERING,
            LockReason.SERVO_FAULT,
            LockReason.HOLDING_AT_START,
        ):
            return "acknowledge"
        return "calibrate"

    @classmethod
    def parse(cls, text):
        """Look a reason up by its wire name; ``None`` if there is no such reason."""
        text = (text or "").strip().lower().replace("_", " ")
        for reason in cls:
            if reason.value == text:
                return reason
        return None


@dataclass(frozen=True)
class Lock:
    reason: LockReason
    detail: str = ""

    def __str__(self):
        text = self.reason.value
        if self.detail:
            text += f": {self.detail}"
        return f"{text} (way out: {self.reason.way_out})"


@dataclass
class CalibrationRecord:
    """One gripper's calibration, as stored.

    Written only at the moment of a successful calibrate or a nullify (never at
    shutdown). A nullified record keeps its last values, so the next
    calibration can still be checked against them.

    :ivar valid: ``False`` once nullified.
    :ivar closed_stop_ticks: where the closed hard stop reads, in the
        reference this record describes.
    :ivar zero_offset: the servo's zero-offset register (0x1F, decoded) when
        the record was made. A different value at start means the servo was
        re-zeroed elsewhere or replaced.
    :ivar model: the servo's firmware/model bytes (0x00-0x04).
    :ivar time: when it was written, ISO 8601 UTC.
    :ivar note: what wrote it (``"calibrate"``, or what nullified it).
    """

    valid: bool
    closed_stop_ticks: int
    zero_offset: int
    model: list = field(default_factory=list)
    time: str = ""
    note: str = ""

    def to_json(self):
        return json.dumps(asdict(self), indent=2, sort_keys=True)

    @classmethod
    def from_dict(cls, data):
        return cls(
            valid=bool(data["valid"]),
            closed_stop_ticks=int(data["closed_stop_ticks"]),
            zero_offset=int(data["zero_offset"]),
            model=[int(b) for b in data.get("model", [])],
            time=str(data.get("time", "")),
            note=str(data.get("note", "")),
        )

    def nullified(self, by):
        """This record, marked invalid by ``by``, with every value kept."""
        return CalibrationRecord(
            valid=False,
            closed_stop_ticks=self.closed_stop_ticks,
            zero_offset=self.zero_offset,
            model=list(self.model),
            time=now_iso(),
            note=f"nullified by {by}",
        )


def now_iso():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds")


class CalibrationStore:
    """Where one gripper's record lives: a JSON file, or memory when ``path`` is None.

    Memory is for the hardware-free backends, whose positions describe a model
    rather than a gripper and must never be mistaken for a real record.
    """

    def __init__(self, path=None):
        self.path = os.path.expanduser(path) if path else None
        self._memory = None

    def load(self):
        """The stored record, or ``None`` if there is none or it cannot be read.

        An unreadable file is treated as no record ("not calibrated"), and said
        so in the log: a record that cannot be read cannot vouch for anything.
        """
        if self.path is None:
            return self._memory
        try:
            with open(self.path, "r") as f:
                return CalibrationRecord.from_dict(json.load(f))
        except FileNotFoundError:
            return None
        except (ValueError, KeyError, TypeError, OSError) as exc:
            logger.error(
                f"calibration record {self.path} is unreadable ({exc!r}); "
                "treating the gripper as not calibrated"
            )
            return None

    def save(self, record):
        """Write ``record`` atomically (temp file + rename), so a crash mid-write
        leaves the previous record rather than half of a new one."""
        if self.path is None:
            self._memory = record
            return
        directory = os.path.dirname(self.path) or "."
        os.makedirs(directory, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=".calibration_", dir=directory)
        try:
            with os.fdopen(fd, "w") as f:
                f.write(record.to_json())
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self.path)
        except BaseException:
            if os.path.exists(tmp):
                os.remove(tmp)
            raise


@dataclass
class CheckResult:
    """One start check, as run: printed one per line so a person or an agent
    can see exactly which read decided the outcome."""

    number: int
    name: str
    passed: bool
    detail: str

    def __str__(self):
        mark = "ok  " if self.passed else "TRIP"
        return f"[{mark}] {self.number}. {self.name}: {self.detail}"


@dataclass
class StartCheckReport:
    checks: list
    #: ``None`` when every check passed (ready), else the first lock hit.
    lock: Lock = None
    #: Whether the record must be nullified (checks 5 and 6).
    nullify: bool = False

    @property
    def ready(self):
        return self.lock is None

    def lines(self):
        out = [str(c) for c in self.checks]
        out.append(f"=> {'READY' if self.ready else 'LOCKED: ' + str(self.lock)}")
        return out

    def __str__(self):
        return "\n".join(self.lines())


# What a driven hold looks like (bench): the load reads the torque limit, with
# the same sign, on every read (100 of 100 over 60 s), and the goal is far from
# where the fingers stopped (goal 4095, present 1500 on a bottle). Closed and
# empty with torque on looks different: the fingers reach the goal, and the
# load jitters around zero in both directions (-6.2, 0, 0, +5.4, +5.4 % at
# 4094 against a goal of 4095). A hold must show all three of: every read past
# the threshold, every read the same sign, and the goal out of reach.

#: Number of load reads the hold check takes.
HOLD_CHECK_READS = 3

#: Smallest |load| (percent) a read must show to count as "driving".
HOLD_LOAD_THRESHOLD_PERCENT = 1.0

#: How far (ticks) the goal must sit from the present position for the servo to
#: be pushing toward something rather than resting at its goal. About 0.4 mm of
#: finger travel: nothing graspable is that thin.
HOLD_GOAL_GAP_TICKS = 20


class HoldReading(namedtuple("HoldReading", "torque_on loads goal present")):
    """One read-only look at whether the servo is driving a hold."""

    @property
    def holding(self):
        if not self.torque_on:
            return False
        signs = {load > 0 for load in self.loads}
        return (
            all(abs(load) >= HOLD_LOAD_THRESHOLD_PERCENT for load in self.loads)
            and len(signs) == 1
            and abs(self.goal - self.present) > HOLD_GOAL_GAP_TICKS
        )

    def __str__(self):
        if not self.torque_on:
            return "torque off"
        loads = ", ".join(f"{load:+.1f}" for load in self.loads)
        return f"torque on, load {loads} %, goal {self.goal}, present {self.present}"


def read_hold(servo):
    """Read (never write) torque, load, goal and position.

    Load, goal and position are read only with torque on: with torque off
    nothing is being driven, whatever the registers say.
    """
    if not servo.torque_enable:
        return HoldReading(False, (), None, None)
    loads = tuple(servo.present_load for _ in range(HOLD_CHECK_READS))
    return HoldReading(True, loads, servo.goal_position, servo.present_position)


def run_start_checks(
    servo, record, open_ticks, stroke_ticks, margin_ticks, skip_holding=False
):
    """The six read-only start checks, in order; the first trip wins.

    Nothing is written to the servo here. That includes the configuration
    registers, which are written only once the gripper is ready, and the torque
    limit, which is never raised at start.

    :param servo: a ``FeetechSMSServo``.
    :param record: the stored :class:`CalibrationRecord`, or ``None``.
    :param open_ticks: the open end of the commanded stroke (encoder ticks).
    :param stroke_ticks: the stroke length, for reporting.
    :param margin_ticks: how far outside [open end, closed stop] the position
        may read before it "cannot be good" (5 % of the stroke).
    :param skip_holding: skip check 3 -- set after a "holding at start" has been
        acknowledged, and for a driver re-checking after a runtime fault, which
        knows what it commanded.
    :returns: a :class:`StartCheckReport`.
    """
    checks = []

    def trip(number, name, detail, reason, nullify=False):
        checks.append(CheckResult(number, name, False, detail))
        return StartCheckReport(checks, Lock(reason, detail), nullify)

    # 1. Servo answers. The status read is chosen because it is the one read
    # that does not raise on a fault, so it also feeds check 2.
    try:
        status, reply_err = servo.read_status()
    except NO_ANSWER_ERRORS as exc:
        return trip(
            1, "servo answers", f"no reply ({exc})", LockReason.SERVO_NOT_ANSWERING
        )
    checks.append(CheckResult(1, "servo answers", True, f"servo id {servo.servo_id}"))

    # 2. No fault, from the status register and the reply's error byte.
    bits = status | reply_err
    if bits:
        return trip(
            2,
            "no servo fault",
            f"{servo.describe_status(bits)} (status 0x{status:02x}, "
            f"reply error 0x{reply_err:02x})",
            LockReason.SERVO_FAULT,
        )
    checks.append(CheckResult(2, "no servo fault", True, "status 0"))

    try:
        return _checks_after_status(
            servo,
            record,
            open_ticks,
            stroke_ticks,
            margin_ticks,
            skip_holding,
            checks,
            trip,
        )
    except ResponseError as exc:
        # A fault that appeared between the status read and a later one.
        bits = exc.value
        return trip(
            2,
            "no servo fault",
            f"{servo.describe_status(bits)} "
            f"(reported mid-checks, reply error 0x{bits:02x})",
            LockReason.SERVO_FAULT,
        )
    except NO_ANSWER_ERRORS as exc:
        return trip(
            1,
            "servo answers",
            f"stopped answering mid-checks ({exc})",
            LockReason.SERVO_NOT_ANSWERING,
        )


def _checks_after_status(
    servo, record, open_ticks, stroke_ticks, margin_ticks, skip_holding, checks, trip
):
    # 3. Not driving a hold (see HoldReading for the signature). Torque on
    # alone is not enough -- an idle servo at its goal reads torque on too.
    if skip_holding:
        checks.append(CheckResult(3, "not holding", True, "skipped (acknowledged)"))
    else:
        hold = read_hold(servo)
        if hold.holding:
            return trip(
                3,
                "not holding",
                f"{hold}; torque left exactly as found",
                LockReason.HOLDING_AT_START,
            )
        checks.append(CheckResult(3, "not holding", True, str(hold)))

    # 4. A record exists and is not nullified.
    if record is None:
        return trip(4, "calibration record", "no record", LockReason.NOT_CALIBRATED)
    if not record.valid:
        return trip(
            4,
            "calibration record",
            f"record {record.note or 'nullified'} at {record.time}",
            LockReason.NOT_CALIBRATED,
        )
    checks.append(
        CheckResult(4, "calibration record", True, f"valid, written {record.time}")
    )

    # 5. Same servo, same zero: offset and model bytes match the record.
    offset = servo.position_correction
    model = servo.model_bytes
    if offset != record.zero_offset or (record.model and model != record.model):
        detail = (
            f"zero offset {offset} (record {record.zero_offset}), "
            f"model {_hex(model)} (record {_hex(record.model)})"
        )
        return trip(
            5, "same servo and zero", detail, LockReason.SERVO_CHANGED, nullify=True
        )
    checks.append(
        CheckResult(
            5, "same servo and zero", True, f"zero offset {offset}, model {_hex(model)}"
        )
    )

    # 6. Position within the stroke, plus a margin either side.
    #
    # What this can catch: a reading off the end of the stroke while the
    # servo's position count is continuous with the one calibration measured
    # (no power loss since), e.g. a finger pushed past its stop or a slipped
    # rack in the powered servo.
    #
    # What it cannot: the accepted range, [open - margin, closed_stop +
    # margin], is wider than one encoder turn (4096 ticks), and the committed
    # closed stop reads just above 4096. If the servo reports a single-turn
    # position after power-up, every reading passes, and fingers fully closed
    # would read near 0 -- inside the range, at the OPEN end. So after a power
    # cycle this check proves nothing about which end the fingers are at.
    #
    # NOT verified: whether the position reads past 4095 after a power-up near
    # the closed stop. The one bench power cycle so far was at 4094 (it read
    # 4091 after), which cannot tell.
    present = servo.present_position
    low = open_ticks - margin_ticks
    high = record.closed_stop_ticks + margin_ticks
    if not low <= present <= high:
        return trip(
            6,
            "position in range",
            f"{present} outside [{low}, {high}] "
            f"(stroke {stroke_ticks}, margin {margin_ticks})",
            LockReason.POSITION_OUT_OF_RANGE,
            nullify=True,
        )
    checks.append(
        CheckResult(6, "position in range", True, f"{present} in [{low}, {high}]")
    )
    return StartCheckReport(checks)


def _hex(values):
    return " ".join(f"{b:02x}" for b in values) if values else "-"
