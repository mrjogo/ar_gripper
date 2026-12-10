"""In-memory Feetech bus for hardware-free testing (loopback mock).

Nothing here talks to real hardware. ``FakeServo`` models one Feetech SMS/STS
servo's register file and the half-duplex packet protocol exactly as
``ar_gripper.feetech`` speaks it, so the *real* ``feetech`` / ``gripper`` /
``standalone`` code runs unmodified against an in-memory stand-in. ``FakeSerial``
is the drop-in for the object ``serial.serial_for_url`` returns; it records every
instruction packet the driver writes (``trace``) for byte-level assertions.

This module is ROS-free (only ``pyserial`` + the standard library) and ships in
the installed package, so an external process — e.g. a LeRobot pipeline that
consumes ``ARGripperStandalone`` — can loopback-test its gripper integration with
no hardware and no ROS:

    from ar_gripper.mock import mock_gripper

    with mock_gripper() as (gripper, bus):
        gripper.close()
        assert gripper.get_position("ticks") > 4000     # closed
        gripper.open()
        assert gripper.get_position("ticks") < 200       # open
        # bus[-1].trace holds every servo packet that was written

The default comes up calibrated (a valid record matching the fake servo is
seeded). For an uncalibrated start, pass ``calibrated=False``; to then run a
real calibration, give a ``load_sequence`` that lets the homing loop find
contact, e.g. ``mock_gripper(calibrated=False, load_sequence=[5, 15, 15, 0])``
and ``gripper.calibrate(jaws_empty=True)``.

Lower-level building blocks (``FakeServo``, ``FakeSerial``, ``FakeTime``,
``FrozenTime``, ``install_fake_serial``, ``loopback_bus``) are exposed for finer
control.
"""

import time as _real_time
from contextlib import contextmanager

__all__ = [
    "FakeServo",
    "FakeSerial",
    "FakeTime",
    "FrozenTime",
    "HOMING_LOAD_SEQUENCE",
    "checksum",
    "install_fake_serial",
    "install_ros_node_loopback",
    "loopback_bus",
    "make_ready",
    "mock_gripper",
    "valid_record_for",
]

# present_load reads that let Gripper.calibrate()'s homing loop find contact
# (>= 10) and then retreat until there is no load (0), so a mock calibration
# runs deterministically through the *real* calibration routine (mirrors the
# mock_gripper(calibrated=False, load_sequence=...) example above).
HOMING_LOAD_SEQUENCE = (5, 15, 15, 0)


def _encode_sign_magnitude(value, sign_bit):
    """The servo's encoding for signed registers: size, plus a direction bit."""
    return ((1 << sign_bit) | -value) if value < 0 else value


def checksum(values):
    """Feetech checksum: bitwise-NOT of the byte sum, mod 256 (mirrors feetech.py)."""
    return (~sum(values)) % 256


class FakeServo:
    """In-memory register file for one Feetech servo.

    Register bytes are stored little-endian to match the driver's getters
    (``data[0] | data[1] << 8``). A handful of "live" registers are computed so
    the state machines in ``gripper.py`` (calibrate / goto) actually converge:

    * ``present_position`` (0x38) tracks the last commanded ``goal_position``
      (0x2A); a ``reset_current_position`` write (0x28 == 128) snaps it to 2048.
      By default (``travel_ticks_per_read=0``) it reaches the goal instantly on
      write, matching today's behaviour; with ``travel_ticks_per_read`` set, it
      instead steps toward the goal by that many ticks per live-register read,
      and can be clamped short of the goal by ``obstruction_ticks``.
    * ``present_load`` (0x3C) yields ``load_sequence`` values in order (repeating
      the last once exhausted) by default. When ``obstruction_ticks`` is set,
      load instead comes from contact: ``stall_load`` while the finger is against
      the obstruction, exactly ``0.0`` otherwise, and ``load_sequence`` is not
      consumed.
    * ``present_current`` (0x45) yields ``current_value`` if it has been set to an
      explicit override, otherwise ``no_load_current_ma + current_per_load_ma *
      load`` (load from the obstruction model, never from ``load_sequence``),
      quantised to the register's 6.5 mA/LSB resolution. ``current_value`` is
      ``None`` by default.
    * Load and current are encoded the servo's way, size plus a direction bit
      (bit 10 for load, bit 15 for current), so a negative value in
      ``load_sequence`` or ``current_value`` reads back negative.
    * ``moving_sign`` (0x42) yields ``moving`` (0 == stopped by default) unless
      travelling: then it reports 1 while short of the target, and continues to
      report 1 for ``stall_moving_reads`` further reads after contact -- modeling
      a servo that keeps reporting movement while it drives into a stop it cannot
      pass -- before falling back to ``moving``.

    ``FakeServo()`` with no arguments is unchanged from before this model
    existed: it reaches its goal instantly, reports no load, and reports a
    constant no-load current.
    """

    GOAL_POSITION = 0x2A
    TORQUE_SWITCH = 0x28
    POSITION_CORRECTION = 0x1F
    STATUS = 0x41
    #: Model/firmware bytes 0x00-0x04, as read off the real servo.
    MODEL_BYTES = (0x02, 0x36, 0x00, 0x06, 0x18)
    PRESENT_POSITION = 0x38
    PRESENT_LOAD = 0x3C
    PRESENT_CURRENT = 0x45
    MOVING_SIGN = 0x42
    RESET_MIDPOINT = 128
    WRITE_LOCK = 0x37
    EEPROM_END = 0x28  # 0x00..0x27 is the EEPROM area
    TORQUE_LIMIT = 0x30

    CURRENT_LSB_MA = 6.5
    NO_LOAD_CURRENT_MA = 65.0
    CURRENT_PER_LOAD_MA = 13.0
    STALL_LOAD = 30.0

    def __init__(
        self,
        travel_ticks_per_read=0,
        obstruction_ticks=None,
        stall_load=STALL_LOAD,
        stall_moving_reads=6,
    ):
        self.reg = bytearray(0x60)  # addresses 0x00..0x5F
        self.present_position_value = 150  # decoded ticks
        self.load_sequence = [0.0]
        self._load_idx = 0
        self.current_value = None
        self.no_load_current_ma = self.NO_LOAD_CURRENT_MA
        self.current_per_load_ma = self.CURRENT_PER_LOAD_MA
        self.travel_ticks_per_read = travel_ticks_per_read
        self.obstruction_ticks = obstruction_ticks
        self.stall_load = stall_load
        self.stall_moving_reads = stall_moving_reads
        self._goal_value = self.present_position_value
        self._stall_moving_left = stall_moving_reads
        self.moving = 0
        self.temperature = 25
        self.voltage_raw = 120  # -> present_voltage 12.0V (read off 0x3E)
        # The error byte every reply carries (the servo's fault bits), and
        # whether the servo answers at all.
        self.error_byte = 0
        self.answering = True
        # What a power cycle brings back for the EEPROM area (0x00-0x27).
        # None means "the working copy": taken lazily, at the first write to
        # that area, so a test that pokes ``reg`` directly sets both.
        self._stored = None
        self._apply_init_defaults()

    @property
    def travelling(self):
        return self.travel_ticks_per_read > 0

    def _target(self):
        if self.obstruction_ticks is None:
            return self._goal_value
        return min(self._goal_value, self.obstruction_ticks)

    def _blocked(self):
        return (
            self.obstruction_ticks is not None
            and self._goal_value > self.obstruction_ticks
            and self.present_position_value == self.obstruction_ticks
        )

    def _advance(self):
        if not self.travelling:
            return
        target = self._target()
        delta = target - self.present_position_value
        if delta == 0:
            return
        step = min(abs(delta), self.travel_ticks_per_read)
        self.present_position_value += step if delta > 0 else -step

    def _contact_load(self):
        """Load from the obstruction model; never consumes ``load_sequence``."""
        if self.obstruction_ticks is None:
            return 0.0
        return self.stall_load if self._blocked() else 0.0

    def _load_now(self):
        if self.obstruction_ticks is None:
            return self._next_load()
        return self._contact_load()

    def _current_ma(self):
        if self.current_value is not None:
            return self.current_value
        return self.no_load_current_ma + self.current_per_load_ma * self._contact_load()

    def _moving_now(self):
        if not self.travelling:
            return self.moving
        if self.present_position_value != self._target():
            return 1
        if self._blocked() and self._stall_moving_left > 0:
            self._stall_moving_left -= 1
            return 1
        return self.moving

    def _apply_init_defaults(self):
        # Values chosen so Gripper._configure_servo's _set_if_different comparisons all
        # match (servo already configured) -> no EEPROM writes, deterministic trace.
        self._set_word(0x18, 50)  # minimum_startup_force raw*0.1 == 5.0
        self._set_word(0x10, 1000)  # max_torque raw*0.1 == 100.0
        self.reg[0x24] = 30  # overload_torque == 30
        self.reg[0x22] = 20  # protection_torque == 20
        self.reg[0x23] = 30  # protection_time raw*10 == 300
        self.reg[0x21] = 0  # drive_mode == 0
        self.reg[self.WRITE_LOCK] = 1  # the servo powers up locked
        self._set_word(0x09, 150)  # min_position_limit: a calibrated stroke
        self._set_word(0x0B, 4095)  # max_position_limit
        self.reg[0x00 : 0x00 + len(self.MODEL_BYTES)] = bytes(self.MODEL_BYTES)
        self.reg[0x3E] = self.voltage_raw  # present_voltage
        self.reg[0x3F] = self.temperature & 0xFF  # present_temperature

    def _set_word(self, addr, value):
        self.reg[addr] = value & 0xFF
        self.reg[addr + 1] = (value >> 8) & 0xFF

    def _encode_position(self, value):
        # Sign-magnitude, sign in bit 15, the way feetech.py decodes it.
        magnitude = abs(value)
        sign = 1 if value < 0 else 0
        return bytes([magnitude & 0xFF, (magnitude >> 8) & 0x7F | sign << 7])

    def read(self, addr, n):
        if addr == self.PRESENT_POSITION:
            self._advance()
            return self._encode_position(self.present_position_value)[:n]
        if addr == self.PRESENT_LOAD:
            self._advance()
            raw = _encode_sign_magnitude(int(round(self._load_now() * 10)), 10)
            return bytes([raw & 0xFF, (raw >> 8) & 0xFF])[:n]
        if addr == self.PRESENT_CURRENT:
            self._advance()
            raw = _encode_sign_magnitude(
                int(round(self._current_ma() / self.CURRENT_LSB_MA)), 15
            )
            return bytes([raw & 0xFF, (raw >> 8) & 0xFF])[:n]
        if addr == self.MOVING_SIGN:
            self._advance()
            return bytes([self._moving_now() & 0xFF])[:n]
        return bytes(self.reg[addr : addr + n])

    # -- zero offset ------------------------------------------------------------------
    # Modelled as: present = encoder - offset. A re-zero (128 to the torque
    # switch) rewrites the offset so the present position reads 2048, and a
    # direct write to 0x1F moves the present position by the change. The real
    # servo's sign convention is not known; nothing in the driver depends on it
    # (a calibration that has to undo itself writes the old bytes back).
    @property
    def zero_offset(self):
        lo, hi = self.reg[0x1F], self.reg[0x20]
        magnitude = lo | (hi & 0x7) << 8
        return -magnitude if hi & 0x8 else magnitude

    def _store_offset(self, value):
        value = ((value + 2048) % 4096) - 2048
        magnitude = min(abs(value), 2047)
        self.reg[0x1F] = magnitude & 0xFF
        self.reg[0x20] = (magnitude >> 8) & 0x7 | (0x8 if value < 0 else 0)

    def _shift_reference(self, shift):
        """Every reading moves by ``shift``: the position, the goal, and the
        obstruction -- which is a physical place, so it reads differently in
        the new reference just as the fingers do."""
        self.present_position_value += shift
        self._goal_value = self.present_position_value
        if self.obstruction_ticks is not None:
            self.obstruction_ticks += shift

    # -- EEPROM area and power cycles ---------------------------------------------------
    # As measured: with the write lock (0x37) set, a write to 0x00-0x27 changes
    # only the working copy and is gone after a power cycle; with it clear, the
    # write is stored. The re-zero command stores its offset either way.
    def _stored_copy(self):
        if self._stored is None:
            self._stored = bytearray(self.reg[: self.EEPROM_END])
        return self._stored

    def _store(self, addr, n):
        end = min(addr + n, self.EEPROM_END)
        if addr < end:
            self._stored_copy()[addr:end] = self.reg[addr:end]

    def power_cycle(self):
        """What the servo comes back as: stored EEPROM area, torque off, the
        torque limit back at max_torque, the write lock set. The position is
        NOT modelled wrapping; whether it does is an open bench question."""
        old_offset = self.zero_offset
        self.reg[: self.EEPROM_END] = self._stored_copy()
        self._shift_reference(old_offset - self.zero_offset)
        self.reg[self.TORQUE_SWITCH] = 0
        self.reg[self.TORQUE_LIMIT : self.TORQUE_LIMIT + 2] = self.reg[0x10:0x12]
        self.reg[self.WRITE_LOCK] = 1

    def write(self, addr, data):
        if addr < self.EEPROM_END:
            self._stored_copy()  # snapshot before the first change
        if (
            addr == self.TORQUE_SWITCH
            and len(data) == 1
            and data[0] == self.RESET_MIDPOINT
        ):
            # Overloaded: writing 128 resets the current position to 2048,
            # by rewriting the zero offset -- and stores it.
            self._stored_copy()
            self._store_offset(self.zero_offset + self.present_position_value - 2048)
            self._store(self.POSITION_CORRECTION, 2)
            self._shift_reference(2048 - self.present_position_value)
            return
        unlocked = self.reg[self.WRITE_LOCK] == 0
        if addr == self.POSITION_CORRECTION and len(data) >= 2:
            old = self.zero_offset
            self.reg[addr : addr + 2] = bytes(data[:2])
            if unlocked:
                self._store(addr, 2)
            self._shift_reference(old - self.zero_offset)
            return
        self.reg[addr : addr + len(data)] = bytes(data)
        if unlocked:
            self._store(addr, len(data))
        if addr == self.GOAL_POSITION and len(data) >= 2:
            value = data[0] | (data[1] & 0x7F) << 8
            if data[1] & 0x80:
                value *= -1
            self._goal_value = value
            self._stall_moving_left = self.stall_moving_reads
            if not self.travelling:
                self.present_position_value = value

    def _next_load(self):
        value = self.load_sequence[min(self._load_idx, len(self.load_sequence) - 1)]
        self._load_idx += 1
        return value


class FakeSerial:
    """Drop-in for the object ``serial.serial_for_url`` returns.

    Half-duplex: each ``write`` of a full instruction packet immediately buffers
    the servo's reply for the following ``read`` calls, exactly as the real bus
    round-trips. Every written packet is appended to ``trace`` for byte-level
    assertions.
    """

    def __init__(self):
        self.servos = {}
        self._out = bytearray()
        self.trace = []
        self.timeout = 0.2
        self.url = None

    def servo(self, servo_id):
        return self.servos.setdefault(servo_id, FakeServo())

    # -- pyserial-compatible surface -------------------------------------------------
    def write(self, data):
        data = bytes(data)
        self.trace.append(data)
        self._out += self._reply_for(data)
        return len(data)

    def read(self, n=1):
        chunk = bytes(self._out[:n])
        del self._out[:n]
        return chunk

    def flushInput(self):
        self._out.clear()

    def flushOutput(self):
        pass

    def reset_input_buffer(self):
        self._out.clear()

    def close(self):
        pass

    # -- protocol ---------------------------------------------------------------------
    def _reply_for(self, packet):
        # FF FF <id> <len> <instruction...> <checksum>; instruction is (len-1) bytes.
        if len(packet) < 6 or packet[0] != 0xFF or packet[1] != 0xFF:
            return b""
        servo_id = packet[2]
        length = packet[3]
        instruction = packet[4 : 4 + (length - 1)]
        instr = instruction[0]
        servo = self.servo(servo_id)
        if not servo.answering:
            return b""
        if instr == 0x02:  # read
            addr, n = instruction[1], instruction[2]
            payload = servo.read(addr, n)
        elif instr == 0x03:  # write
            addr, wdata = instruction[1], instruction[2:]
            servo.write(addr, wdata)
            payload = b""
        else:
            return b""
        body = [servo_id, len(payload) + 2, servo.error_byte] + list(payload)
        return bytes([0xFF, 0xFF] + body + [checksum(body)])


class FakeTime:
    """Monotonic fake clock: each ``time()`` advances by ``step``; ``sleep`` no-ops.

    Guarantees the wait/servo loops in gripper.py make progress and terminate
    without real wall-clock delay, keeping traces deterministic.
    """

    def __init__(self, step=0.05):
        self._t = 0.0
        self.step = step

    def time(self):
        value = self._t
        self._t += self.step
        return value

    def sleep(self, _seconds):
        self._t += self.step


class FrozenTime:
    """Driver clock that never advances; ``sleep`` yields in real time.

    The opposite tool to ``FakeTime``. Every wait in ``gripper.py`` is a
    deadline on the module-level ``time`` (see ``gripper.Deadline``), so a clock
    that advances a step per call makes those deadlines arrive at once, and a
    clock that never advances means none of them can arrive at all. The second
    is what makes "this stops when it is told to" testable: with the bound out
    of reach, the only thing that can end a bounded loop is the explicit stop,
    so a test that ends it has proved the stop works rather than having raced
    the timeout to the same observable state.

    ``sleep`` yields for ``yield_s`` of REAL time rather than returning
    immediately, so a driver thread polling on this clock does not spin a core
    while the test decides what to do next.
    """

    def __init__(self, yield_s=0.001):
        self.yield_s = yield_s
        self.sleeps = 0

    def time(self):
        return 0.0

    def sleep(self, _seconds):
        self.sleeps += 1
        _real_time.sleep(self.yield_s)


def install_fake_serial(monkeypatch_or_none=None):
    """Patch ``serial.serial_for_url`` to hand out FakeSerials.

    Returns ``(created, restore)`` where ``created`` is the growing list of
    FakeSerials (construction order) and ``restore`` puts the real function back.
    Usable both from pytest (pass a monkeypatch) and offline (pass None).
    """
    from ar_gripper import feetech

    created = []
    original = feetech.serial.serial_for_url

    def factory(url=None, **_kwargs):
        fake = FakeSerial()
        fake.url = url
        created.append(fake)
        return fake

    if monkeypatch_or_none is not None:
        monkeypatch_or_none.setattr(feetech.serial, "serial_for_url", factory)
        return created, lambda: None

    feetech.serial.serial_for_url = factory
    return created, lambda: setattr(feetech.serial, "serial_for_url", original)


def install_ros_node_loopback(fast_clock=True):
    """Route a long-running ARGripper ROS node onto an in-memory FakeServo bus.

    Like ``loopback_bus`` but for a *persistent* process (the ROS node stays
    mocked for its whole lifetime rather than for a ``with`` block): patches
    ``serial.serial_for_url`` so every ``USB2FeetechDevice`` opens a
    ``FakeSerial``, and -- with ``fast_clock`` -- swaps ``gripper.py``'s wait-loop
    clock for ``FakeTime`` so grasp/homing loops make progress without real delay
    (and without busy-spinning the node's executor through the inrush wait). This
    is what lets ``ros2 launch ar_gripper ar_gripper_control.launch.py mock:=true``
    run the *real* driver / action / calibration / diagnostics code with no
    hardware. ROS-free (does not import rclpy).

    Returns ``(created, restore)``: ``created`` is the growing list of FakeSerials
    (one per device opened; ``created[-1]`` is the newest, whose ``servo(id)`` the
    caller seeds -- e.g. with ``HOMING_LOAD_SEQUENCE`` -- before the gripper
    calibrates). ``restore`` undoes both patches; the node discards it (staying
    mocked), tests keep it for teardown.
    """
    created, restore_serial = install_fake_serial(None)
    if not fast_clock:
        return created, restore_serial

    from ar_gripper import gripper as _gripper

    original_time = _gripper.time
    _gripper.time = FakeTime()

    def restore():
        restore_serial()
        _gripper.time = original_time

    return created, restore


@contextmanager
def loopback_bus(fast_clock=True):
    """Context manager: route ``USB2FeetechDevice`` onto an in-memory FakeServo bus.

    Yields the growing list of ``FakeSerial`` objects (one per device opened while
    active); ``bus[-1]`` is the most recently opened. With ``fast_clock`` (default)
    the gripper's wait/servo loops run instantly and deterministically. Restores
    the real serial factory (and clock) on exit.
    """
    created, restore = install_fake_serial(None)
    original_time = None
    if fast_clock:
        from ar_gripper import gripper as _gripper

        original_time = _gripper.time
        _gripper.time = FakeTime()
    try:
        yield created
    finally:
        restore()
        if fast_clock:
            from ar_gripper import gripper as _gripper

            _gripper.time = original_time


def valid_record_for(servo, closed_stop_ticks=4146):
    """A valid calibration record matching ``servo`` (a ``FakeServo``) as it is now.

    4146 is where a mock calibration with the default 50-tick retreat puts the
    closed stop.
    """
    from ar_gripper.calibration import CalibrationRecord, now_iso

    return CalibrationRecord(
        valid=True,
        closed_stop_ticks=closed_stop_ticks,
        zero_offset=servo.zero_offset,
        model=list(servo.reg[0x00:0x05]),
        time=now_iso(),
        note="seeded (mock)",
    )


def make_ready(gripper, servo):
    """Seed ``gripper`` (a ``Gripper``) with a record matching ``servo`` (its
    ``FakeServo``) and run its start checks, which must then pass.

    The way a test gets a READY gripper: through the same start checks a real
    one passes, not by setting a flag.
    """
    gripper.store.save(valid_record_for(servo))
    report = gripper.start_checks()
    if not report.ready:
        raise AssertionError(f"mock gripper not ready:\n{report}")
    return report


@contextmanager
def mock_gripper(
    servo_id=0,
    name="primary",
    present_position=150,
    calibrated=True,
    load_sequence=None,
    calibration_path=None,
    fast_clock=True,
):
    """Context manager yielding ``(ARGripperStandalone, FakeSerial)`` on a mock bus.

    The default seeds a valid calibration record matching the fake servo, so the
    gripper passes its start checks and is ready for ``open()`` / ``close()`` /
    ``set_goal()``. ``calibrated=False`` starts with no record (locked "not
    calibrated"); pass a ``load_sequence`` the homing loop can find contact in
    (e.g. ``[5, 15, 15, 0]``) and call ``calibrate(jaws_empty=True)``.
    ``calibration_path`` None keeps the record in memory.
    """
    from ar_gripper.feetech import USB2FeetechDevice
    from ar_gripper.standalone import ARGripperStandalone

    with loopback_bus(fast_clock=fast_clock) as bus:
        device = USB2FeetechDevice("loopback://")
        servo = bus[-1].servo(servo_id)
        servo.present_position_value = present_position
        if load_sequence is not None:
            servo.load_sequence = list(load_sequence)
        gripper = ARGripperStandalone(
            servo_id=servo_id,
            name=name,
            device=device,
            calibration_path=calibration_path,
            start_checks=False,
        )
        if calibrated:
            gripper.gripper.store.save(valid_record_for(servo))
        gripper.run_start_checks()
        yield gripper, bus[-1]
