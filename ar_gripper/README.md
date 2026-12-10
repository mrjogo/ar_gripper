# AR Gripper driver package

This is the ROS driver for the AR Gripper.

## Architecture

The gripper logic is split so it can be driven with or without ROS:

- `ar_gripper/feetech.py` — `pyserial` Feetech SMS/STS servo driver (no ROS).
- `ar_gripper/gripper.py` — `Gripper` grasp state machine (no ROS).
- `ar_gripper/calibration.py` — the calibration record, the read-only start
  checks and the lock reasons (no ROS).
- `ar_gripper/standalone.py` — `ARGripperStandalone`, a **ROS-free** class that
  owns the serial device, grasp state machine, start checks, and the
  position/effort unit maps.
- `ar_gripper/gripper_check.py` — command-line checks and maintenance without
  ROS (see below).
- `ar_gripper/scripts/ar_gripper.py` — the rclpy node, a thin shim over
  `ARGripperStandalone` that bridges it to the `GripperCommand` action, the
  maintenance services, `/joint_states`, `~/gripper_state`, and diagnostics.

### Published state

`/joint_states` carries the finger position (m) and effort (N) for every
gripper. Effort is signed by the direction the servo pushes: on hardware a
close reads negative and an open positive, matching the joint, whose positive
direction is open. The mock and Isaac backends report contact as positive
whichever way the fingers move, so compare its size rather than its sign. `~/gripper_state` (`ar_gripper_interfaces/GripperState`, 5 Hz, latched)
adds what the position alone cannot say: which way the fingers are being sent
and whether something stopped them on the way (`object_detection_status`), plus
`moving`, `calibrated`, and `locked` with `lock_reason` / `lock_detail`. It is a level, not an event — a gripper that stopped
on something keeps saying so until it is commanded otherwise.

Direction is reported whether or not anything is in the way, which is why there
are six values rather than Robotiq's four: `OPENING`/`CLOSING` for a move in
flight, `DETECTED_OPENING`/`DETECTED_CLOSING` once something stops it,
`NO_OBJECT` on arrival, and `UNKNOWN` only when the question has no answer —
nothing commanded yet, or an uncalibrated position that is not referenced to
anything. A consumer watching a held object needs the in-flight direction: the
fingers running inward because what they were pushing on has gone, and the
fingers travelling apart because they were told to let go, are otherwise the
same reading.

The same derivation backs the `GripperCommand` result's `reached_goal` /
`stalled` and the topic's `object_detection_status`
(`ARGripperStandalone.derive_grasp_state`), so they cannot disagree about the
same instant.

## Calibration, locks and maintenance

The gripper can never be used uncalibrated or miscalibrated, and the driver
never moves the fingers on its own to find out.

**Calibration is a stored record**, one file per gripper
(`~/.local/state/ar_gripper/<name>_calibration.json` by default; the
`calibration_path` parameter changes it). It is written only by a successful
calibrate or a nullify, at that moment. The servo's encoder is absolute over the
whole stroke, so the record stays valid across restarts and power cycles; it is
invalidated by a nullify, by any maintenance action, or by a failed start check
5 or 6. Moving the fingers by hand while the power is off does not invalidate
it.

**Start-up only reads.** Nothing is written and nothing moves until six checks
have run, in order; the first that trips locks the gripper with a reason:

| # | Check | If it trips | Calibration | Way out |
| --- | --- | --- | --- | --- |
| 1 | Servo answers | `servo not answering` | kept | acknowledge once it answers |
| 2 | No servo fault (overload, temperature, ...) | `servo fault` | kept | acknowledge once cleared |
| 3 | Not driving a hold (torque on and load nonzero) | `holding at start`, torque left as found | kept | acknowledge |
| 4 | A record exists and is not nullified | `not calibrated` | none | calibrate |
| 5 | Servo zero offset and model match the record | `servo changed` | nullified | calibrate |
| 6 | Position within the stroke plus 5 % | `position out of range` | nullified | calibrate |

A fault seen while running locks the same way as check 2. After an
acknowledge, the remaining checks run again.

**Two channels.** The regular channel (`gripper_cmd`, `set_holding_torque`)
rejects every goal while the gripper is locked; `~/gripper_state` says why. The
maintenance services are always there and always work, whatever the lock. Every
one that moves or frees the fingers nullifies the calibration.

| Service | Type | What it does |
| --- | --- | --- |
| `describe` | `std_srvs/Trigger` | Read-only: the lock, the record, every start check |
| `acknowledge` | `ar_gripper_interfaces/Acknowledge` | Clears the named lock if its cause allows; keeps calibration |
| `calibrate` | `ar_gripper_interfaces/Calibrate` | Homing run, measure first, commit last |
| `nullify_calibration` | `std_srvs/Trigger` | Marks the record invalid. Use it when maintenance STARTS |
| `maintenance_move` | `ar_gripper_interfaces/MaintenanceMove` | Raw goal at any torque, no limits |
| `maintenance_release` | `std_srvs/Trigger` | Torque off |
| `finger_service_open` | `std_srvs/SetBool` | `true` drives open past the stop until `false` (60 s max) |
| `finger_service_close` | `std_srvs/Trigger` | Torque off so the pinion turns freely |

**Calibrate** finds the closed stop at 10 % torque in the servo's existing
reference, checks it against the last record (a nullified record still counts),
and only then re-zeroes the servo and writes a new record. A stop more than
`CLOSED_STOP_TOLERANCE_TICKS` from the recorded one (something in the jaws, or
refitted fingers) is rejected, the servo's zero is put back exactly as it was,
and torque is released. With no comparable record (first calibration, after a
finger-service drive, a new servo) it needs the caller to say the jaws are
empty, and that statement also accepts a stop outside the tolerance.

### See what state the gripper is in

```bash
ros2 service call /ar_gripper/primary/describe std_srvs/srv/Trigger
```

### Upgrading from the saved-position driver

Earlier versions homed at every start and kept only a saved position
(`servo_position.json`). That file is ignored: there is no calibration record
yet, so every existing installation comes up locked "not calibrated" and
nothing moves. This is intended. With nothing between the fingers, calibrate
once, either through the running driver (next section) or, with the driver
stopped:

```bash
python3 -m ar_gripper.gripper_check calibrate --jaws-empty
```

### First calibration, or after the fingers were refitted

Make sure nothing is between the fingers, then:

```bash
ros2 service call /ar_gripper/primary/calibrate ar_gripper_interfaces/srv/Calibrate "{jaws_empty: true}"
```

### The stack restarted while holding something

The gripper comes up locked `holding at start`, still holding. Acknowledge it,
then put the item down with ordinary goals:

```bash
ros2 service call /ar_gripper/primary/acknowledge ar_gripper_interfaces/srv/Acknowledge "{reason: 'holding at start'}"
```

### Removing and inserting fingers

Drive the fingers open and pull them out. The push continues until you send
`false`, or for 60 s, whichever comes first; sending `false` cuts torque:

```bash
ros2 service call /ar_gripper/primary/finger_service_open std_srvs/srv/SetBool "{data: true}"
# ...pull the fingers out, then:
ros2 service call /ar_gripper/primary/finger_service_open std_srvs/srv/SetBool "{data: false}"
```

Push both new fingers in by hand with the pinion free. Torque is already off
once the open drive has stopped; call `finger_service_close` only if it is
somehow still on:

```bash
ros2 service call /ar_gripper/primary/finger_service_close std_srvs/srv/Trigger
```

Then calibrate with `jaws_empty: true` as above. (Substitute your gripper's
name for `primary` in every service name.)

### Without ROS

One step per command, each printing what it read or did. Stop the ROS driver
first: the serial bus has one owner.

```bash
python3 -m ar_gripper.gripper_check check                    # read-only
python3 -m ar_gripper.gripper_check nullify                  # nothing moves
python3 -m ar_gripper.gripper_check calibrate --jaws-empty   # MOVES the fingers
```

`--port`, `--id` (default 0), `--name` and `--record` select the gripper.

## Non-ROS usage

`ARGripperStandalone` needs only `pyserial`, so an external process (e.g. a
LeRobot imitation-learning pipeline) can drive the gripper with no
`rclpy`/`ament`/ROS. Install the ROS-free subset into a plain venv straight from
git (or a local checkout) — the rclpy-only modules are excluded from the wheel:

```bash
uv add "git+https://github.com/mrjogo/ar_gripper.git#subdirectory=ar_gripper"
uv add --editable /path/to/ar_gripper/ar_gripper   # local checkout for dev
```

Then:

```python
from ar_gripper.standalone import ARGripperStandalone

gripper = ARGripperStandalone(port="/dev/ttyUSB0", servo_id=0, name="primary")
gripper.lock  # None when ready; otherwise the reason and the way out

# Read state
gripper.get_position("m")  # meters (0.0 closed .. 0.05 open)
gripper.get_position("percent")  # 0 closed .. 100 open
gripper.get_position("ticks")  # raw servo encoder ticks
gripper.get_state()  # dict: position_m/pct/ticks, load, effort_N,
#       temperature, moving, calibrated, locked, lock_reason, lock_detail

# Discrete grasps (managed: waits for stall, applies holding torque)
gripper.set_goal(0.02, unit="m", effort=300.0)  # effort in Newtons
gripper.open()
gripper.close()
gripper.release()  # torque off

# Fast, non-blocking position control for a policy loop (raw ticks)
gripper.write_goal_ticks(2048)
```

Unit conventions (all preserved across the three scales): percent — `100` open /
`0` closed; ticks — `150` open / `4095` closed; meters — `0.05` open / `0.0`
closed.

Construction runs the read-only start checks and never moves anything. While
the gripper is locked, the commands above raise `GripperLocked` naming the
reason; `acknowledge(reason)`, `calibrate(jaws_empty=...)`,
`nullify_calibration()`, `maintenance_move(...)` and `maintenance_release()`
are the maintenance channel. The configuration registers are written only once
the start checks find the gripper ready, and the torque limit is never raised
at start.

### Single-owner serial

The RS-485 bus has exactly one owner at a time. The ROS node and an external
(e.g. LeRobot) process **cannot both hold `/dev/ttyUSB0`** — stop the ROS
`ar_gripper` node before driving the gripper from another process, and vice
versa. To share one bus across multiple grippers within a single process, build
one `USB2FeetechDevice` and inject it via the `device=` argument.

### Loopback testing (no hardware)

`ar_gripper.mock` ships an in-memory Feetech bus, so a consumer can integration-
test its gripper code against a fake servo — same API, no hardware, no ROS:

```python
from ar_gripper.mock import mock_gripper

with mock_gripper() as (gripper, bus):
    gripper.close()
    assert gripper.get_position("ticks") > 4000  # closed
    gripper.open()
    assert gripper.get_position("ticks") < 200  # open
    # bus.trace holds every servo packet that was written
```

The default starts calibrated (a valid record for the fake servo is seeded).
Pass `calibrated=False, load_sequence=[5, 15, 15, 0]` to start locked "not
calibrated" and exercise a real `calibrate(jaws_empty=True)`. Lower-level
building blocks (`FakeServo`, `FakeSerial`, `loopback_bus`, `install_fake_serial`,
`valid_record_for`, `make_ready`) are exposed for finer control.

## Tests

Hardware-free by default (an in-memory Feetech bus stand-in):

```bash
cd ar_gripper && pytest            # ROS-node parity tests skip without rclpy
```

A guarded live smoke test talks to a real servo only when enabled:

```bash
AR_GRIPPER_LIVE=1 AR_GRIPPER_PORT=/dev/ttyUSB0 pytest test/test_live_smoke.py
```
