# robot/

Robot subsystems. Each subsystem class is a **singleton**: there is only ever
one copy, which you get through a static field or method instead of `new`.

| Class | Get it with | Status |
|---|---|---|
| `Drivetrain` | `Drivetrain.getInstance()` | From the old robot. Motor directions unverified on V2. |
| `Pinpoint` | `Pinpoint.INSTANCE` | From the old robot. Pod offsets and directions unverified on V2. |
| `Turret` | `Turret.INSTANCE` | **Old-robot scaffolding.** Will be rewritten for V2. |
| `TurretServos` | `TurretServos.INSTANCE` | **V2 turret hardware.** Compiles; logic unit-tested; **NOT verified on hardware**. Used by `teleop/V2TeleOp`. |
| `AnalogTurretEncoder` | `new AnalogTurretEncoder(analogInput)` (made by `TurretServos`) | Helper, not a singleton. **ASSUMES ANALOG, UNVERIFIED.** |

Singletons keep their state between OpModes for as long as the app is running,
so always call the class's init method at the start of every OpMode.

---

## Drivetrain

Robot-centric mecanum drive with four motors.

**Hardware-map names:** `fl` (front left), `bl` (back left), `fr` (front right),
`br` (back right). All four are `DcMotorEx`.

**Key methods**
- `init(HardwareMap)`: call once in your OpMode's init. Gets the four motors,
  sets them to BRAKE, and sets their directions. It does not move anything.
- `drive(double y, double x, double rx)`: call every loop. `y` = forward,
  `x` = strafe, `rx` = turn, each from -1 to 1. Powers are scaled down so no
  motor goes above 1.
- `setTurnSpeed(double)` / `getTurnSpeed()`: store a turn-speed value (default 1).

**Gotchas**
- Motor directions are fl FORWARD, bl REVERSE, fr FORWARD, br FORWARD, from the
  old robot. **Unverified on V2.** If the robot drives the wrong way, these
  (and the mixing formula below) are the first thing to check.
- The mixing formula is not the textbook one. For example, `fl = x + y + rx` and
  `bl = x - y - rx`, with comments saying "rx negated". It was tuned to the old
  robot's wiring, so don't assume it matches V2.
- `turnSpeed` is stored but `drive()` never uses it. Setting it has no effect.
- The class has `@Config` (FTC Dashboard) but no public static fields, so
  nothing from it appears on Dashboard.

---

## Pinpoint

Robot position tracking (odometry) using the goBILDA Pinpoint odometry computer
with two dead-wheel pods and its built-in IMU.

**Hardware-map name:** `pinpoint` (`GoBildaPinpointDriver`).

**Key methods**
- `init(HardwareMap)`: call once in init. Sets pod offsets, pod type, and
  encoder directions, then calls `resetPosAndIMU()`, which sets the position to
  0, 0, 0 and recalibrates the IMU. **The robot must be still** for about 0.25 s.
  This does not move any motor or servo.
- `periodic()`: **call every loop.** Reads the sensor. If you skip this, the
  position never changes.
- `getPosX()` / `getPosY()`: position in **inches**.
- `getHeading()`: heading in **degrees**.
- `updatePosition(Pose2D)`: set the robot's position, e.g. a known start pose.
- `relocalizePositionFromTag(x, y)`: correct X/Y only (inches), keeping heading.
- `relocalizeFull(x, y, headingDeg)`: correct X, Y, and heading.

**Gotchas**
- Pod offsets are `4.5, -7.125` inches, the pods are set to
  `goBILDA_4_BAR_POD`, and the encoder directions are FORWARD (X) / REVERSED (Y).
  All of these come from the old robot. **Unverified on V2.**
- The code comment says heading is `[0, 360)`, but the SDK 12 driver actually
  returns **-180° to 180°**. Code that needs 0–360 must convert it.
- Before `init()` runs, the getters return 0 instead of crashing, which can
  hide a missing `init()` call.
- `Turret` and `Limelight` both read from `Pinpoint.INSTANCE`.
- Ask before editing `Pinpoint.java` (see `CLAUDE.md`).

---

## Turret

> **Status: old-robot scaffolding.** This is the previous robot's shooter and
> turret code. It is kept so `Vision/Limelight` compiles and will be rewritten
> for V2. The V2 robot's hardware does not match it. Do not initialize it on V2.

What it did on the old robot: a two-motor flywheel shooter (bang-bang speed
control), a rotating turret (PD control on an analog absolute encoder) aimed
at the alliance goal using Pinpoint, and a hood servo.

**Hardware-map names:** `shoot1`, `shoot2` (flywheel, `DcMotorEx`), `turret`
(`DcMotor`), `hood` (`Servo`), `turretEncoder` (`AnalogInput`).

**Key methods**
- `initialize(HardwareMap)`: gets hardware, sets flywheel power to 0, and loads
  the lookup tables from `Utils/ShooterTables`.
- `periodic()`: runs the flywheel, turret, and hood control every loop.
  **This moves hardware**: it sets the hood servo (default target 1.0) and
  powers the turret motor.
- `aimAtGoal(Aliance, int)`: sets the turret target angle toward the goal.
- `setVelocity()`, `isSettled()`, `setHoodPosition()`, `getTurretAngle()`,
  and the calibration helpers.
- `distanceToVelocity(x, y, Aliance)` / `distanceToPosition(x, y, Aliance)`:
  look up shooter speed and hood position for a field position.

**Gotchas**
- **`distanceToVelocity()` and `distanceToPosition()` throw an exception**
  (`Interpolator has no data points`) because `ShooterTables` is currently
  empty.
- Goal coordinates (`BLUE_GOAL_X/Y`, `RED_GOAL_X/Y`), turret limits (80°–350°),
  `turretOffSet`, and PD gains are all old-robot and old-game values.
- `Vision/Limelight.getPositionFromTargetTranslation()` uses this class's goal
  coordinates and `getTurretAngle()`.

---

## TurretServos (V2 turret, Stage C Part 2)

> **Status: compiles; the logic behind it is unit-tested; NOT verified on
> hardware.** Used by `teleop/V2TeleOp` (Stage D), which homes it, feeds it
> targets from `Utils/TurretTargetSelector`, and keeps driving if its hardware
> is missing. Nothing here has run on the robot.

The V2 turret: **3 continuous-rotation servos (CRServos) that all get the same
power**, and an absolute encoder on a 100T : 16T pulley (6.25 encoder turns per
turret turn). The math lives in `Utils/` (`TurretLoop`,
`TurretEncoderTracker`, `TurretController`). This class only connects it to
the hardware. See the "V2 turret" sections in
[`Utils/README.md`](../Utils/README.md) for how the angle, homing, limits and
the AUTO → TeleOp handoff work.

Angles: degrees, counter-clockwise positive, 0 = robot forward.

**Hardware-map names: ALL UNVERIFIED placeholders.** They must match the V2
robot configuration, or be changed here.

| Constant | Placeholder value |
|---|---|
| `SERVO_NAMES` | `turretServoA`, `turretServoB`, `turretServoC` (CRServo) |
| `ENCODER_NAME` | `turretAbsEncoder` (AnalogInput) |

(The old robot used a DC motor named `turret` and an analog encoder named
`turretEncoder`. Those names aren't used here.)

**Other constants (all UNVERIFIED / UNTUNED)**

| Constant | Value | Meaning |
|---|---|---|
| `SERVO_DIRECTIONS` | FORWARD, FORWARD, FORWARD | One per servo, so **+ power turns the turret counter-clockwise** (angle increasing). |
| `RATIO` | 6.25 | Encoder turns per turret turn (100T / 16T). |
| `ENCODER_SIGN` | +1 | Flip to −1 if the angle goes the wrong way. |
| `MIN_DEG`, `MAX_DEG` | NaN | Software limits. **NaN = unset = the turret will not move.** |
| `KP`, `KD`, `MAX_POWER` | 0.0 | **Placeholders, not tuned values.** 0 means no output even when homed. |

**Key methods**
- `init(HardwareMap)`: gets the 3 servos (and sets their directions) and the
  encoder, and builds a **fresh, unhomed** turret. **Sets no power** (match rule
  G403). Because it rebuilds everything, the singleton never carries a homed
  state from one OpMode to the next by accident.
- `periodic()`: call every loop. It reads the encoder, updates the angle,
  computes power, and sends it to all 3 servos. It measures the loop time
  itself.
- `home(knownDeg)`: the turret is physically at `knownDeg` right now, e.g.
  `TurretEncoderTracker.HOME_ANGLE_DEG` (0 = facing robot-forward, UNVERIFIED).
  Called by the OpMode on INIT or a button, never automatically. Returns
  `false` if the encoder reading is invalid.
- `setTargetDeg(deg)`: where the turret should point. NaN = no target.
- `stop()`: 0 power to all servos.
- `snapshot()` / `restore(snapshot, toleranceDeg)`: AUTO → TeleOp handoff
  (tolerance in encoder degrees, UNVERIFIED).
- `isHomed()`, `getAngleDeg()` (NaN until homed), `getLastPower()`.
- Before `init()`, every method is safe: it does nothing, or returns
  NaN / false / `Snapshot.NONE`.

**Why it can't move yet:** it needs **all** of these: homed, limits set (not
NaN), a target set, and nonzero gains. Today the limits are NaN and the gains
are 0.

**Gotchas**
- CRServos at power 0 don't hold position; the turret can be pushed.
- The servo directions must make positive power increase the angle. If they
  don't, the limit protection guards the wrong side. Check this first, with
  low power and a hand ready on the disable button.

## AnalogTurretEncoder

> **ASSUMES ANALOG, UNVERIFIED.** The V2 encoder's sensor type isn't confirmed.

Implements `Utils/RawAngleSource`. It reads `voltage / getMaxVoltage() × 360`
as the raw encoder angle (0–360). It returns NaN if the max voltage is 0 or
invalid. The conversion is the static `voltsToDegrees(volts, maxVolts)`, which
is unit-tested.

**To swap sensors:** write another class that implements `RawAngleSource`, then
change the one line in `TurretServos.init()` that creates
`AnalogTurretEncoder`.

## Open assumptions for the V2 turret (all UNVERIFIED)
- The 3 servo names and the encoder name.
- Servo directions (must make + power = angle increasing).
- Encoder type (assumed analog) and `ENCODER_SIGN`.
- Software limits `MIN_DEG` / `MAX_DEG`.
- Home angle and position (`HOME_ANGLE_DEG = 0.0`, facing robot-forward).
- Gains `KP`, `KD`, `MAX_POWER`.
- Handoff tolerance (encoder degrees).
