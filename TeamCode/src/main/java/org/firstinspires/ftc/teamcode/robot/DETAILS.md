> **OLD REFERENCE, written before the 12/2026 cleanup. Where it disagrees with [README.md](README.md) or the code, they win.**
> Moved: `IntakeLogic` -> `Utils/Automation`; `TransferMotor` -> `robot/Transfer`; `Gate` -> `robot/Gate`; `Wedge` -> `robot/FlowerWedge`;
> `BallSensors` -> `Utils/DistanceSensor` + `Utils/BrushlandColorSensor`; `TurretSystem` -> `robot/V2Turret` (`TurretTuning` -> `tuning/TurretTools`); `robot/Leds` -> `Utils/Leds`;
> `Interpolator` -> `Utils/ShooterTables`. Deleted: `MovingShot`, the drift filter, `ThresholdCapture`, Full Robot Test, Mechanism Test,
> Lower Mechanisms, Wedge tuning. Deleted code is in git history (commit 849095c).

# robot/ — technical details

> **New here? Read [README.md](README.md) first.** It explains this folder in plain English.
> This file is the full engineering reference: every constant, status, rule and open assumption.

Robot subsystems. Each subsystem class is a **singleton**: there is only ever
one copy, which you get through a static field or method instead of `new`.

| Class | Get it with | Status |
|---|---|---|
| `Drivetrain` | `Drivetrain.getInstance()` | From the old robot. Motor directions unverified on V2. |
| `Pinpoint` | `Pinpoint.INSTANCE` | From the old robot. Pod offsets and directions unverified on V2. |
| `Turret` | `Turret.INSTANCE` | **Old-robot scaffolding.** Will be rewritten for V2. |
| `TurretSystem.TurretHardware.TurretServos` | `TurretServos.INSTANCE` (import `robot.TurretSystem.TurretHardware.TurretServos`) | **V2 turret hardware: 2 Axon servos in continuous-rotation mode** (was 3; 12/2026). Compiles; logic unit-tested; **NOT verified on hardware**. Used by `teleop/V2TeleOp`. |
| `TurretSystem.TurretHardware.AnalogTurretEncoder` | `new AnalogTurretEncoder(analogInput)` (made by `TurretServos`) | Helper, not a singleton. **ASSUMES ANALOG, UNVERIFIED.** |
| `Intake` | `Intake.INSTANCE` | Old robot's single-motor intake: the top-level body of `robot/Intake.java`, **unchanged** from the old robot (Stage E Part 2). Name `intake` UNVERIFIED on V2. Used by `teleop/V2TeleOp`. |
| `Intake.IntakeHardware.TransferMotor` | `TransferMotor.INSTANCE` | **V2 transfer motor.** Compiles; **NOT verified on hardware.** Can't run yet (`POWER` and `INTAKE_TRANSFER_POWER` are NaN). Commanded only through `apply(controller output)` (gate interlock, 12/2026). Used by `teleop/V2TeleOp`, `tuning/V2ShooterDataCollection`. |
| `Intake.IntakeHardware.BallSensors` | `BallSensors.INSTANCE` | **V2 digital ball sensors** (ball-count rework): entry beam `entryBeam` + 1 to 4 exit sensors `exitSensor1..4`, read as digital channels (no I2C). The four REV Color Sensor V3 are removed. Compiles; pure parts unit-tested (`BallSensorsTest`); **NOT verified on hardware.** Used by `teleop/V2TeleOp`, `tuning/V2BallSensorTuning`, `tuning/V2ConfigCheck`. |
| `Shooter.ShooterHardware.Flywheel` | `Flywheel.INSTANCE` | **V2 flywheel (2 motors).** Compiles; **NOT verified on hardware.** Used by `teleop/V2TeleOp` and `tuning/V2ShooterDataCollection`. |
| `Shooter.ShooterHardware.Hood` | `Hood.INSTANCE` | **V2 hood servo.** Compiles; **NOT verified on hardware.** Sends nothing yet (limits are NaN). Used by `teleop/V2TeleOp` and `tuning/V2ShooterDataCollection`. |
| `Intake.IntakeHardware.Gate` | `Gate.INSTANCE` | **V2 ball gate servo.** Compiles; **NOT verified on hardware.** Sends nothing yet (positions are NaN). Used by `teleop/V2TeleOp`. |
| `Intake.Wedge` | `Wedge.INSTANCE` | **V2 flower wedge (2 servos, mirrored).** Compiles; **NOT verified on hardware.** UP / DOWN measured on the robot 12/20; nothing sent before the first command after Start. Used by `teleop/V2TeleOp` and `tuning/V2WedgeTuning`. |
| `Leds.PrismLeds` | `new PrismLeds()` (**not** a singleton) | **Status LEDs (goBILDA Prism, I2C).** Compiles; tested with the real vendor driver on a fake I2C client; **NOT verified on hardware.** Used by `teleop/V2TeleOp` (optional) and `tuning/V2LedTuning`. |

## File layout (Run 2: one file per mechanism)

Each mechanism is **one file** holding its hardware wrappers and its pure logic as `public static`
nested classes with their old names (Run 2 consolidation, 12/2026: pure refactor, no behavior change).
Every mechanism file has a `SECTION: PURE LOGIC, NO HARDWARE` part first, then a `SECTION: HARDWARE`
part; `MatchRuleSourceTest.pureLogicSectionsHaveNoHardwareTypes` checks that the pure part uses no SDK
hardware type. Each file starts with a banner listing the old files it replaces.

| File | Pure logic (no hardware) | Hardware | Was |
|---|---|---|---|
| `Intake.java` | `Intake.IntakeLogic` (`BallPassCounter`, `BallCounter`, `GateLogic`, `IntakeTransferController`, `SensorPairCombiner`, `WedgeLogic`) | `Intake.IntakeHardware` (`TransferMotor`, `Gate`, `BallSensors`), `Intake.Wedge`, and the old robot's intake motor (`Intake.INSTANCE`, the top-level body, unchanged) | `robot/Intake.java`, `Utils/IntakeLogic.java`, `robot/IntakeHardware.java`, `robot/Wedge.java` |
| `TurretSystem.java` | `TurretSystem.TurretLogic` (`TurretAiming`, `TurretControl`, `TurretTuning`) | `TurretSystem.TurretHardware` (`TurretServos`, `AnalogTurretEncoder`) | `Utils/TurretLogic.java`, `robot/TurretHardware.java`. Named `TurretSystem` because the legacy `Turret.java` keeps its name (`Vision/Limelight.java` imports it). |
| `Shooter.java` | `Shooter.ShooterLogicV2` (`DistanceTable`, `ShotTables`, `FlywheelController`, `HoodSelector`, `CycleResult` / `cycleStep`, `ShotLog`, `ThresholdCapture`) | `Shooter.ShooterHardware` (`Flywheel`, `Hood`) | `Utils/ShooterLogic.java` (V2 part; the holder is renamed `ShooterLogicV2` because `Utils/ShooterLogic.java` keeps the legacy `Interpolator` under its old name), `robot/ShooterHardware.java` |
| `Leds.java` | `Leds.LedStatus` | `Leds.PrismLeds` | `Utils/RobotLogic.java` (`LedStatus`), `robot/PrismLeds.java` |
| `Drivetrain.java`, `Pinpoint.java` | | unchanged (protected) | |
| `Turret.java` | | legacy DECODE turret, unchanged | |

Import a nested class and use its short name as before, e.g.
`import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.TransferMotor;`.

### Pure-logic classes in the mechanism files

| Class | What it is | Status |
|---|---|---|
| `TurretSystem.TurretLogic.TurretAiming.TurretAim` | V2 turret aiming math (angle, distance, reachable angle). | Math only, unit-tested. **NOT verified on the robot.** |
| `TurretSystem.TurretLogic.TurretAiming.HiveTargets` | V2 target selector: which HIVE CELL is up, and its target point. | Logic only, unit-tested. **NOT verified on the robot.** |
| `TurretSystem.TurretLogic.TurretControl.RawAngleSource` | Interface: "give me the raw encoder angle (0–360)", any sensor. | Interface only. Implemented by `TurretSystem.TurretHardware.AnalogTurretEncoder`. |
| `TurretSystem.TurretLogic.TurretControl.TurretEncoderTracker` | V2 turret angle from a geared absolute encoder (turn counting + homing). | Logic only, unit-tested. **NOT verified on the robot.** |
| `TurretSystem.TurretLogic.TurretControl.TurretController` | V2 turret PD controller with software limits. | Logic only, unit-tested. Gains **UNTUNED**. **NOT verified on the robot.** |
| `TurretSystem.TurretLogic.TurretControl.PowerOutput` | Interface: "send this power" (implemented by hardware). | Interface only. |
| `TurretSystem.TurretLogic.TurretControl.TurretLoop` | One V2 turret control loop: read → track → guard → control → output. Review Fix 3 added the runaway / stale guard (`GuardConfig`, `GuardStatus`). | Logic only, unit-tested. **NOT verified on the robot.** Used by `TurretSystem.TurretHardware.TurretServos`. |
| `TurretSystem.TurretLogic.TurretAiming.TurretTargetSelector` | V2: decides the turret target this loop and a status saying why (or why not). | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp`. |
| `Intake.IntakeLogic.BallCounter` | V2 (ball-count rework): ball count from the digital entry beam (+1, reverse −1, stuck fault) and 1–4 exit sensors (−1 only with the gate open / SHOOT, double-sensor merge, drift fix), clamped 0..4 (G407). | Logic only, unit-tested (`BallCounterTest`). **NOT verified on the robot.** Used by `teleop/V2TeleOp` (through `IntakeTransferController`) and `tuning/V2BallSensorTuning`. |
| `Intake.IntakeLogic.BallPassCounter` | V2: debounced ball counter for the old distance entry sensor (max 4). | Logic only, unit-tested. **No longer used by the robot** (REV sensors removed); kept for the controller's distance path, which the gate / transfer / shooter tests still use. |
| `Intake.IntakeLogic.GateLogic` | V2: ball gate OPEN/CLOSED from mode, time and shooterReady. | Logic only, unit-tested. **NOT verified on the robot.** Since 12/2026 `IntakeTransferController` uses it **only to time the SHOOT-entry delay**; the gate follows the fire condition. |
| `Intake.IntakeLogic.IntakeTransferController` | V2: one loop of intake / transfer / gate decisions with a status, and **the one gate / transfer interlock** (12/2026). | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp`, `tuning/V2ShooterDataCollection`, `tuning/V2MechanismTest` (SEQUENCE). |
| `Intake.IntakeLogic.SensorPairCombiner` | V2: combines two distance readings at one position into one distance (ANY / ALL). | Logic only, unit-tested. **No longer used by any OpMode** (the four REV Color Sensor V3 were removed in the ball-count rework). Kept with its tests. |
| `Shooter.ShooterLogicV2.DistanceTable` | V2: 1D distance → value table (linear, clamped). Lookups never throw. | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp` and the tuning OpMode. |
| `Shooter.ShooterLogicV2.ShotTables` | V2: flywheel speed and hood tables by distance. | **Empty until collected on V2.** |
| `Shooter.ShooterLogicV2.FlywheelController` | V2: bang-bang flywheel control + ready detector with status. | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp` and `tuning/V2ShooterDataCollection`. |
| `Shooter.ShooterLogicV2.HoodSelector` | V2: hood position from the table, clamped; NaN = send nothing. | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp`. |
| `Shooter.ShooterLogicV2.ShotLog` | V2: logged shot points, printed as lines to paste into `ShotTables`. Own file from Stage F5 until the Utils merge, which nested it back in `ShooterLogic` (no behavior change). | Logic only, unit-tested. Used by `tuning/V2ShooterDataCollection`. |
| `Shooter.ShooterLogicV2.ThresholdCapture` | V2: collects empty/ball distance samples and suggests a "ball present" threshold. | Logic only, unit-tested. **No longer used by any OpMode** (it served the REV color sensors, removed in the ball-count rework). Kept with its tests. |
| `Intake.IntakeLogic.WedgeLogic` | V2 flower wedge (Stage H): `WedgeToggle` (edge-detected toggle, UNKNOWN until the first press after Start), `WedgeState`, `outputFor` (a position per servo or nothing), tuning helpers. | Logic only, unit-tested. **NOT verified on the robot.** Used by `Intake.Wedge`, `teleop/V2TeleOp`, `tuning/V2WedgeTuning`. |
| `TurretSystem.TurretLogic.TurretTuning` | V2 turret tuning logic (Stage G): `LimitGuard`, `JogRamp`, `RunawayDetector`, `StallDetector` (review Fix 3), `DirectionTest`, `DirectionStatus`, `StepResponse`, `HoldButton`, `measuredRatio`, `adjust`, `pasteLines`. | Logic only, unit-tested. **NOT verified on the robot.** Used by `tuning/V2TurretTuning`; `RunawayDetector` and `StallDetector` also by `TurretLoop` (review Fix 3). |
| `Leds.LedStatus` | Status-LED logic: `desired(Inputs)` by priority (fault > override > ready > SHOOT > FULL > INTAKE fill count/4 > not-configured > idle in alliance colour), `isFault`, `Selector` (anti-flicker + rate limit, same object when unchanged), `State` / `Look` / `Pattern`, `examples()`. | Logic only, unit-tested (`LedStatusTest`). **NOT verified on the robot.** Used by `Leds.PrismLeds`, `teleop/V2TeleOp`, `tuning/V2LedTuning`. |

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
- **No velocity getters.** The SDK driver has `getVelX`, `getVelY` and
  `getHeadingVelocity`, but this wrapper does not expose them (and keeps the
  driver private). See "V2 shoot on the move" in `Utils/DETAILS.md` for the options.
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
  the lookup tables from `Utils/ShooterTables` (own file `Utils/ShooterTables.java`).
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

## TurretServos (V2 turret, Stage C Part 2; in `TurretSystem.java`)

`TurretServos` and `AnalogTurretEncoder` live in `TurretSystem.java` as static
nested classes (merged with no behavior change). Import them as
`org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.TurretServos`.

> **Status: compiles; the logic behind it is unit-tested; NOT verified on
> hardware.** Used by `teleop/V2TeleOp` (Stage D), which homes it, feeds it
> targets from `TurretSystem.TurretLogic.TurretAiming.TurretTargetSelector`, and keeps driving if its hardware
> is missing. Nothing here has run on the robot.

The V2 turret: **2 Axon servos in continuous-rotation mode (CRServos) that both get the
same power** (was 3 super servos, which did not arrive; 12/2026), and an absolute encoder on a 100T : 16T pulley (6.25 encoder turns per
turret turn). The math lives in `robot/TurretSystem.java` (`TurretControl`) (`TurretLoop`,
`TurretEncoderTracker`, `TurretController`). This class only connects it to
the hardware. See "Turret logic" below (moved here from `Utils/DETAILS.md`) for how the angle, homing, limits and
the AUTO → TeleOp handoff work.

Angles: degrees, counter-clockwise positive, **270 = turret facing forward, toward the intake** (the same frame
as `Turret.java`; 0/360 = robot left, 90 = back, 180 = right).

**Hardware-map names: ALL UNVERIFIED placeholders.** They must match the V2
robot configuration, or be changed here.

| Constant | Placeholder value |
|---|---|
| `SERVO_NAMES` | `turretServoA`, `turretServoB` (CRServo; `turretServoC` removed 12/2026) |
| `ENCODER_NAME` | `turretAbsEncoder` (AnalogInput) |

(The old robot used a DC motor named `turret` and an analog encoder named
`turretEncoder`. Those names aren't used here.)

**Other constants (all UNVERIFIED / UNTUNED)**

| Constant | Value | Meaning |
|---|---|---|
| `SERVO_DIRECTIONS` | FORWARD, FORWARD | One per servo (same order as `SERVO_NAMES`; `init()` throws if the counts differ), so **+ power turns the turret counter-clockwise** (angle increasing). Two servos on one gear may need **opposite** directions (mirror-mounted); find each with **Tune: V2 Turret** DIR TEST. |
| `RATIO` | 6.25 | Encoder turns per turret turn (100T / 16T). |
| `ENCODER_SIGN` | +1 | Flip to −1 if the angle goes the wrong way. |
| `MIN_DEG`, `MAX_DEG` | NaN | Software limits. **NaN = unset = the turret will not move.** |
| `PIVOT_FORWARD_IN`, `PIVOT_LEFT_IN` | NaN | Turret pivot offset from the Pinpoint point, inches (forward +, left +). Moved here from V2TeleOp in Stage F5 so V2TeleOp (aim + shot distance) and the shooter tuning OpMode use the same value. UNVERIFIED |
| `KP`, `KD`, `MAX_POWER` | 0.0 | **Placeholders, not tuned values.** 0 means no output even when homed. |
| `RUNAWAY_OPPOSITE_DEG`, `RUNAWAY_ERROR_GROWTH_DEG` | NaN | Runaway guard (review Fix 3), same meaning as in **Tune: V2 Turret**: motion against the power / error growth that trips. Must exceed normal overshoot. **Any NaN = the turret never moves.** UNVERIFIED |
| `STALL_SEC`, `STALL_MIN_MOVE_DEG`, `STALL_MIN_POWER` | NaN | Stale guard (review Fix 3): pushing at ≥ `STALL_MIN_POWER` for `STALL_SEC` without moving `STALL_MIN_MOVE_DEG` trips `STALE_NO_MOTION`. **Any NaN = the turret never moves.** UNVERIFIED |
| `SETTLED_DEADBAND_DEG` | NaN | Review Run 4, **optional**: within this many degrees of the target the stall check is suspended (a turret parked just short of the target, still pushed by the P term, doesn't trip `STALE_NO_MOTION`). NaN = no exemption, the stall check applies everywhere; the turret still moves. A set value must be finite > 0 (else the turret never moves, `TURRET GUARD UNSET`). Keep it small: an encoder that freezes inside it isn't caught by the stall check. UNVERIFIED |

**Key methods**
- `init(HardwareMap)`: gets every servo in `SERVO_NAMES` (and sets its direction) and the
  encoder, and builds a **fresh, unhomed** turret. **Sets no power** (match rule
  G403). Because it rebuilds everything, the singleton never carries a homed
  state from one OpMode to the next by accident.
- `periodic()`: call every loop. It reads the encoder, updates the angle,
  computes power, and sends it to every turret servo. Nothing assumes a servo
  count: the controller and the runaway / stale guard work on the turret angle,
  not per servo. It measures the loop time
  itself.
- `home(knownDeg)`: the turret is physically at `knownDeg` right now, e.g.
  `TurretEncoderTracker.HOME_ANGLE_DEG` (270 = facing forward, UNVERIFIED).
  Called by the OpMode on INIT or a button, never automatically. Returns
  `false` if the encoder reading is invalid.
- `setTargetDeg(deg)`: where the turret should point. NaN = no target.
- `stop()`: 0 power to all servos.
- `observe()`: reads the encoder and updates turn counting **without sending
  any power**. Safe in init_loop (G403). `V2TeleOp` calls it every init loop.
- `snapshot()` / `restore(snapshot, toleranceDeg)`: AUTO → TeleOp handoff
  (tolerance in encoder degrees, UNVERIFIED).
- `isHomed()`, `getAngleDeg()` (NaN until homed), `getLastPower()`,
  `getGuardStatus()` (review Fix 3; null before `init()`).
- **Runaway / stale guard (review Fix 3)** inside `TurretLoop`: power 0 and a
  **latched** status on motion against the power, a growing error, power with no
  motion (stale / unplugged encoder, jam) or an invalid reading while homed.
  Cleared only by re-homing (in V2TeleOp: restart the OpMode and hold Cross in
  init). See "Turret logic" below.
- Before `init()`, every method is safe: it does nothing, or returns
  NaN / false / `Snapshot.NONE`. `init()` forgets the previous OpMode's servos
  and loop first (review Run 3, R12), so if it throws part-way (a device
  missing) the same holds: no old servo is commanded and `getGuardStatus()` is
  null (tested in `SingletonInitResetTest`).

**Why it can't move yet:** it needs **all** of these: homed, limits set (not
NaN), a target set, nonzero gains, and all five guard thresholds set (review
Fix 3). Today the limits and thresholds are NaN and the gains are 0.

**Gotchas**
- CRServos at power 0 don't hold position; the turret can be pushed.
- The servo directions must make positive power increase the angle. If they
  don't, the limit protection guards the wrong side. Check this first, with
  low power and a hand ready on the disable button.

## AnalogTurretEncoder (in `TurretSystem.java`)

> **ASSUMES ANALOG, UNVERIFIED.** The V2 encoder's sensor type isn't confirmed.

Implements `TurretSystem.TurretLogic.TurretControl.RawAngleSource`. It reads `voltage / getMaxVoltage() × 360`
as the raw encoder angle (0–360). It returns NaN if the max voltage is 0 or
invalid. The conversion is the static `voltsToDegrees(volts, maxVolts)`, which
is unit-tested.

**To swap sensors:** write another class that implements
`TurretControl.RawAngleSource`, then
change the one line in `TurretServos.init()` (in `TurretSystem.java`) that creates
`AnalogTurretEncoder`.

## Open assumptions for the V2 turret (all UNVERIFIED)
- The 2 servo names and the encoder name.
- Servo directions (must make + power = angle increasing).
- Encoder type (assumed analog) and `ENCODER_SIGN`.
- Software limits `MIN_DEG` / `MAX_DEG`.
- Home position (`HOME_ANGLE_DEG = 270`, facing forward).
- Gains `KP`, `KD`, `MAX_POWER`.
- Guard thresholds `RUNAWAY_*` and `STALL_*` (review Fix 3).
- Handoff tolerance (encoder degrees).

---

## Turret logic (pure: `TurretSystem.TurretLogic`, in `TurretSystem.java`)

> Moved from `Utils/DETAILS.md` with the code (Run 2 consolidation). These classes are in the
> `SECTION: PURE LOGIC, NO HARDWARE` part of `robot/TurretSystem.java`; import them as
> `org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretAim` and so on.

### TurretAim (in `TurretSystem.java` (`TurretAiming`))

> **Status: Stage A, math only.** Unit-tested on a PC
> (`TeamCode/src/test/.../Utils/TurretAimTest.java`). **NOT verified on the
> robot.** Used by `teleop/V2TeleOp` and `tuning/V2ShooterDataCollection`.

**Shot distance (Stage F5):** `distanceToUpCellIn(robotX, robotY, heading,
pivotForwardIn, pivotLeftIn, hive, alliance)` = `distanceToTargetIn` to that
alliance's **up CELL**, or **NaN** if the CELL point or the pivot offset is unset
(never throws for unset values). V2TeleOp and the shooter tuning OpMode both call
it with `TurretServos.PIVOT_FORWARD_IN` / `PIVOT_LEFT_IN` and
`HiveTargets.createV2()`, so the tables are collected with the same distance the
TeleOp looks up. Unit-tested in `SharedDistanceTest`.

Pure math for aiming the V2 turret. It has no hardware imports, so it runs in
plain JUnit tests. All methods are static.

**Conventions**
- Field coordinates in **inches**, 0–144 frame (same as `robot/Pinpoint`).
- Robot heading in **degrees**, 0 = +x, counter-clockwise positive.
- Pivot offset is measured from the robot center in the robot's own frame:
  `pivotForwardIn` (toward robot front) and `pivotLeftIn` (toward robot left).
- `aimAngleDeg` output is **relative to robot forward** (not the turret frame), degrees,
  counter-clockwise positive, in **(-180, 180]**. A target directly behind
  returns +180.
- `TurretTargetSelector` adds `FORWARD_DEG` (270) to get the turret angle.

**Key methods**
- `aimAngleDeg(robotX, robotY, robotHeadingDeg, pivotForwardIn, pivotLeftIn, targetX, targetY)`:
  finds the pivot's field position (robot center + offset rotated by heading),
  then returns the angle to the target minus heading, normalized.
- `distanceToTargetIn(...)`: same inputs, returns pivot-to-target distance in inches.
- `chooseReachable(desiredDeg, currentDeg, minDeg, maxDeg)`: returns a
  `TurretAim.Choice` (`angleDeg`, `reachable`). It considers **every**
  equivalent `desired + k·360` (review Run 3; before, only k = −1, 0, 1, so for
  example limits [400, 700] with desired −170 found nothing instead of 550), and
  picks the one inside the limits closest to the current angle. Ties, or a
  non-finite current angle, go to the smallest |k|, then the positive one (the
  old order). If none fits, it returns the limit nearest to any equivalent with
  `reachable = false`. **A non-finite desired angle or limit returns
  `angleDeg = NaN`, `reachable = false`** (review R3; `TurretTargetSelector`
  already checks these first). It throws if `minDeg > maxDeg`. For limits inside
  (−540, 540) the result is identical to the old rule (checked on a grid in
  `TurretAimTest`).
- `normalizeDeg(deg)`: wraps any angle to (-180, 180].

**Gotchas**
- If the target is exactly on the pivot, the angle is meaningless:
  `aimAngleDeg` then returns `-heading`.
- Pass Pinpoint's heading in degrees. Its -180 to 180 range is fine, since the
  math handles any heading.

**Open assumptions (unknown for V2, must be measured; no values are set anywhere)**
- Turret pivot offset from robot center (`pivotForwardIn`, `pivotLeftIn`).
- Turret rotation limits (`minDeg`, `maxDeg`).
- Target field coordinates for the 4 up-cell positions.

**Run the tests:** `./gradlew :TeamCode:testDebugUnitTest`

### HiveTargets (in `TurretSystem.java` (`TurretAiming`))

> **Status: Stage B, logic only.** Unit-tested on a PC
> (`TeamCode/src/test/.../Utils/HiveTargetsTest.java`). **NOT verified on the
> robot.** Used by `teleop/V2TeleOp` (Stage D) through `TurretTargetSelector`.

**V2 setup (Stage F5):** `HiveTargets.createV2()` is the one place for the V2
field targets, shared by V2TeleOp and the shooter tuning OpMode. The 4 CELL
points are **UNSET** (UNVERIFIED; add `setTarget` calls there when measured), and
the starting up CELLs are `V2_INITIAL_UP_CELL_BLUE` / `_RED` (0, UNVERIFIED).

Keeps track of what the turret should shoot at. Each alliance's HIVE has two
CELLs (index `0` and `1`). Exactly one CELL per HIVE is "up" at a time, and only
the up CELL is a legal target. `HiveTargets` stores a target point for each of
the 4 CELLs and knows which CELL is up for each alliance.

It's a normal object, not a singleton: an OpMode creates one with `new` and
owns it.

**Key methods**
- `new HiveTargets(initialUpCellBlue, initialUpCellRed)`: each must be `0` or
  `1`. There's no default, so you have to choose the starting CELL.
- `setTarget(Aliance, cell, x, y)`: set one CELL's point in field inches
  (0–144 frame, same as Pinpoint). NaN or infinite values are rejected.
- `isTargetSet(Aliance, cell)`: has this CELL's point been set?
- `getUpCell(Aliance)`: which CELL is up (0 or 1).
- `toggle(Aliance)`: flip the up CELL, e.g. after the HIVE tips.
- `reset()`: put **both** alliances back to their initial up CELL. Target
  points are kept.
- `getTarget(Aliance)`: returns a `HiveTargets.Target`.
  - `isPresent()` is `false` when the up CELL's point is unset ("no target").
  - `cell()` tells you which CELL is up.
  - `x()` / `y()` give the point, but **throw** if there's no target, so always
    check `isPresent()` first.

**Gotchas**
- All 4 points start **unset**. That is tracked by a flag; an unset point is
  never (0, 0).
- A point being set for the *other* (down) CELL doesn't count: `getTarget()`
  still says "no target" until the up CELL's point is set.
- `Aliance` is spelled with one "l".

**Open assumptions (unknown for V2; no values are set anywhere)**
- The 4 target coordinates (2 CELLs × 2 alliances).
- Which CELL is up at the start for each alliance. The manual says the CELL
  pointing at a FLOWER starts tipped down; which index (0 or 1) that is on our
  field hasn't been decided.
- For now the driver toggles the up CELL by hand: **Left bumper** in
  `V2TeleOp` (running only) toggles our alliance's up CELL.
- Possible later idea (**unverified**): use the Limelight AprilTag clusters to
  detect the up CELL automatically.

**Run the tests:** `./gradlew :TeamCode:testDebugUnitTest`

### V2 turret angle and control (Stage C, Part 1; all in `TurretSystem.java` (`TurretControl`))

> **Status: logic only.** `TurretEncoderTracker` and `TurretController` are
> unit-tested on a PC (`TurretEncoderTrackerTest`, `TurretControllerTest`).
> **NOT verified on the robot.** No hardware wrapper or OpMode uses them yet.

V2 turret hardware (from the team): 3 continuous-rotation servos driven with
the same power, and an absolute encoder on a **100T : 16T** pulley, so the
encoder turns **6.25 times per turret turn**. The encoder's sensor type is
**not confirmed**, so the math only takes plain degree values.

Turret angles (tracker, limits, targets): degrees, **counter-clockwise positive, 270 = forward**
(`TurretAim.FORWARD_DEG`). `TurretAim.aimAngleDeg` alone returns degrees from robot forward (0 = forward).

#### RawAngleSource

A one-method interface, `readRawDegrees()`, returning the encoder angle (0–360),
or NaN if unavailable. The hardware wrapper (Stage C Part 2) will implement it
for the real sensor.

#### TurretEncoderTracker

**Why homing is required.** The encoder spins 6.25× faster than the turret, so
the same raw reading comes back every **360 / 6.25 = 57.6° of turret**. A single
reading can't tell which of those 57.6° sections the turret is in. The tracker
counts encoder motion from a known position instead. That count is lost at
power-up, so the turret **must be homed every time**. Until then the angle is
reported as **NaN ("not homed"), never a guess**.

- `new TurretEncoderTracker(ratio, sign)`: `ratio` is usually
  `DEFAULT_RATIO` (100/16 = 6.25). `sign` is +1 or −1, chosen so the angle
  increases counter-clockwise (**UNVERIFIED**).
- `update(rawDeg)`: **call every loop.** Adds the shortest-path change since
  the last reading. NaN readings are ignored (`lastReadingValid()` turns false).
- `setHome(knownTurretAngleDeg)`: "the turret is physically at this angle right
  now". It needs at least one valid reading first.
  - **Who calls it:** the OpMode, on INIT or a button press, with the turret
    physically at the home position. Nothing calls it automatically. (The old
    robot auto-calibrated inside `initialize()`, which assumed the turret was
    parked. V2 doesn't do that.)
  - `HOME_ANGLE_DEG = 270`: turret facing forward, toward the intake.
    **UNVERIFIED.**
- `isHomed()`, `getTurretAngleDeg()` (NaN until homed), `getUnwrappedEncoderDeg()`.

**Gotchas**
- If the encoder moves more than 180° between two `update()` calls (28.8° of
  turret at 6.25:1), the count goes wrong. Keep loops fast and call it every loop.
- The angle is continuous, not wrapped: it can go past ±180 if the limits allow.
- After a power cycle or code restart, home again.

#### TurretController

PD on turret-angle error.
- `new TurretController(kP, kD, maxPower)`: no defaults; values are **UNTUNED**.
- `calculate(homed, currentDeg, targetDeg, minDeg, maxDeg, dtSec)` returns the power:
  - **0** if not homed, if either limit is NaN (unset), if the target or
    current angle is NaN, or if `minDeg > maxDeg`.
  - The target is clamped into [min, max]. The error is a plain difference, with
    **no wrap-around**, so the turret moves straight to the target and never
    "short-cuts" through the area outside its limits.
  - D uses how fast the measured angle is changing (`dtSec` in seconds), so a
    sudden target change doesn't cause a jolt.
  - Output is clamped to ±`maxPower`, and it **never pushes further past a
    limit** (≥ max → no positive power; ≤ min → no negative power).
- `reset()` clears the D-term memory.

**Sign convention:** positive power must make the turret angle **increase**. The
hardware wrapper must set servo directions so this is true, or the limit guard
protects the wrong side.

#### AUTO → TELEOP handoff (snapshot / restore)

> **Status: logic only, unit-tested. NOT verified on the robot.** No OpMode
> uses it yet. Saving and restoring between OpModes is wiring for a later stage.

Homing at the start of TeleOp is slow. If AUTO already had a homed turret, its
state can be handed over.

- `tracker.snapshot()` returns a `TurretEncoderTracker.Snapshot` holding the
  turret angle and the last raw encoder reading. It returns `Snapshot.NONE` if
  the tracker isn't homed. Check `isPresent()` before reading its values; the
  getters throw on `NONE`.
- `tracker.restoreFrom(snapshot, currentRawDeg, toleranceDeg)` returns `true`
  and makes the tracker homed **only if** the snapshot exists and the raw
  encoder moved no more than `toleranceDeg` (shortest path, so it works across
  the 0/360 seam) since the snapshot. The small change it finds is added to the
  angle.
  - It returns `false` and **changes nothing** if the snapshot is missing
    (`NONE` or `null`), the current reading is NaN, the tolerance is
    NaN / negative / 180 or more, or the encoder moved too far.
  - `toleranceDeg` is in **encoder** degrees (it compares raw readings).
    There's no default, and its value is **UNVERIFIED**.

**Intended use (later stage):**
1. At the end of AUTO, the OpMode saves `tracker.snapshot()` in a **static**
   field, which survives switching OpModes inside the same app run.
2. In TeleOp init, it reads the encoder and calls `restoreFrom(saved, raw, tol)`.
3. If that returns `false`, the turret is **not homed**: the driver must home
   it by hand before the turret will move.

**Limits: read before relying on it**
- **Static state is lost** if the Robot Controller app restarts, the code is
  re-deployed, or the robot's power is cycled. Then there's no snapshot, and the
  turret must be homed by hand.
- **CR servos at power 0 don't hold position.** Between AUTO and TeleOp the
  turret can drift or be bumped. The tolerance check catches small and medium
  moves.
- **A move of a whole encoder turn can't be detected.** If the turret moved
  exactly 57.6° (or any multiple), the raw reading is identical, so the restore
  succeeds with the **wrong** angle. A unit test documents this on purpose.
  If there's any doubt, home by hand.

#### PowerOutput and TurretLoop (Stage C Part 2)

> **Status: logic only, unit-tested (`TurretLoopTest`). NOT verified on the
> robot.** Used by `TurretSystem.TurretHardware.TurretServos`, which `teleop/V2TeleOp` uses (Stage D).

- `PowerOutput` is a one-method interface, `setPower(double)`. The hardware
  class implements it by sending the same power to all 3 turret servos.
- `TurretLoop(source, tracker, controller, output, guard)` ties the pieces together.
  The older 4-argument constructor uses `GuardConfig.UNSET`, so **it never moves**
  (review Fix 3).
  - `update(dtSec)` runs every loop: read the raw encoder → `tracker.update` →
    **guard** → `controller.calculate(...)` → `output.setPower(...)`. It returns the power.
  - **Runaway / stale guard (review Fix 3).** `GuardConfig(oppositeDeg,
    errorGrowthDeg, stallSec, stallMinMoveDeg, stallMinPower)`, all NaN in
    `GuardConfig.UNSET`. Review Run 4 added an optional 6th value,
    `settledDeadbandDeg` (the 5-argument constructor = NaN = no exemption). While
    homed, each `update()` checks, with the power sent on the **previous** loop:
    1. the reading is valid, else `STALE_ENCODER_INVALID` (the turn count can't be
       trusted after a gap);
    2. `TurretTuning.RunawayDetector` (the tuning OpMode's, reused): motion against
       the power → `RUNAWAY_OPPOSITE_MOTION`, error growing toward a fixed target →
       `RUNAWAY_ERROR_GROWING` (it uses the target clamped into the limits);
    3. `TurretTuning.StallDetector` (new): pushing at ≥ `stallMinPower` without
       moving `stallMinMoveDeg` for `stallSec` → `STALE_NO_MOTION` (an unplugged
       analog encoder reads a constant voltage, so the angle stops changing).
       **Settle exemption (review Run 4):** with `settledDeadbandDeg` set and
       \|angle − clamped target\| ≤ it, this check is skipped and its window
       restarts (pushing time from before never counts after leaving). Runaway
       checks (2.) still run there. NaN = the check applies everywhere (as before);
       a set value must be finite > 0, else `THRESHOLDS_UNSET`. Trade-off: an
       encoder that freezes inside the deadband is not caught by this check.
       Tests: `TurretSettleExemptionTest`.

    A trip sends power **0** and **latches** until a successful `home()` or
    `restore()` (or a new loop: OpMode restart). Not homed: no checks (the
    controller already gives 0). **Any threshold NaN or invalid = power 0 every
    loop, `THRESHOLDS_UNSET`** (the tuning OpMode's rule). `getGuardStatus()`
    returns `OK`, `THRESHOLDS_UNSET` or the trip. With thresholds set and nothing
    wrong, the output is exactly the same as without the guard (tested).
    Tests: `TurretGuardTest` (fake turret: frozen encoder, NaN reading, reversed
    servo, re-home / restore recovery, failed home keeps the trip, every NaN
    threshold, production defaults unset, normal move identical).
  - `setTargetDeg(deg)` and `setLimits(min, max)` both start as **NaN (unset)**.
    While anything is unset, or the turret isn't homed, the power sent is
    **exactly 0**. A unit test checks every power sent while unhomed.
  - `home(knownDeg)` takes a fresh reading and homes. It returns `false`
    instead of throwing if that reading is invalid. A successful home clears a
    latched guard trip.
  - `snapshot()` and `restore(snap, toleranceDeg)` pass through to the
    tracker. `restore` uses a fresh reading.
  - `stop()` sends 0 and clears the D-term memory.
  - `observe()` (Stage D1) reads the raw encoder and updates the tracker
    **only**: no controller call, no output call, so no power is ever sent.
    It doesn't home by itself. Use it where power isn't allowed (init_loop,
    G403) so turn counting continues if the turret is moved by hand. Unit
    tests check that it sends nothing, keeps unwrapping across calls, and
    hands over to `update()` without a jump.
  - Target selection is done outside, by `TurretTargetSelector` (Stage D).

#### TurretTargetSelector (in `TurretSystem.java` (`TurretAiming`)) and RobotMode (Stage D)

> **Status: logic only, unit-tested (`TurretTargetSelectorTest`, every
> status). NOT verified on the robot.** Used by `teleop/V2TeleOp`.

`RobotMode` is a plain enum: `INTAKE`, `SHOOT`.

`TurretTargetSelector.select(robotX, robotY, robotHeadingDeg, alliance,
hive, pivotForwardIn, pivotLeftIn, minDeg, maxDeg, currentDeg, homed)` returns a
`Result` with a `status` and a `targetDeg` in the turret frame (NaN when there is
no target). It does not depend on intake / shoot mode or the flywheel. The aim is
`FORWARD_DEG + TurretAim.aimAngleDeg`, fitted by `TurretAim.chooseReachable`.
Checks run in this order and the first match wins:

| # | Condition | Status | `targetDeg` |
|---|---|---|---|
| 1 | not homed, or current angle NaN | `NOT_HOMED` | NaN |
| 2 | a limit is NaN/infinite, or min > max | `LIMITS_UNSET` | NaN |
| 3 | a pivot offset is NaN/infinite | `PIVOT_UNSET` | NaN |
| 4 | the up CELL's point is unset, or the pose isn't finite | `NO_TARGET` | NaN |
| 5 | no candidate angle fits the limits | `UNREACHABLE` | nearest limit |
| 6 | otherwise | `OK` | reachable aim angle |

- The aim point only ever comes from `HiveTargets`, so it never aims at (0, 0)
  or a guessed value.
- `UNREACHABLE` returns the nearest limit (not NaN) so the turret waits at the
  edge instead of getting 0 power and drifting.
- A null alliance or `hive` throws `IllegalArgumentException`.

#### Open assumptions (all UNVERIFIED for V2)
- Encoder sensor type (analog or other) and its direction (`sign`).
- Software limits `minDeg` / `maxDeg`: unknown; leave NaN until measured.
- Home position (`HOME_ANGLE_DEG = 270`, forward).
- Gains `kP`, `kD`, `maxPower`.
- Handoff `toleranceDeg` (encoder degrees).
- Turret pivot offset (forward/left inches), placeholders in `teleop/V2TeleOp`.

#### Old robot reference only (DECODE, single DC motor + 1:1 analog encoder)
Not used as defaults. Values from the old `robot/Turret.java`:
`turretKp = 0.05`, `turretKd = 0.005` (D per loop, not per second),
`maxPower = 0.4`, `turretOffSet = 340`, parked angle `270`, limits `80`–`350`.
The old `Subsystems.md` disagrees with that code (`0.03` / `0.002` / offset `350`).
The old robot had a different actuator and no gear ratio, so none of these
transfer directly.

**Run the tests:** `./gradlew :TeamCode:testDebugUnitTest`

### V2 turret tuning logic (Stage G; all in `TurretSystem.java` (`TurretTuning`))

> **Logic only, unit-tested. NOT verified on the robot.** Used only by
> `tuning/V2TurretTuning` (TUNING ONLY). See [`tuning/DETAILS.md`](../tuning/DETAILS.md)
> for the safety rules and how to tune.

Same sign convention as `TurretControl`: degrees, **CCW positive as seen from
above**, positive power = angle increasing. Every setting is passed in, and NaN
or invalid settings give 0 output (never a guessed default).

| Class / method | What it does |
|---|---|
| `LimitGuard.of(a, b, margin)` | Safe limits = the two recorded limits (either order) moved inward by `margin` (> 0). `UNSET` if anything is missing or nothing is left. `inside()`, `nearLimit()`, `clampTarget()`, and `guard(angle, power)`, which zeros power pushing past a safe limit. **`guard()` relies on the sign**: use it only after the direction test passed. `leftBelowRight()` flags a likely `ENCODER_SIGN` error. |
| `JogRamp` | Stick → power: deadband, × max power, **rises** at most `rampPerSec × dt`, **drops** at once (release, smaller stick, reversal through 0). |
| `RunawayDetector` | Latching cutoff: net motion against the power's sign > `oppositeDeg`, or \|error\| growing > `errorGrowthDeg` while pushing toward the target (restarts on a new target). Uses the power sent on the **previous** loop. NaN thresholds never trip (`thresholdsValid()` lets the OpMode refuse power). |
| `StallDetector` (review Fix 3) | Latching "power but no motion" cutoff, next to `RunawayDetector` (which has no such check). While \|power sent last loop\| ≥ `minPower` with the same sign, the angle must move `minMoveDeg` from where the push began within `stallSec`, else it trips. Moving restarts the window; smaller power, a sign change or an unknown angle restart it and never count. NaN thresholds never trip (`thresholdsValid()`; `minPower` must be in (0, 1]). Used by `TurretLoop`, not by the tuning OpMode. |
| `DirectionTest` | Applies a small positive power until a time or travel limit, then gives `INCREASED` / `DECREASED` / `NO_MOVEMENT`. **Aborts when the measured angle leaves the safe range on either side**, never assuming the sign. Also `INVALID_SETTINGS`, `ABORTED_ANGLE_LOST`, `ABORTED_BY_USER`. |
| `DirectionStatus` | This session's results for **any number of servos** (`new DirectionStatus(servoCount)`; V2 has 2). `allPassed()` = all-servo test INCREASED and no servo DECREASED. Per-servo results are recorded only after the all-servo test INCREASED. Aborts are ignored. `clear()` on re-home. `suggestedForward()` gives the directions with the suggested flips. |
| `StepResponse` | Error and the largest overshoot past the target for one target step. |
| `HoldButton` | Fires once after a button is held `holdSec` (used for homing). |
| `measuredRatio(enc, protractor, home)` | \|encoder deg since home\| / \|protractor − home\|. NaN under 1° of turret movement. |
| `adjust(value, step, dir, min, max)` | One button step, clamped. Unchanged if step is NaN. |
| `pasteLines(...)` / `javaNumber(v)` | Lines to paste into `TurretServos` / `TurretEncoderTracker`. NaN limits / home print as `Double.NaN`; an untuned (NaN) gain `KP` / `KD` / `MAX_POWER` prints `// KD: not tuned, leave the current value` instead (review Run 4: `TurretController` throws on a NaN gain). |

Tests: `TurretLimitGuardTest`, `TurretJogRampTest`, `TurretRunawayDetectorTest`,
`TurretDirectionTestTest`, `TurretTuningMiscTest`, and `TurretGuardTest` (`StallDetector`).

---

## V2 intake, transfer, sensors and gate (Stage E Part 2)

**File layout:** `TransferMotor`, `Gate` and `BallSensors` live in
`Intake.java` as static nested classes (merged with no behavior
change); import them as e.g. `org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.Gate`.
`Intake.java` stays a separate, byte-for-byte copy of the old robot's file.

> **Status: compiles; NOT verified on hardware.** Used by `teleop/V2TeleOp`
> (Stage E Part 4), each part guarded so a missing one never blocks driving. The decisions (when to run, count, open the
> gate) live in `Intake.IntakeLogic.IntakeTransferController`; these classes only talk to
> hardware. See "Intake logic" below.

All hardware names, directions, powers, positions and thresholds below are
**UNVERIFIED placeholders**. None of these classes use FTC Dashboard.

### Intake
**The old robot's code, unchanged.** It was a byte-for-byte copy (`cmp` identical) in its own
`robot/Intake.java`; since the Run 2 consolidation that body (`INSTANCE`, `init`, `on`, `idle`,
`reverse`, the power constants) is the top-level body of `robot/Intake.java`, unchanged, with the
nested intake classes added around it. Callers still use `Intake.INSTANCE`.
- **Hardware-map name:** `intake` (`DcMotor`). UNVERIFIED on V2.
- `init(HardwareMap)`: gets the motor, sets **power 0** (no motion), then
  RUN_WITHOUT_ENCODER. **Throws** if `intake` is missing.
- `on()` = +1.0, `idle()` = 0, `reverse()` = −1.0. They do nothing before `init()`.
- **Gotchas:** it can't set a motor direction (it uses the SDK default,
  FORWARD). If the V2 intake spins the wrong way, `Intake.java` needs a
  one-line change, with approval. The power values are fixed at ±1.0.

### TransferMotor (in `Intake.java`)
One motor that moves balls from the intake up to the magazine.

| Constant | Value | Meaning |
|---|---|---|
| `NAME` | `transfer` (`DcMotor`) | UNVERIFIED |
| `DIRECTION` | FORWARD | UNVERIFIED |
| `POWER` | **NaN** | **FULL** power (0..1): firing, and reverse (−POWER). **NaN = unset = 0.** |
| `INTAKE_TRANSFER_POWER` | **NaN** | **LOW** power (0..1) while the gate is closed (INTAKE, and SHOOT after a shot). Low enough that the closed gate holds 4 balls against intake + transfer. **NaN = unset = the transfer stays stopped with the gate closed** (the old behavior). Must be ≤ `POWER`. UNVERIFIED; tune after the gate open position. |

- `init(HardwareMap)`: gets the motor, sets the direction and
  RUN_WITHOUT_ENCODER, and sends **power 0**. **Throws** if the motor is missing.
  It forgets the previous OpMode's motor first (review Run 3, R12), so after a
  throw `apply` / `stop` command nothing (tested in `SingletonInitResetTest`,
  `GateTransferApplyTest`).
- `apply(IntakeTransferController.Output)`: sends the output's `transferPower`,
  which the controller already limited (**gate interlock**: above
  `INTAKE_TRANSFER_POWER` only with the gate commanded open in the same loop).
  This is the **only public way** to run the transfer; `setDir` is
  package-private (kept for the R12 test). `stop()` sends 0. `getLastPower()`, `isPowerSet()`.
- `powerFor(dir, power)` is the pure helper, unit-tested in `TransferMotorTest`.

### BallSensors (in `Intake.java`) — digital, ball-count rework
The four REV Color Sensor V3 are **removed** (design change from the team; Luke
built the intake). Counting now uses digital sensors only; the counting rules are
`Intake.IntakeLogic.BallCounter` (see "Intake logic" below).

- **Entry:** one **Pololu Digital Distance Sensor v2, 5 cm** (item 5460) at the
  intake entry. Digital output, **ACTIVE-LOW: pin low = object within 5 cm**
  (the 5 cm range is fixed by the part). Configure as a **Digital Device** named
  `entryBeam`.
- **Exit:** **1 to 4 Brushland Labs Color Rangefinders** at the top of the
  magazine, counting balls that **leave** the robot. How many are fitted is
  UNVERIFIED: missing names are skipped. Each is set up **once over I2C** with
  **Tune: V2 Exit Sensor Setup** (`tuning/`), then moved to a **digital port** and
  read there: **Pin 0 = ball present** (distance below the written threshold),
  Pin 1 unused for now. Configure the Pin 0 channel as a **Digital Device** named
  `exitSensor1` … `exitSensor4`.

| Constant | Value | Meaning |
|---|---|---|
| `ENTRY_NAME` | `entryBeam` (Digital Device) | UNVERIFIED |
| `EXIT_NAMES` | `exitSensor1` … `exitSensor4` (Digital Device) | UNVERIFIED; fit 1 to 4 |
| `ENTRY_ACTIVE_LOW` | `true` | Pololu 5460: pin low = detected (product description, as given by the team) |
| `EXIT_ACTIVE_LOW` | `false` | Brushland Pin 0 polarity. **UNVERIFIED**: check with **Tune: V2 Ball Sensors** |
| `EXIT_PIN0_CHANNEL` | `UNVERIFIED` (`EVEN` / `ODD`) | **The one constant** for which channel of a digital port carries Pin 0. The SDK binds a name to a channel in Configure Robot, so code cannot pick the channel; Config Check and Ball Sensors tuning compare each `exitSensorN`'s channel with this and warn |
| `ENTRY_DEBOUNCE_SEC` | **NaN** | Beam blocked this long = one ball |
| `ENTRY_MIN_CLEAR_SEC` | **NaN** | Beam clear this long between two balls |
| `ENTRY_STUCK_SEC` | **NaN** | Beam blocked longer = stuck fault (NaN = no check) |
| `EXIT_DEBOUNCE_SEC` | **NaN** | Exit pin must hold a state this long |
| `EXIT_MERGE_WINDOW_SEC` | **NaN** | Two exit sensors within this window = one ball |
| `DRIFT_FIX_SEC` | **NaN** | Count 0 but an exit sensor sees a ball this long → count 1 |

All times are UNVERIFIED; **NaN = that rule does nothing** (with the entry times
NaN the count is "unavailable" and V2 TeleOp runs the intake manually only).
`counterConfig()` builds the `BallCounter.Config` from them (V2 TeleOp uses it;
the tuning OpMode starts from the same values).

- `init(HardwareMap)`: gets **each device in its own try/catch**; a missing one
  is skipped (shown as missing), **never thrown**. Sets each channel to INPUT
  (pin direction, not an actuator).
- `update()`: once per loop, `getState()` on each present channel. **No I2C in the
  loop** (a Brushland I2C read takes about 7 ms). Digital inputs are part of the
  hub's bulk read, so the reads are served from the bulk cache **if** bulk
  caching is on (V2 TeleOp does not turn it on today; see the root README). A
  read that throws marks that device missing.
- `fill(BallCounter.Readings)`: decoded "detected" states for the counter;
  missing devices are "unavailable".
- `isEntryPresent()`, `getEntryPinHigh()`, `isExitPresent(i)`, `getExitPinHigh(i)`,
  `exitsFound()`, `get…ConnectionInfo()`, `get…Error()` for telemetry.
- `pin0ChannelCheck(info, expected)`: pure, unit-tested; reads the channel from
  the SDK connection info (`"…; digital port N"`).

**Wiring notes (UNVERIFIED until wired):**
- **Cable mismatch:** the Pololu sensor uses a **JST SH** connector (as given by
  the team; check the part you received), the REV hub uses **JST PH**: an
  **adapter cable is needed**. Check the Pololu supply voltage against the hub's
  digital port before powering it.
- Each REV digital port has **two channels**. A Brushland sensor drives Pin 0 and
  Pin 1 onto those two channels; which one is Pin 0 is UNVERIFIED (record it in
  `EXIT_PIN0_CHANNEL`). If an `exitSensorN` never changes with a ball in front of
  it, it is probably configured on the Pin 1 channel: move it to the other
  channel of that port in Configure Robot.
- **Brushland I2C-then-digital:** plug into an **I2C** port and configure as
  "REV Color Sensor V3" (default address 0x52) only for the one-time setup, then
  move the cable to a **digital** port. **Holding the sensor's reset button
  returns it to I2C mode.** The ported helper notes that analog output needs the
  sensor's switch flipped away from the connector side; we use digital, so leave
  it in the digital position (check the Brushland docs, https://docs.brushlandlabs.com).
- An unplugged digital input normally reads high, which for the active-low
  entry beam means "clear": a pulled cable is **not** detectable as missing.
  Config Check shows the live pin level; check it with a hand in front.

### Gate (in `Intake.java`)
One **Axon servo in positional mode** that blocks balls. The mechanical team says it
can't hold 4 balls against the intake and the transfer both pushing, so the
transfer is limited until the shot (see `IntakeTransferController` in
"Intake logic" below).

| Constant | Value | Meaning |
|---|---|---|
| `NAME` | `gate` (`Servo`) | UNVERIFIED |
| `CLOSED_POS` | **0.0** | closed = 0 per team, servos zeroed 12/16. |
| `OPEN_POS` | **NaN** | UNVERIFIED. **NaN = the gate never opens, so full transfer never happens: firing blocked until the open position is set.** |

- `init(HardwareMap)`: gets the servo and sends **no position command**
  (match rule G403). **Throws** if the servo is missing.
- `isConfigured()`: servo found **and** both positions set (the gate can OPEN).
  `canClose()`: servo found and `CLOSED_POS` set.
- `apply(IntakeTransferController.Output)`: sends the output's gate command
  (only when it changes). The **only public way** to move the gate; the
  OpMode must not call it in TeleOp init or init_loop, so **the first gate
  command is sent on Start**. With `CLOSED_POS` = 0.0 the gate now **moves to
  closed on the first loop after Start**.
- `getLastCommand()`: the last command actually sent (null if none).
- `positionFor(cmd, open, closed)` is the pure helper, unit-tested in `GateTest`:
  CLOSED needs only `closed`; OPEN needs both (NaN otherwise).
- **PWM range: not set in code.** Gate, hood, wedge (and the turret CRServos)
  use the SDK default, **600–2400 µs** (`PwmControl.PwmRange.defaultRange`,
  checked in the SDK 12.0.0 jar). Axon servos normally use **500–2500 µs**, so
  positions found with the SDK default range may not match an Axon programmed
  for 500–2500. Not changed here (report only).
- **Autonomous note (later stage):** under rule **R103.B** (as given by the
  team, not checked here), AUTO init may pre-position the gate. Nothing does
  that yet.

### Open assumptions (all UNVERIFIED)
- Names `intake`, `transfer`, `entryBeam`, `exitSensor1` … `exitSensor4`, `gate`.
- How many exit sensors (1 to 4), their placement and digital wiring; which
  channel is Pin 0; the Brushland Pin 0 polarity.
- Intake direction (fixed by the copied file), transfer direction, `POWER` and
  `INTAKE_TRANSFER_POWER`.
- Every ball-count time (`ENTRY_*`, `EXIT_*`, `DRIFT_FIX_SEC`) and the exit
  sensors' Pin 0 distance threshold (written with Tune: V2 Exit Sensor Setup).
- Gate `OPEN_POS` (`CLOSED_POS` = 0.0 is the team's value, servos zeroed 12/16; not
  checked on the robot). PWM range of the Axon servos.

---

## Intake logic (pure: `Intake.IntakeLogic`, in `Intake.java`)

> Moved from `Utils/DETAILS.md` with the code (Run 2 consolidation). These classes are in the
> `SECTION: PURE LOGIC, NO HARDWARE` part of `robot/Intake.java`; import them as
> `org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.BallCounter` and so on.

### V2 intake, transfer and gate logic (Stage E Part 1; all in `Intake.java`)

`BallPassCounter`, `GateLogic` (with `GateCommand`) and `IntakeTransferController`
live in `Intake.java` as static nested classes (merged with no behavior
change). Import them as e.g.
`org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController`
and `org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand`.
`ThresholdCapture` is in `Shooter.java` (`Shooter.ShooterLogicV2.ThresholdCapture`).

> **Status: logic only, unit-tested (`BallPassCounterTest`, `GateLogicTest`,
> `IntakeTransferControllerTest`, `SensorPairCombinerTest`, `BallCounterTest`). NOT verified on the robot.** Used by
> `teleop/V2TeleOp` (Stage E Part 4) with the `robot/` hardware classes.

> **Ball-count rework:** the four REV Color Sensor V3 are **removed**. V2 TeleOp
> now counts with **`BallCounter`** (digital entry beam + exit sensors, below) by
> setting `Config.digitalCounter`. The distance path described next
> (`BallPassCounter`, `SensorPairCombiner`, `sensor1/2…`) is unchanged and still
> unit-tested, because the gate / transfer / fire-override / shooter-cycle tests
> drive the controller through it; no OpMode uses it any more.

#### BallCounter (ball-count rework)
Pure logic, unit-tested (`BallCounterTest`); **NOT verified on the robot.**
Sensors (read by `Intake.IntakeHardware.BallSensors` as **digital channels**, never
over I2C):
- **Entry:** one Pololu Digital Distance Sensor v2, 5 cm (item 5460),
  **ACTIVE-LOW: pin low = object within 5 cm**. `detected(pinHigh, activeLow)`
  turns a pin level into "detected".
- **Exit:** 1 to 4 Brushland Color Rangefinders at the top of the magazine;
  Pin 0 = ball present.

Rules (`Config`, all times **UNVERIFIED**, **NaN = that rule does nothing**):

| Field | Rule |
|---|---|
| `entryDebounceSec`, `entryMinClearSec` | **+1** per clear→blocked edge: the beam must read clear for `entryMinClearSec`, then blocked for `entryDebounceSec`. A beam already blocked at start-up is not counted. While the intake is **reversing**, a blocked beam does not count up; a ball that blocks then clears the beam (clear starting while reversing) counts **−1**. Transfer reverse alone (`entryHold`) never counts up. |
| `entryStuckSec` | Beam blocked longer than this, with fewer than 4 counted (a full magazine may rest its last ball at the beam), raises `isEntryStuck()` and **stops entry counting** until the beam reads clear for `entryMinClearSec`. V2 TeleOp shows it and feeds it to the LED **FAULT**. NaN = no check. |
| `exitDebounceSec`, `exitMergeWindowSec` | **−1** when an exit sensor's debounced "seen" **ends** (the ball has left) **while `exitEnabled`** (SHOOT with the gate open, or gate not configured, or fire override). A falling edge with the gate closed / in INTAKE is ignored, so a ball dropping back or leaving backwards through the intake is not a shot. A falling edge on a **different** sensor within `exitMergeWindowSec` of the last counted exit is the **same ball**; the same sensor again is always a new ball. |
| `driftFixSec` | Count 0 but an exit sensor reads "seen" continuously this long: count becomes **1**. |

- The count is always **clamped to 0..4** (`MAX_BALLS`, rule **G407**: at most 4
  scoring elements).
- `isCountAvailable()` is false when the entry beam is missing, its times are
  NaN, or it is stuck: the count is **"unavailable", not zero**. The controller
  then reports `SENSOR_UNCONFIGURED` in INTAKE (manual intake only) and
  `Output.countAvailable` is false.
- `resetCount()` (Triangle in V2 TeleOp, through the controller) sets 0 and keeps
  the sensor states, so a ball sitting at the beam is not counted again.
- Event counters for tuning: `getEntryEvents()`, `getEntryReverseEvents()`,
  `getEntryIgnoredFull()`, `getExitEvents()`, `getExitMerged()`,
  `getExitIgnoredClosed()`, `getDriftFixes()`, `resetEvents()`.

**In the controller** (`Config.digitalCounter` non-null): `BallCounter.update()`
runs once per loop with `Inputs.digital` (filled by `BallSensors.fill`); FULL uses
its count; the exit sensors replace "sensor 2" for the SHOOT empty check
(`EMPTIED`, `isTopBallSeen()`): no exit sensor found = `SENSOR_UNCONFIGURED` in
SHOOT. Gate logic, the transfer rules and "transfer stops in INTAKE when full"
are unchanged. New: `isCountAvailable()`, `isEntryStuck()`, `getBallCounter()`.

Hardware the distance path was written for (all **UNVERIFIED** until the robot exists):
four REV Color Sensor V3, two per position (Stage E1). **Sensor 1** (the
entry pair, combined into one distance by `SensorPairCombiner`) sits at the
intake entry and counts balls. **Sensor 2** (the top pair, combined) sits at
the top of the magazine and detects empty. A ball
is "present" when the sensor's **distance ≤ threshold** (the SDK says the
sensor reads 0.25–6.0 in, and 6.0 when it sees nothing). Time is always passed
in as `nowSec`, so the tests control it.

#### BallPassCounter
- `new BallPassCounter(presentDebounceSec, absentDebounceSec)`. **NaN =
  unset**: `isConfigured()` is false and it never counts. Negative or infinite
  values throw.
- `update(present, nowSec)`, **one count per pass**: "present" must hold for
  the present debounce to count +1; then "absent" must hold for the absent
  debounce before the next count. The count is capped at `MAX_BALLS = 4`
  (rule G407, as given by the team; not checked against the manual here).
- `updateReverse(present, nowSec)` (review Run 3, R5): same debounces and armed
  state, but a counted pass **decreases** the count (floor 0). For the intake in
  reverse. A ball that was counted in and is still at the sensor when reverse
  starts is not counted down (the counter is disarmed), so the count can stay
  high, never low.
- `clearTimers()` (review Run 3, R4): forgets when "present" / "absent" started,
  keeping the count and armed state. The controller calls it on every loop that
  doesn't sample the entry sensor, so the first sample after a gap can't pass
  the debounce at once.
- Review Run 4: the controller samples the entry sensor in **both** modes (SHOOT
  too, same debounces, not while a reverse is held), keeps the count across mode
  switches, and resets it only on `EMPTIED` and `resetCount()` (Triangle).
- `getCount()`, `isFull()`, `reset()` (0 and re-armed), `setCount(0..4)`.

#### GateLogic
- `new GateLogic(openDelaySec, requireShooterReady)`. The delay must be finite
  and ≥ 0.
- `update(mode, nowSec, shooterReady)` returns `GateCommand.OPEN` or `CLOSED`:
  - INTAKE: **CLOSED immediately**.
  - SHOOT: OPEN once `openDelaySec` has passed since entering SHOOT **and**,
    if required, `shooterReady` is true.
  - Once open it **stays open** until INTAKE, even if shooterReady drops,
    because closing on a ball could jam it. Re-entering SHOOT restarts the delay.
- `forceOpen()` (Stage F5, fire override): after an `update()` in SHOOT, latch
  the gate open now (skips the delay and shooterReady). It then stays open until
  INTAKE like a normal opening. Does nothing in INTAKE.
- **12/2026:** the class is unchanged, but `IntakeTransferController` no longer
  takes its gate command from it. It builds one with `requireShooterReady =
  false` and uses it only as the "SHOOT-entry delay has passed" timer. The latch
  above therefore no longer holds the real gate open (see below).

#### IntakeTransferController
Built from a `Config` (public fields). Unknowns default to **NaN = unset**:

| Field | Default | Meaning |
|---|---|---|
| `digitalCounter` | null | Ball-count rework: non-null = count with `BallCounter` from `Inputs.digital` (V2 TeleOp sets it from `BallSensors.counterConfig()`); the distance fields below are then ignored. |
| `sensor1ThresholdIn`, `sensor2ThresholdIn` | NaN | Distance path only. "Ball present" distance, inches. UNVERIFIED. |
| `presentDebounceSec`, `absentDebounceSec` | NaN | Counter debounces. UNVERIFIED. |
| `emptyDebounceSec` | NaN | Sensor 2 must read empty this long. UNVERIFIED. |
| `runOnSec` | 0.0 | Transfer keeps running after the intake auto-stops. Team default, UNVERIFIED. |
| `gateOpenDelaySec` | 0.0 | Gate delay after entering SHOOT. UNVERIFIED. |
| `requireShooterReady` | false | Default false. `teleop/V2TeleOp` sets it from `ShooterLogicV2.requireShooterReady(...)` (true when the flywheel is configured, or when it isn't and `FEED_WITHOUT_SHOOTER` is false; Stage F Part 4 / F5). |
| `transferWaitsForGate` | true | true = the start delay below applies. false = no start delay. **Either way the interlock never lets the transfer go FULL with the gate closed** (the old "transfer runs without the gate" option is gone, 12/2026). |
| `transferStartDelaySec` | 0.0 | Delay from the gate opening to the transfer going FULL (Stage F Part 1). Once per SHOOT entry. The transfer stays at its idle level meanwhile (gate open). **0 = gate open and FULL transfer in the same loop** (the 12/2026 sequence). UNVERIFIED. |
| `transferFullPower` | NaN | FULL transfer power 0..1 (firing; reverse = −this). NaN = 0. V2TeleOp: `TransferMotor.POWER`. UNVERIFIED. |
| `transferLowPower` | NaN | LOW transfer power 0..1 while the gate is closed. NaN = 0 (stopped, the old behavior). Must be ≤ `transferFullPower` when both are set (else the constructor throws). V2TeleOp: `TransferMotor.INTAKE_TRANSFER_POWER`. UNVERIFIED. |

Each loop: fill an `Inputs` (mode, `nowSec`, both sensor distances (NaN if
missing; with 4 sensors, each position's combined `SensorPairCombiner` distance), `gateConfigured`, `shooterReady`, and the held buttons
`manualIntake`, `intakeReverse`, `transferReverse`, `feed`) and call
`update(inputs)`. The `Output` has:
- `intakePower`: −1 / 0 / +1 (matches `Intake.reverse()` / `idle()` / `on()`).
- `transferLevel` (`REVERSE` / `STOP` / `LOW` / `FULL`, **after** the interlock) and
  `transferPower` (the motor power to send, after the interlock; 0 when that level's
  power is NaN). `TransferMotor.apply(output)` sends `transferPower`.
- `transferDir`: −1 / 0 / +1, the sign of `transferLevel` (LOW and FULL are both +1).
  Kept so the older tests and telemetry still read it; it is **not** what is sent.
- `gate`, `requestedMode`, `status`, `count`, `countAvailable` (false = count
  "unavailable"), `fireCondition` (this loop's fire condition, for telemetry).
- `Output` has no public constructor: only the controller builds outputs, and
  `TransferMotor.apply` / `Gate.apply` accept only an `Output`.

##### Gate / transfer sequence and interlock (12/2026)
The mechanical team: the gate is not strong enough to hold 4 balls against two
motors pushing, so the transfer is limited until the shot.

| State | Intake | Transfer | Gate |
|---|---|---|---|
| INTAKE (any status but reverse) | +1 (full) while intaking; 0 when FULL (G407) | **LOW** (`runOnSec` then STOP when FULL) | CLOSED |
| SHOOT, fire condition false, **no shot yet this SHOOT session** | Right trigger only (unchanged) | **STOP** (unchanged) | CLOSED |
| SHOOT, fire condition **true** | **+1 (full)** | **FULL** (same loop as the gate) | **OPEN** |
| SHOOT, fire condition false **after a shot** | Right trigger only | **LOW** (same loop the gate closes) | CLOSED |
| Reverse held (either mode) | −1 if intake reverse | **REVERSE** (−FULL), never limited | follows the fire condition |

- **Fire condition** (`Output.fireCondition`), SHOOT only: fire override held, OR
  (fire request AND (`!requireShooterReady || shooterReady`) AND the SHOOT-entry
  delay `gateOpenDelaySec` passed). Fire request = `feed` (Square) on the manual
  path (sensor 2 unset, which is V2TeleOp today); always true on the automatic
  path (sensor 2 and `emptyDebounceSec` set). Reverse is not part of it.
- **The interlock is in one place:** `out()`, the only place an `Output` is built,
  applies `interlockedTransferPower(requested, gate, lowPower)` (public, pure): the
  transfer is never above `transferLowPower` (0 when NaN) unless the gate is
  commanded OPEN in that same output, and the gate is OPEN only while the fire
  condition is true, in SHOOT, with `gateConfigured`. Zero and negative (reverse)
  power are never limited.
- **Gate unconfigured** (`OPEN_POS` NaN or the servo missing → `gateConfigured`
  false): the gate never opens, the transfer never goes above LOW. **Firing is
  blocked until the open position is set.** Status `GATE_UNCONFIGURED` on the
  automatic path; no automatic `EMPTIED` then (nothing can leave).
- **Exit counting** (digital path): an exit counts only in SHOOT while the gate is
  commanded OPEN this loop (12/2026: no longer when the gate is unconfigured or
  under the override with the gate closed).
- Unit-tested in `GateTransferSequenceTest` (each state and transition, same-loop
  changes, override, mode switch mid-shot, READY drop mid-shot, NaN settings,
  reverse, missing gate, an exhaustive input sweep and a 20 000-loop random walk
  checking the interlock on every output) and `robot/GateTransferApplyTest`.

**The caller must use `requestedMode` as its mode for the next loop.**
`resetCount()` is the manual count reset (the caller detects the button press).
It sets `isCountResetWarning()` (review Run 3, R5) until the next `EMPTIED`:
the reset count may be lower than the balls really held (G407). V2TeleOp shows
`COUNT_RESET_WARNING` ("count reset: balls may still be held, G407") while it is set.
`isTopBallSeen()` (review Run 3, R14): sensor 2 has read "present" at least once
in the current SHOOT session.

Status (first match wins):

| Status | When | Intake | Transfer | Count / mode |
|---|---|---|---|---|
| `MANUAL_REVERSE` | intake reverse or transfer reverse held, either mode | −1 if intake reverse | REVERSE if transfer reverse, else STOP | gate follows the fire condition; only while held. **Count not reset** (review Run 3, R5): with intake reverse, each debounced pass at the entry sensor counts **down** (floor 0); transfer reverse alone never changes the count |
| `SENSOR_UNCONFIGURED` | INTAKE, sensor 1 threshold / debounce / reading is NaN | +1 **only while manual intake held** | LOW while manual intake held, else STOP | count unchanged |
| `INTAKING` | INTAKE, count < 4 | +1 | LOW | counting |
| `FULL` | INTAKE, count = 4 | 0 (manual intake ignored, G407) | LOW for `runOnSec`, then STOP | **no automatic switch to SHOOT** |
| `SENSOR_UNCONFIGURED` | SHOOT, sensor 2 threshold / empty debounce / reading is NaN (manual path) | firing: +1; else manual | firing (feed + READY + delay): FULL with gate OPEN; else STOP / LOW | never switches automatically |
| `WAITING_FOR_GATE` | SHOOT, automatic path, fire condition false (READY or the gate delay), or the transfer start delay after the gate opened | manual (start delay: +1) | STOP / LOW | gate CLOSED (start delay: OPEN) |
| `GATE_UNCONFIGURED` | SHOOT, automatic path, firing wanted but the gate can't open | +1 | **capped at LOW** | gate CLOSED; firing blocked; no `EMPTIED` |
| `WAITING_FOR_EMPTY` | SHOOT, firing (gate OPEN), sensor 2 not yet empty for its debounce time, **or no ball seen at sensor 2 yet this SHOOT session** (R14) | +1 | FULL | |
| `EMPTIED` | SHOOT, a ball was seen at sensor 2 this session, then sensor 2 empty for `emptyDebounceSec` | 0 | STOP | **count reset to 0, `requestedMode` = INTAKE, gate CLOSED**, count-reset warning cleared |
| `FIRE_OVERRIDE` | SHOOT, `fireOverride` held (checked first in SHOOT, after `MANUAL_REVERSE`) | +1 | FULL (LOW if the gate can't open) | gate OPEN while held (closes on release); **no automatic EMPTIED while held** |

Rules:
- In SHOOT the transfer goes FULL only while the fire condition is true **and**
  the gate is commanded OPEN in the same loop (the interlock above).
- **Transfer start delay:** when `transferWaitsForGate`, FULL also waits
  `transferStartDelaySec` from the first loop the gate is OPEN. The
  delay is latched once passed: it does **not** repeat when `shooterReady`
  drops and returns. It restarts on each new SHOOT entry. With the default 0 the
  gate and the FULL transfer change in the same loop (unit-tested in
  `TransferStartDelayTest`, `GateTransferSequenceTest`).
- The empty timer only runs while firing (transfer FULL), and restarts whenever
  sensor 2 sees a ball.
- **The empty timer only arms after sensor 2 has read "present" at least once
  in the current SHOOT session** (review Run 3, R14): a valid reading ≤ the
  threshold on any SHOOT loop, also while waiting for the gate / READY, under the
  fire override, or with a reverse held. Cleared on every mode change and on
  `EMPTIED`. Until then SHOOT never switches back by itself (status
  `WAITING_FOR_EMPTY`, transfer FULL); **the driver can still switch modes**.
  So entering SHOOT with no balls, or a misaimed top sensor, means a manual
  switch back.
- The counter counts up in **INTAKE and SHOOT** (SHOOT since review Run 4: entry
  passes with the same debounces, also under the fire override and while waiting
  for the gate) and down only under intake reverse (R5); no count-up while a
  reverse is held. On a loop without a valid entry sample its debounce timers are
  cleared (R4).
- In SHOOT the count only goes **up** (balls shot out are not counted down until
  `EMPTIED`), so it can be high there, never low.
- In SHOOT, manual intake runs whatever the count is (it is counted now, but not
  stopped at 4). **While firing the intake runs at full speed automatically**
  (12/2026, mechanical team), also with 4 balls held. G407 there is up to the
  driver: a 5th ball can be pulled in during a shot.
- A **manual** switch either way (driver) keeps the count; only `EMPTIED` and
  `resetCount()` (Triangle) reset it. The gate closes immediately on a switch to
  INTAKE (with the transfer at LOW, same loop).
- **Fire override (Stage F5, `Inputs.fireOverride`, held):** in SHOOT the fire
  condition is true **regardless of** shooterReady, sensor 2 (also when
  unconfigured), the gate open delay and the transfer start delay: gate OPEN and
  transfer FULL, still through the interlock (gate unconfigured = LOW only).
  Manual reverse still wins for the motors. While held there is no automatic
  `EMPTIED` (the empty timer is reset). On release the gate **closes** and the
  transfer goes back to LOW in the same loop (12/2026; it used to stay latched
  open), then follows the normal rules (the start delay doesn't repeat).
  **Ignored in INTAKE**, so the 4-ball cap and the counter are unaffected.
  Unit-tested in `FireOverrideTest`, `GateTransferSequenceTest`.

> **Empty hold time (`emptyDebounceSec`, V2TeleOp `EMPTY_DEBOUNCE_SEC`) must cover
> the last ball's travel** from sensor 2 through the gate into the flywheel. On the
> `EMPTIED` loop the mode switches to INTAKE, and the gate closes and the flywheel
> gets power 0 **on that same loop** (`ShooterLogicV2.cycleStep`). If the hold time is
> shorter than the travel, the last ball meets a closing gate or a stopping flywheel.

#### Open assumptions (all UNVERIFIED)
- Every threshold and debounce time (NaN until measured with the Part 3
  tuning OpMode).
- `runOnSec = 0`, `gateOpenDelaySec = 0`, `transferStartDelaySec = 0`.
- `transferFullPower` / `transferLowPower` (NaN until tuned). Closing the gate when
  the fire condition ends may close it on a ball (the old latch existed to avoid a
  jam); check on the robot.
- Transfer STOP (not LOW) in SHOOT before the first shot of a session, LOW after:
  both requested by the team; with LOW unset they are the same.
- That distance (not color) is reliable for "ball present" on both sensors.
- Rule numbers G407 (4 balls) and R103.B (gate pre-position in AUTO init) as
  given by the team; not checked against the BIOBUZZ manual here.

**Run the tests:** `./gradlew :TeamCode:testDebugUnitTest`

---

#### SensorPairCombiner (Stage E1)
Turns the two readings at one position (A, B) into **one distance**, which goes
into `IntakeTransferController.Inputs.sensor1DistIn` / `sensor2DistIn`
unchanged. The counter and the controller have **no other logic change**.
Because the result is a distance, both sensors at a position share that
position's threshold.

- `combine(aIn, bIn, mode, ignoreInvalid)` returns `Result {distIn, status}`.
  A reading is **invalid** if it is NaN, infinite or negative (a missing
  sensor reads NaN). Only a null mode throws.
- `Result.present(thresholdIn)`: `distIn ≤ threshold`; false if either is NaN.

| Readings | `ANY` | `ALL` | Status |
|---|---|---|---|
| both valid | smaller (present if **either** sees a ball) | larger (present only if **both** do) | `BOTH_OK` |
| only A valid | A if `ignoreInvalid`, else NaN | same | `ONLY_A` |
| only B valid | B if `ignoreInvalid`, else NaN | same | `ONLY_B` |
| neither valid | NaN | NaN | `BOTH_INVALID` |

NaN makes the controller report its existing `SENSOR_UNCONFIGURED` (manual
fallback). **Single-sensor case:** `combine(a, NaN, mode, true)` returns
exactly `a`, so with only one sensor per position the behavior is the same as
before; `SensorPairCombinerTest.singleSensorBehavesExactlyAsBefore` runs two
controllers side by side to check it.

---

## V2 shooter hardware (Stage F Part 2; all in `Shooter.java`)

> **Status: compiles; pure helpers unit-tested (`ShooterHardwareTest`). NOT
> verified on hardware.** Used by `teleop/V2TeleOp` (Part 4) and `tuning/V2ShooterDataCollection` (Part 3).
> Control decisions live in `Shooter.ShooterLogicV2`; these wrappers only send and
> read. No FTC Dashboard. A missing config never throws.

Import as e.g. `org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel`.
Team facts (UNVERIFIED until built): 2 flywheel motors **with encoders**, a hood
servo that moves over the gear-contact range.

### Flywheel (in `Shooter.java`)

| Constant | Value | Meaning |
|---|---|---|
| `MOTOR1_NAME`, `MOTOR2_NAME` | `shoot1`, `shoot2` (`DcMotorEx`) | The old robot's names. UNVERIFIED |
| `MOTOR1_DIRECTION` | `REVERSE` | Same effect as the old robot's `-power` on motor 1. UNVERIFIED |
| `MOTOR2_DIRECTION` | `FORWARD` | Same effect as the old robot's `+power` on motor 2. UNVERIFIED |
| `TICKS_PER_REV` | **NaN** | Telemetry RPM only; NaN shows RPM as NaN. |
| `MISMATCH_TPS` | **NaN** | Max allowed \|v1 − v2\| (ticks/s). **Required** (review Fix 2): beyond it `FlywheelController` shows `ENCODER_MISMATCH` (never READY) and cuts power once it lasted `MISMATCH_HOLD_SEC` (review Run 4); **NaN = the flywheel runs but is never READY**. UNVERIFIED |
| `MISMATCH_HOLD_SEC` | **NaN** | Review Run 4: seconds a mismatch must last before power is cut (≥ 0; longer than the spin-up transient). Not latched. **NaN = never cut** (status and "never READY" only). UNVERIFIED |
| `MIN_SPINUP_TPS` | **NaN** | Review Run 4 spin-up check: with power 1 the faster encoder must read above this within `SPINUP_TIMEOUT_SEC`, else power 0 and `ENCODER_DEAD`, latched until SHOOT is left (catches **both** encoders dead). Well below the lowest table / fallback speed. **Required: NaN = the flywheel refuses to run** (`CONFIG_UNSET`). UNVERIFIED |
| `SPINUP_TIMEOUT_SEC` | **NaN** | Spin-up check time limit (> 0), longer than the slowest healthy time to pass `MIN_SPINUP_TPS` (low battery). **Required: NaN = the flywheel refuses to run.** UNVERIFIED |

- `init(HardwareMap)`: gets **both** motors in one try/catch. If either is
  missing, `isConfigured()` is false, `getError()` says why, and **nothing is ever
  sent** (never one motor alone). Sets **FLOAT** (as the old robot), the two
  directions (one constant per motor, no sign tricks) and `RUN_WITHOUT_ENCODER`,
  then sends **power 0 only** (G403).
- `update()`: call once per loop. Reads `abs(getVelocity())` (ticks/s) from
  **both** motors. **Control gets both readings** (`getVelocity1Tps()`,
  `getVelocity2Tps()`; review Fix 2: `FlywheelController` controls on the faster
  one and needs both in tolerance for READY). `getFasterTps()` is the faster
  reading (for speed caps, e.g. the Mechanism Test). `getMeasuredTps()` is their
  **average** (NaN if not configured or `isMismatch()`), **telemetry only**: with
  one dead encoder it reads half the real speed (review R1), so never control on it.
- `setPower(0..1)`: the same power to both motors; NaN sends 0; outside 0..1
  throws. `stop()` = `setPower(0)`. Getters: `getVelocity1Tps()`,
  `getVelocity2Tps()` (absolute values), `getRpm()`, `getLastPower()`.
- `getSignedVelocity1Tps()` / `getSignedVelocity2Tps()` (review fix B1): the same
  readings **with their sign** (before `abs`), NaN if not configured. Only for the
  bring-up direction check in `tuning/V2MechanismTest`; control still uses the
  absolute values, so TeleOp behavior is unchanged.
- Pure helpers `measuredTps`, `fasterTps`, `isMismatch`, `powerFor`, `rpm` are unit-tested.
  (`ShooterHardwareTest.nanMismatchDisablesCheck` still asserts that the average of
  0 and 1000 is 500 with the check off; that is now a telemetry value only.)

**Changes from the old robot (flagged):**
- Speed is read from **both** motors and both readings go to the controller
  (faster one for bang-bang, review Fix 2); the old `Turret.getVelocity()` read
  **motor 1 only**. Telemetry (Part 4) shows both.
- The run mode is set to `RUN_WITHOUT_ENCODER` explicitly; the old code never
  set a run mode. The encoder is still read.
- Directions are set with `setDirection` instead of sending `-power` / `+power`.

### Hood (in `Shooter.java`)

| Constant | Value | Meaning |
|---|---|---|
| `NAME` | `hood` (`Servo`) | The old robot's name. UNVERIFIED |
| `MIN_POS`, `MAX_POS` | **NaN** | Servo limits. **While either is NaN, nothing is ever sent.** |

> **Never drive the hood into the gear hard stop.** A plain `Servo` has no
> position feedback, so the code can't detect the stop: `MIN_POS` / `MAX_POS`
> are the only protection. Measure them **inside** the gear-contact range, with
> margin from the hard stop, before setting them.

- `init(HardwareMap)`: gets the servo and sends **no position** (G403). A
  missing servo is caught (`isPresent()` false, `getError()`); it never throws.
- `isConfigured()`: servo found **and** both limits set.
- `command(pos)`: sends nothing if not configured or `pos` is NaN; otherwise
  clamps to `[MIN_POS, MAX_POS]` **again** (second guard after
  `Shooter.ShooterLogicV2.HoodSelector`) and sends only when the position changes.
  The OpMode must not call it in init or init_loop, so **the first hood command
  is sent on Start**.
- `getLastPosition()`: last position actually sent (NaN if none).
- `positionFor(pos, min, max)` is the pure helper, unit-tested.

### Hood re-zero after a gear slip (old robot procedure, reference only)

> **Old robot, `TestHood.java`, reference only. Not adapted to V2 yet.** V2 has no
> `TestHood` OpMode yet, the positions 0 and 0.5 below are **old-robot values**, and
> the V2 `Hood` wrapper sends nothing while `MIN_POS` / `MAX_POS` are NaN (and clamps
> to them otherwise). A V2 hood re-zero OpMode is a possible later step. Re-measure
> `MIN_POS` / `MAX_POS` (inside the gear-contact range) after any re-zero.

Copied from the old robot's README ("Re-Zeroing the Hood (`TestHood.java`)"):

If the hood gear slips or the physical zero shifts:
1. Open **FTC Dashboard** and run `TestHood.java`.
2. Physically detach the hood from its driving gear.
3. In Dashboard, set `hoodPosition` to **0**.
4. Set `hoodPosition` to **0.5**.
5. While the servo is moving toward the 0.5 position, physically slide the hood back into the gears.
6. Verify range of motion in Dashboard.

### Open assumptions (all UNVERIFIED)
- Names `shoot1`, `shoot2`, `hood`; both motor directions; ticks per rev.
- That both motors drive the flywheel together (so each encoder reads the flywheel speed).
- `MISMATCH_TPS`, `MISMATCH_HOLD_SEC`, `MIN_SPINUP_TPS`, `SPINUP_TIMEOUT_SEC`, `MIN_POS`, `MAX_POS`, and where the gear-contact range ends.

---

## Shooter logic (pure: `Shooter.ShooterLogicV2`, in `Shooter.java`)

> Moved from `Utils/DETAILS.md` with the code (Run 2 consolidation). These classes are in the
> `SECTION: PURE LOGIC, NO HARDWARE` part of `robot/Shooter.java`; import them as
> `org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController` and so on.
> **Name:** the holder was `Utils.ShooterLogic`. It is `ShooterLogicV2` because `Utils/ShooterLogic.java`
> must keep its name for the legacy `Interpolator` (the legacy `robot/Turret.java` imports it there).

### ThresholdCapture (Stage E Part 3; in `Shooter.java`)

> **Status: logic only, unit-tested (`ThresholdCaptureTest`).** Was used by
> `tuning/V2BallSensorTuning` for the REV color sensors; **no OpMode uses it since
> the ball-count rework** (digital sensors have no distance to threshold in code;
> the exit sensors' mm threshold is written with Tune: V2 Exit Sensor Setup).

Helps pick a "ball present" distance threshold for a ball sensor.
- `addEmpty(dist)` / `addBall(dist)`: add a sample taken with no ball / with a
  ball. NaN or infinite samples are ignored.
- `getEmptyMin/Max()`, `getBallMin/Max()` (NaN with no samples), and the counts.
- `suggestThresholdIn()`: `(ballMax + emptyMin) / 2` when every ball reading
  is below every empty reading; otherwise NaN.
- `marginIn()`: half the gap, or NaN. `hasOverlap()`: true when the ranges
  touch or overlap. `reset()`.
- The suggestion is a starting point only (UNVERIFIED); a person copies the
  chosen value into `Intake.IntakeHardware.BallSensors`.

### V2 shooter logic (Stage F Part 1; all in `Shooter.java`)

> **Status: logic only, unit-tested (`DistanceTableTest`, `FlywheelControllerTest`,
> `HoodSelectorTest`). NOT verified on the robot.** Used by `teleop/V2TeleOp` (`DistanceTable`,
> `ShotTables`, `FlywheelController`, `HoodSelector`; Stage F Part 4) and
> `tuning/V2ShooterDataCollection` (`FlywheelController`). `ShotLog` was its own
> file from Stage F5 and is nested in `Shooter.java` again since the Utils merge.

Static nested classes, imported as e.g.
`org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController`.
**Units:** speeds are encoder **ticks per second** (as the old robot's
`Turret.getVelocity()`); distances are **inches** from the turret pivot to the
target (`TurretAim.distanceToTargetIn`). The old `ShooterTables`,
`Interpolator` and `robot/Turret` are **not** used and stay unchanged.

Hardware this is written for (all **UNVERIFIED** until the robot exists): 2
flywheel motors that spin only in SHOOT, a hood servo, and speed / hood
position from tables built by distance. The gate opens only once the flywheel
is ready (wired in Part 4 with `requireShooterReady`).

#### DistanceTable
A 1D table, distance (in) → value, **shared by both alliances** (the distance
is already measured to that alliance's target).
- `addPoint(distIn, value)`: points may be added in any order. Throws for a
  negative or non-finite distance, a non-finite value, or a duplicate distance.
- `get(distIn)` **never throws**: NaN if the table is empty or the distance is
  NaN / infinite. Linear interpolation between the two neighbouring points;
  **clamped to the end values** outside the measured range; one point = that value.
- `isEmpty()`, `size()`, `minDistIn()`, `maxDistIn()` (NaN when empty).

#### ShotTables
`loadSpeed(DistanceTable)` (ticks/s) and `loadHood(DistanceTable)` (servo 0–1).
**Both empty** until data is collected on V2; the Part 3 tuning OpMode will print
`t.addPoint(distIn, value);` lines to paste here. With empty tables the flywheel
stays off (`TABLE_EMPTY`) and the hood gets nothing.

#### FlywheelController
`new FlywheelController(config, speedTable)`; the table is read every update, so
it may be filled later. `update(mode, nowSec, distanceIn, tps1, tps2)` takes
**both** motor encoder readings (review Fix 2) and returns
`Output {status, targetTps, power, ready}`. Power is **0 or 1** (magnitude);
motor directions belong to the hardware wrapper (Part 2).
`update(mode, nowSec, distanceIn, measuredTps)` uses one reading for both motors
(single-encoder use and the older tests); **never pass the average of two
encoders** there: one dead encoder halves the average, and bang-bang then drives
the real speed to about 2x the target (review R1).

**Control (old robot style, `robot/Turret.periodic`):** bang-bang on the
**faster** of the two readings. Power 1 below `target − bangBandTps`, power 0
above `target + bangBandTps`, the previous power in between (the band is the
hysteresis). A dead (0), unplugged or stuck-low encoder can't raise the power,
so the healthy motor is never pushed past the target.

**Ready detector:** while not ready, the **larger** of the two errors must stay
`≤ readyTolTps` for `readyHoldSec` (leaving the band restarts the timer), so
READY needs **both** motors in tolerance. Once ready, it drops only when either
error is `> dropTolTps`, and then needs the full hold time again.

| Config | Default | Meaning |
|---|---|---|
| `bangBandTps` | NaN | Bang-bang half band, ticks/s. Old robot used 10 (**reference only**). UNVERIFIED |
| `readyTolTps` | NaN | Becomes ready within this error. UNVERIFIED |
| `dropTolTps` | NaN | Stops being ready beyond this error; must be ≥ `readyTolTps`. UNVERIFIED |
| `readyHoldSec` | NaN | How long the error must stay within `readyTolTps`. UNVERIFIED |
| `fallbackTps` | NaN | Target when the distance is unknown (Stage F Part 2). NaN = flywheel off (`NO_TARGET_DISTANCE`). UNVERIFIED |
| `maxTps` | NaN | Hard overspeed cutoff on **either** reading (review Fix 2). **NaN = the flywheel refuses to run** (`CONFIG_UNSET`, power 0). Must be above every table / fallback speed. UNVERIFIED |
| `mismatchTps` | NaN | Max allowed \|tps1 − tps2\| (review Fix 2). Beyond it: `ENCODER_MISMATCH`, never READY; power 0 once it lasted `mismatchHoldSec`. **NaN = runs but never READY** (a mismatch can't be detected). UNVERIFIED |
| `mismatchHoldSec` | NaN | Review Run 4: how long a mismatch must last before power is cut (≥ 0; 0 = at once, the pre-Run-4 rule). Shorter mismatches (spin-up transients) show `ENCODER_MISMATCH` and block READY only. Never latched. **NaN = never cut** (status only). UNVERIFIED |
| `minSpinupTps` | NaN | Review Run 4 spin-up check: with power 1, the **faster** reading must rise above this within `spinupTimeoutSec`, else power 0 and `ENCODER_DEAD` (latched until SHOOT is left). Catches **both** encoders dead. Keep well below the lowest table / fallback speed. **NaN = the flywheel refuses to run** (`CONFIG_UNSET`). UNVERIFIED |
| `spinupTimeoutSec` | NaN | Spin-up check time limit (> 0). Longer than the slowest healthy time to pass `minSpinupTps`. **NaN = the flywheel refuses to run**. UNVERIFIED |

A set value must be finite and > 0 (`readyHoldSec`, `mismatchHoldSec` ≥ 0), else the constructor throws.

Status (first match wins; Stage F Part 2 order, `TABLE_EMPTY` before the distance;
review Fix 2 added `maxTps`, `TARGET_ABOVE_MAX`, `OVERSPEED`, `ENCODER_MISMATCH`;
review Run 4 added `ENCODER_DEAD`, the spin-up settings and the mismatch hold):

| Status | When | Power | Ready |
|---|---|---|---|
| `NOT_SHOOT_MODE` | mode is not SHOOT (also clears the `ENCODER_DEAD` latch) | 0 | no |
| `ENCODER_DEAD` | latched by the spin-up check below (target shown as NaN) | 0 | no |
| `TABLE_EMPTY` | speed table has no points (checked **before** any lookup; no data at all = always off, even with a fallback) | 0 | no |
| `NO_TARGET_DISTANCE` | distance NaN / infinite **and** `fallbackTps` NaN (also mid-shot: **stops**) | 0 | no |
| `CONFIG_UNSET` | `bangBandTps`, `maxTps`, `minSpinupTps` or `spinupTimeoutSec` NaN | 0 | no |
| `TARGET_ABOVE_MAX` | target (table or fallback) > `maxTps` | 0 | no |
| `SPINNING_UP` | both readings NaN (no feedback) | 0 | no |
| `ENCODER_MISMATCH` | one reading NaN / infinite (one motor can't be checked) | 0 | no |
| `OVERSPEED` | either reading > `maxTps` (checked before the mismatch) | 0 | no |
| `ENCODER_MISMATCH` | \|tps1 − tps2\| > `mismatchTps` (equal = allowed) for at least `mismatchHoldSec` | 0 | no |
| `ENCODER_DEAD` | bang-bang commands power 1 and the faster reading has been ≤ `minSpinupTps` for `spinupTimeoutSec` (any power-0 loop or a reading above restarts the timer); **latches** | 0 | no |
| `ENCODER_MISMATCH` | mismatch shorter than `mismatchHoldSec`, or `mismatchHoldSec` NaN | bang-bang | no |
| `CONFIG_UNSET` | a ready setting or `mismatchTps` is NaN: flywheel **runs**, never ready | bang-bang | no |
| `SPINNING_UP` | running, not ready yet | bang-bang | no |
| `READY` | ready (see detector above) | bang-bang | yes |

Every power-0 row above resets the ready state and the bang-bang memory. Only
`ENCODER_DEAD` latches (until a loop out of SHOOT); the others are checked again
each loop (a dead encoder with `mismatchTps` and `mismatchHoldSec` set keeps the
flywheel near `mismatchTps` at most, cycling on and off; with `mismatchHoldSec`
NaN it is held at the target by the healthy encoder, never READY). Tests:
`FlywheelTwoEncoderTest` (fake flywheel with a dead, stuck-low and stuck-high encoder;
the old average shown overspeeding for the record), `FlywheelSpinupTimeoutTest` and
`FlywheelMismatchHoldTest` (review Run 4).
A new distance gives a new target straight away.

**Fallback (Stage F Part 2):** with the distance unknown and `fallbackTps` set,
`fallbackTps` is the target and the rows below `NO_TARGET_DISTANCE` apply as
normal (it can reach `READY`); `Output.usingFallback` is true. This lets the
flywheel spin as soon as SHOOT is entered, before a distance is known. The hood
has **no** fallback: with an unknown distance it gets nothing. Unit-tested in
`FlywheelFallbackTest`.

#### HoodSelector
`new HoodSelector(minPos, maxPos)` (both NaN, UNVERIFIED; a set limit must be
within 0–1 and min ≤ max). `select(mode, distanceIn, hoodTable)` returns
`Result {status, position}`. **NaN position = send nothing** (the servo holds
its last position). Lookups never throw.

| Status | When | Position |
|---|---|---|
| `NOT_SHOOT_MODE` | mode is not SHOOT (nothing sent outside SHOOT) | NaN |
| `LIMITS_UNSET` | `minPos` or `maxPos` NaN | NaN |
| `NO_TARGET_DISTANCE` | distance NaN / infinite | NaN |
| `TABLE_EMPTY` | hood table has no points | NaN |
| `OK` | table value within the limits | table value |
| `CLAMPED` | table value outside the limits | nearest limit |

#### requireShooterReady (review Run 3)
`ShooterLogicV2.requireShooterReady(require, flywheelConfigured, feedWithoutShooter)`
= `require && (flywheelConfigured || !feedWithoutShooter)`: whether the gate and
transfer wait for flywheel READY. Moved unchanged out of `V2TeleOp.init()` so it
has a unit test (`ShooterCycleTest.requireShooterReadyTruthTable`). V2TeleOp
passes `REQUIRE_SHOOTER_READY`, "flywheel configured" and `FEED_WITHOUT_SHOOTER`.

#### cycleStep (Stage F5)
`ShooterLogicV2.cycleStep(mode, nowSec, distanceIn, tps1, tps2, inputs, itc,
flywheel, hood, hoodTable)` (both encoder readings, review Fix 2; V2TeleOp uses
this one) or the older `cycleStep(mode, nowSec, distanceIn, measuredTps, ...)`
(one reading used for both) runs **one V2TeleOp loop** of the shooter + intake
path and returns `CycleResult {mode, intake, flywheel, flywheelPower, hood,
shooterReady}`. V2TeleOp calls it, and so does `ShooterCycleTest`, so the test
uses the real order:
1. `FlywheelController.update` with the current mode → `shooterReady`.
2. `IntakeTransferController.update` with that `shooterReady` (sets `mode`,
   `nowSec`, `shooterReady` in the inputs; may switch SHOOT → INTAKE).
3. `flywheelPower` = the flywheel's power **only if the mode is still SHOOT**,
   else 0, so the flywheel stops on the same loop as `EMPTIED`.
4. `HoodSelector.select` with the final mode.

Pass `flywheel`, `hood`, `hoodTable` all null when there is no shooter
(`shooterReady` false, power 0). `ShooterCycleTest` drives a full cycle: 4 balls
in INTAKE, SHOOT, fake speed ramp, READY after the hold time, gate open,
transfer start delay, balls leave, empty hold, back to INTAKE with flywheel power
0 on the same loop, gate closed, count 0.

#### ShotLog (Stage F Part 3; nested in `Shooter.java`, own file from Stage F5 until the Utils merge)
The logged points of the data-collection tuning OpMode (`tuning/V2ShooterDataCollection`).
- `add(distIn, tps, hoodPos)`: distance finite ≥ 0, speed finite > 0, hood within
  0–1, else throws. The distance is **rounded to 0.1 in**; logging the same
  rounded distance again **replaces** the earlier point (returns true), so the
  lines never hold a duplicate distance.
- `undo()`: removes the most recently logged point (false if empty). After a
  replace it removes the new point; the replaced one is not restored.
- `speedLines()` / `hoodLines()`: `t.addPoint(%.1f, %.0f);` and
  `t.addPoint(%.1f, %.3f);`, sorted by distance, `Locale.US`, ready to paste into
  `ShotTables.loadSpeed` / `loadHood`. `ShotLogTest` checks they load into a
  `DistanceTable` without throwing.

#### Open assumptions (all UNVERIFIED)
- Every Config value (including `fallbackTps`) and both hood limits (NaN until measured).
- That one distance table per quantity works for both alliances.
- That bang-bang control (as on the old robot) suits the V2 flywheel.
- That motor 1's encoder speed represents the flywheel (Part 2).

---

## Wedge (V2 flower wedge, Stage H; `Intake.java`)

> **Compiles; NOT verified on hardware.** Logic in `Intake.IntakeLogic.WedgeLogic` (unit-tested).

Two servos facing each other, driven in opposite directions, with two positions
(UP and DOWN). Toggled by a driver button in both INTAKE and SHOOT
(`teleop/V2TeleOp`). **Treated as LINKED** (both servos move one part) until the
mech team says otherwise.

| Constant | Value | Notes |
|---|---|---|
| `LEFT_NAME`, `RIGHT_NAME` | `wedgeLeft`, `wedgeRight` (`Servo`) | UNVERIFIED placeholders |
| `LEFT_DIRECTION`, `RIGHT_DIRECTION` | FORWARD, REVERSE | Mirrored. UNVERIFIED |
| `LEFT_UP`, `LEFT_DOWN`, `RIGHT_UP`, `RIGHT_DOWN` | **0.200, 0.700, 0.400, 0.900** | Logical positions 0–1 (after the direction), measured on the robot 12/20 as raw values (both FORWARD): left UP 0.200 / DOWN 0.700, right UP 0.600 / DOWN 0.100. RIGHT is REVERSE and the SDK sends 1 − position, so its constants are 1 − raw. **Any NaN for a state = nothing sent for that state.** A servo or horn change means re-measuring. |
| `FIRST_PRESS_STATE` | `DOWN` (deployed) | The first press after Start goes here. The wedge starts UP (stowed, inside the starting size, R102; team 12/20). |

- `init(HardwareMap)`: gets **both** servos and sets their directions. It sends
  **no position** (G403) and **throws** if either servo is missing (callers use
  try/catch). Both servos or neither: one side alone could twist or stall the
  mechanism.
- `command(Output)`: sends both positions only when the status is `OK` and they
  changed. `setPositions(l, r)` does the same for raw positions (used by the
  tuning OpMode). Invalid positions (NaN, outside 0–1) send nothing.
- `isPresent()`, `isConfigured()`, `positionsSet()`, `outputFor(state)`,
  `getLastLeft()` / `getLastRight()` (NaN until something is sent).
- No command on stop.

**No feedback:** servos report no position, so the wedge state is **assumed
from the last command**. TeleOp starts `UNKNOWN` and sends nothing until the
first press. An **Autonomous that deploys the wedge** must hand its state to
TeleOp later (Autonomous stage); until then TeleOp still starts `UNKNOWN`.

**Servo count (R503):** turret 2 CRServos + gate 1 + hood 1 + wedge 2 = **6 of 8**.

### Open assumptions (all UNVERIFIED)
- Names, directions, all four positions and `FIRST_PRESS_STATE`.
- That the two servos are linked. If they are independent, the tuning OpMode
  should move each one on its own; the TeleOp wiring stays the same.

## Wedge logic (pure: `Intake.IntakeLogic.WedgeLogic`, in `Intake.java`)

> Moved from `Utils/DETAILS.md` with the code (Run 2 consolidation).

### V2 flower wedge logic (Stage H; `Intake.java` (`WedgeLogic`))

> **Logic only, unit-tested. NOT verified on the robot.**

- `WedgeState`: `UP`, `DOWN`, `UNKNOWN`.
- `WedgeToggle(firstPressState)`: call `update(pressed, started)` once per loop,
  also in init_loop with `started = false`, so a press held through Start
  doesn't count. It starts `UNKNOWN`. The first press after Start goes to
  `firstPressState` (UP or DOWN, from `Intake.Wedge.FIRST_PRESS_STATE`). Later
  presses flip UP ↔ DOWN, once per press.
- `outputFor(state, leftUp, leftDown, rightUp, rightDown)` gives an `Output`
  (state, status, `leftPos`, `rightPos`). **Both positions or neither**:

| Status | When | Positions |
|---|---|---|
| `NO_COMMAND_YET` | state `UNKNOWN` | NaN, NaN |
| `POSITIONS_UNSET` | either position for this state is NaN | NaN, NaN |
| `POSITIONS_INVALID` | either is outside 0–1 or infinite | NaN, NaN |
| `OK` | both valid | the pair for this state |

- Tuning helpers: `step` (± step, clamped 0–1), `stepTrim` (clamped ±maxTrim),
  `trimmed` (base + trim, clamped), `validPosition`, `pasteLines`.

**No feedback:** servos report no position, so the wedge state is **assumed
from the last command**. TeleOp starts `UNKNOWN` and sends nothing until the
first press. An **Autonomous that deploys the wedge** must hand its state to
TeleOp later (Autonomous stage); until then TeleOp still starts `UNKNOWN`.

Tests: `WedgeLogicTest`, and `robot/WedgeTest` for the constants and the raw values each servo receives (through `Wedge.init` / `command` and the SDK's `ServoImpl`).

---

## PrismLeds (status LEDs; `Leds.java`)

Drives the **goBILDA Prism RGB LED Driver** over **I2C only (never PWM)** with the
vendor driver in `Prism/` (copied unchanged). Compiles; unit-tested with the real
vendor driver on a fake I2C client (`PrismLedsTest`) and by source text
(`PrismLedsSourceTest`); **NOT verified on hardware.** No Dashboard.

| Constant | Value | Status |
|---|---|---|
| `NAME` | `"prism"` | **UNVERIFIED** config name (the vendor example uses the same). Device type: goBILDA® Prism RGB LED Driver. |
| `LED_COUNT` | 24 (4 strips × 6 LEDs) | **UNVERIFIED** |
| `BRIGHTNESS` | 50 (vendor scale 0..100) | UI choice (less glare and current), not measured. Also the cap in the tuning OpMode. |

**Methods:** `init(hardwareMap)` (gets the device, reads `getNumberOfLEDs()` once;
**never throws**: missing = `NOT_CONFIGURED`), `show(LedStatus.State)` (**sends only
if the state differs from the last one sent**; returns true if it sent), `off()`
(black; sends only if not already off), `setBrightness(int)` (tuning, capped),
`describe()` (telemetry text), getters for the status, error, device LED count,
last state, send count, last send time (ms) and result.

**What one send does:** `clearAllAnimations()`, then one `Solid` (steady) or
`Blink` (slow blink, `LedStatus.SLOW_BLINK_HZ`, off half the period) animation on
`LAYER_0` from LED 0 to `lit − 1`, where `lit = round(fill × LED_COUNT)`. The
blinking runs on the Prism itself, so no I2C traffic is needed to keep blinking.

**Errors:** an I2C exception gives status `ERROR` and never throws. The state is
still remembered, so a failing device is **not retried every loop**; the next
different state is tried again.

**Colours** (`colourOf`, UI choice): FAULT orange, OVERRIDE white, READY green,
SHOOT yellow, FULL purple, INTAKE cyan, IDLE / NOT_CONFIGURED in the alliance colour
(blue / red), OFF black. The alliance colour is a hint only, **never the alliance
marker** (R402.E).

**I2C:** the Prism is a 6th I2C device. The vendor driver sets its bus to 400 kHz.
See `BUILD_DAY_CHECKLIST.md` (0.1, A.7) for wiring and the bus question.

---

## LED status logic (pure: `Leds.LedStatus`, in `Leds.java`)

> Moved from `Utils/DETAILS.md` with the code (Run 2 consolidation). Was `RobotLogic.LedStatus`.

### Status LED logic (`robot/Leds.java` (`LedStatus`))

Pure logic (no hardware or vendor imports). Unit-tested (`LedStatusTest`);
**NOT verified on the robot.** The hardware layer is `Leds.PrismLeds`.

**Inputs** (all already in `V2TeleOp`'s loop): mode, ball count (0..4, clamped),
shooter ready (flywheel READY), fire override, fault, alliance, and "a mechanism is
missing from the config".

**Priority** (first match wins):

| # | State | When | Pattern |
|---|---|---|---|
| 1 | FAULT | `isFault`: turret guard tripped (`RUNAWAY_*`, `STALE_*`; not `THRESHOLDS_UNSET`) or flywheel `OVERSPEED`, `ENCODER_MISMATCH`, `ENCODER_DEAD` | slow blink |
| 2 | OVERRIDE | fire override held | steady |
| 3 | READY | flywheel READY | steady |
| 4 | SHOOT | SHOOT mode, not ready | steady |
| 5 | FULL | 4 balls | steady |
| 6 | INTAKE | 1-3 balls, **fill = count / 4** | steady |
| 7 | NOT_CONFIGURED | a mechanism is missing (alliance colour) | slow blink |
| 8 | IDLE | anything else (0 balls in INTAKE): alliance colour | steady |

NOT_CONFIGURED sits below the game states on purpose, so a missing part on the
bench doesn't hide the ball count. That's my choice; the brief listed the input but
gave it no priority.

**Selector** (`update(inputs, nowSec)`): returns the **same State object** while
nothing changes, so the hardware can skip sending. A new state must be wanted for
`STABLE_SEC` (0.15 s, anti-flicker; FAULT skips this), and the output changes at
most every `MIN_UPDATE_SEC` (0.25 s, rate limit). NaN time = keep the output.
**Both values are UI choices**, not robot measurements.

**Match rules:** `SLOW_BLINK_HZ` = 1 Hz (≤ 2 Hz). The rate limit means no change
pattern can be faster than 1 / (2 × 0.25 s) = 2 Hz (R202.J: never faster than 5 Hz;
a test checks both). The alliance colour is never the alliance marker (R402.E). No
tag-like patterns: only solid fills and a slow blink.
