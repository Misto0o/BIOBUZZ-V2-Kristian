# robot/

Robot subsystems. Each subsystem class is a **singleton**: there is only ever
one copy, which you get through a static field or method instead of `new`.

| Class | Get it with | Status |
|---|---|---|
| `Drivetrain` | `Drivetrain.getInstance()` | From the old robot. Motor directions unverified on V2. |
| `Pinpoint` | `Pinpoint.INSTANCE` | From the old robot. Pod offsets and directions unverified on V2. |
| `Turret` | `Turret.INSTANCE` | **Old-robot scaffolding.** Will be rewritten for V2. |
| `TurretHardware.TurretServos` | `TurretServos.INSTANCE` (import `robot.TurretHardware.TurretServos`) | **V2 turret hardware.** Compiles; logic unit-tested; **NOT verified on hardware**. Used by `teleop/V2TeleOp`. |
| `TurretHardware.AnalogTurretEncoder` | `new AnalogTurretEncoder(analogInput)` (made by `TurretServos`) | Helper, not a singleton. **ASSUMES ANALOG, UNVERIFIED.** |
| `Intake` | `Intake.INSTANCE` | **Copied unchanged** from the old robot (Stage E Part 2). Name `intake` UNVERIFIED on V2. Used by `teleop/V2TeleOp`. |
| `IntakeHardware.TransferMotor` | `TransferMotor.INSTANCE` | **V2 transfer motor.** Compiles; **NOT verified on hardware.** Can't run yet (`POWER` is NaN). Used by `teleop/V2TeleOp`. |
| `IntakeHardware.BallSensors` | `BallSensors.INSTANCE` | **V2 color sensors (4).** Compiles; **NOT verified on hardware.** Used by `teleop/V2TeleOp` and `tuning/V2BallSensorTuning`. |
| `ShooterHardware.Flywheel` | `Flywheel.INSTANCE` | **V2 flywheel (2 motors).** Compiles; **NOT verified on hardware.** Used by `teleop/V2TeleOp` and `tuning/V2ShooterDataCollection`. |
| `ShooterHardware.Hood` | `Hood.INSTANCE` | **V2 hood servo.** Compiles; **NOT verified on hardware.** Sends nothing yet (limits are NaN). Used by `teleop/V2TeleOp` and `tuning/V2ShooterDataCollection`. |
| `IntakeHardware.Gate` | `Gate.INSTANCE` | **V2 ball gate servo.** Compiles; **NOT verified on hardware.** Sends nothing yet (positions are NaN). Used by `teleop/V2TeleOp`. |
| `Wedge` | `Wedge.INSTANCE` | **V2 flower wedge (2 servos, mirrored).** Compiles; **NOT verified on hardware.** Sends nothing yet (positions are NaN). Used by `teleop/V2TeleOp` and `tuning/V2WedgeTuning`. |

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
  driver private). See "V2 shoot on the move" in `Utils/README.md` for the options.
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

## TurretServos (V2 turret, Stage C Part 2; in `TurretHardware.java`)

`TurretServos` and `AnalogTurretEncoder` live in `TurretHardware.java` as static
nested classes (merged with no behavior change). Import them as
`org.firstinspires.ftc.teamcode.robot.TurretHardware.TurretServos`.

> **Status: compiles; the logic behind it is unit-tested; NOT verified on
> hardware.** Used by `teleop/V2TeleOp` (Stage D), which homes it, feeds it
> targets from `Utils/TurretAiming.TurretTargetSelector`, and keeps driving if its hardware
> is missing. Nothing here has run on the robot.

The V2 turret: **3 continuous-rotation servos (CRServos) that all get the same
power**, and an absolute encoder on a 100T : 16T pulley (6.25 encoder turns per
turret turn). The math lives in `Utils/TurretControl.java` (`TurretLoop`,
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
| `PIVOT_FORWARD_IN`, `PIVOT_LEFT_IN` | NaN | Turret pivot offset from the Pinpoint point, inches (forward +, left +). Moved here from V2TeleOp in Stage F5 so V2TeleOp (aim + shot distance) and the shooter tuning OpMode use the same value. UNVERIFIED |
| `KP`, `KD`, `MAX_POWER` | 0.0 | **Placeholders, not tuned values.** 0 means no output even when homed. |
| `RUNAWAY_OPPOSITE_DEG`, `RUNAWAY_ERROR_GROWTH_DEG` | NaN | Runaway guard (review Fix 3), same meaning as in **Tune: V2 Turret**: motion against the power / error growth that trips. Must exceed normal overshoot. **Any NaN = the turret never moves.** UNVERIFIED |
| `STALL_SEC`, `STALL_MIN_MOVE_DEG`, `STALL_MIN_POWER` | NaN | Stale guard (review Fix 3): pushing at ≥ `STALL_MIN_POWER` for `STALL_SEC` without moving `STALL_MIN_MOVE_DEG` trips `STALE_NO_MOTION`. **Any NaN = the turret never moves.** UNVERIFIED |
| `SETTLED_DEADBAND_DEG` | NaN | Review Run 4, **optional**: within this many degrees of the target the stall check is suspended (a turret parked just short of the target, still pushed by the P term, doesn't trip `STALE_NO_MOTION`). NaN = no exemption, the stall check applies everywhere; the turret still moves. A set value must be finite > 0 (else the turret never moves, `TURRET GUARD UNSET`). Keep it small: an encoder that freezes inside it isn't caught by the stall check. UNVERIFIED |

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
  init). See `Utils/README.md`.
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

## AnalogTurretEncoder (in `TurretHardware.java`)

> **ASSUMES ANALOG, UNVERIFIED.** The V2 encoder's sensor type isn't confirmed.

Implements `Utils/TurretControl.RawAngleSource`. It reads `voltage / getMaxVoltage() × 360`
as the raw encoder angle (0–360). It returns NaN if the max voltage is 0 or
invalid. The conversion is the static `voltsToDegrees(volts, maxVolts)`, which
is unit-tested.

**To swap sensors:** write another class that implements
`TurretControl.RawAngleSource`, then
change the one line in `TurretServos.init()` (in `TurretHardware.java`) that creates
`AnalogTurretEncoder`.

## Open assumptions for the V2 turret (all UNVERIFIED)
- The 3 servo names and the encoder name.
- Servo directions (must make + power = angle increasing).
- Encoder type (assumed analog) and `ENCODER_SIGN`.
- Software limits `MIN_DEG` / `MAX_DEG`.
- Home angle and position (`HOME_ANGLE_DEG = 0.0`, facing robot-forward).
- Gains `KP`, `KD`, `MAX_POWER`.
- Guard thresholds `RUNAWAY_*` and `STALL_*` (review Fix 3).
- Handoff tolerance (encoder degrees).

---

## V2 intake, transfer, sensors and gate (Stage E Part 2)

**File layout:** `TransferMotor`, `Gate` and `BallSensors` live in
`IntakeHardware.java` as static nested classes (merged with no behavior
change); import them as e.g. `org.firstinspires.ftc.teamcode.robot.IntakeHardware.Gate`.
`Intake.java` stays a separate, byte-for-byte copy of the old robot's file.

> **Status: compiles; NOT verified on hardware.** Used by `teleop/V2TeleOp`
> (Stage E Part 4), each part guarded so a missing one never blocks driving. The decisions (when to run, count, open the
> gate) live in `Utils/IntakeLogic.IntakeTransferController`; these classes only talk to
> hardware. See [`Utils/README.md`](../Utils/README.md).

All hardware names, directions, powers, positions and thresholds below are
**UNVERIFIED placeholders**. None of these classes use FTC Dashboard.

### Intake
**Copied byte-for-byte from the old robot** (`cmp` identical), so it behaves
exactly as before.
- **Hardware-map name:** `intake` (`DcMotor`). UNVERIFIED on V2.
- `init(HardwareMap)`: gets the motor, sets **power 0** (no motion), then
  RUN_WITHOUT_ENCODER. **Throws** if `intake` is missing.
- `on()` = +1.0, `idle()` = 0, `reverse()` = −1.0. They do nothing before `init()`.
- **Gotchas:** it can't set a motor direction (it uses the SDK default,
  FORWARD). If the V2 intake spins the wrong way, `Intake.java` needs a
  one-line change, with approval. The power values are fixed at ±1.0.

### TransferMotor (in `IntakeHardware.java`)
One motor that moves balls from the intake up to the magazine.

| Constant | Value | Meaning |
|---|---|---|
| `NAME` | `transfer` (`DcMotor`) | UNVERIFIED |
| `DIRECTION` | FORWARD | UNVERIFIED |
| `POWER` | **NaN** | Power for forward/reverse (0..1). **NaN = unset = the transfer always gets 0.** |

- `init(HardwareMap)`: gets the motor, sets the direction and
  RUN_WITHOUT_ENCODER, and sends **power 0**. **Throws** if the motor is missing.
  It forgets the previous OpMode's motor first (review Run 3, R12), so after a
  throw `setDir` / `stop` command nothing (tested in `SingletonInitResetTest`).
- `setDir(-1 | 0 | +1)`: sends `dir × POWER` (0 while `POWER` is NaN).
  `stop()` = `setDir(0)`. `getLastPower()`, `isPowerSet()`.
- `powerFor(dir, power)` is the pure helper, unit-tested in `TransferMotorTest`.

### BallSensors (in `IntakeHardware.java`)
Four **REV Color Sensor V3** (configure them as "REV Color Sensor V3"): two
(A, B) at the intake entry and two at the top of the magazine (Stage E1;
placement UNVERIFIED until built). Indexes `ENTRY_A = 0`, `ENTRY_B = 1`,
`TOP_A = 2`, `TOP_B = 3`; `NAMES[i]` gives the config name.

| Constant | Value | Meaning |
|---|---|---|
| `SENSOR1_NAME` | `intakeColorSensor` | Entry A; counts balls. UNVERIFIED (existing name) |
| `SENSOR1B_NAME` | `intakeColorSensor2` | Entry B. UNVERIFIED |
| `SENSOR2_NAME` | `magazineColorSensor` | Top A; detects empty. UNVERIFIED (existing name) |
| `SENSOR2B_NAME` | `magazineColorSensor2` | Top B. UNVERIFIED |
| `SENSOR1_THRESHOLD_IN`, `SENSOR2_THRESHOLD_IN` | **NaN** | "Ball present" when the **combined** distance ≤ threshold, inches. One threshold per position, shared by its A and B sensors. Pick with **Tune: V2 Ball Sensors** (`tuning/`). |
| `COMBINE_MODE` | `ANY` | How A and B are combined (`Utils/IntakeLogic.SensorPairCombiner`). ANY = either sees a ball; ALL = both must. Team default, UNVERIFIED |
| `IGNORE_INVALID` | `true` | A missing or dead sensor falls back to the other one at its position. UNVERIFIED |
| `GAIN` | **NaN** | NaN = `setGain` is never called (sensor default). The old robot used 2, **reference only**. |

- `init(HardwareMap)`: gets **each of the 4 sensors in its own try/catch**, so a
  missing sensor only makes **its** reading NaN and never disables the others.
  With `IGNORE_INVALID`, the other sensor at that position takes over; if both
  are missing, the controller shows `SENSOR_UNCONFIGURED`. It never throws for a
  missing sensor, and it moves nothing.
- `update()`: call once per loop. Reads **distance only** (inches), one I2C
  read per present sensor.
- `getDistanceIn(i)`: NaN if that sensor is missing. `isPresent(i)`, `getError(i)`.
- `getEntry()` / `getTop()`: that position's A and B combined with
  `COMBINE_MODE` / `IGNORE_INVALID`. The result's `distIn` goes to the
  controller's `sensor1DistIn` / `sensor2DistIn`.
- `readHsv(0..3, float[3])`: hue / saturation / value, for tuning.
- With only the two existing sensors configured (B sensors missing), the
  behavior is exactly as before Stage E1 (unit-tested in `SensorPairCombinerTest`).
- **SDK facts (from the SDK 12 source):** `getDistance()` always returns
  **0.25–6.0 in**, and **6.0** when it sees nothing. The SDK says accuracy
  depends on the surface and should be checked by experiment.

**I2C note (UNVERIFIED until wired):** every REV Color Sensor V3 has the same
fixed I2C address, so **each of the 4 sensors needs its own I2C bus (port)**;
two V3 on one bus won't work. The Control Hub has 4 I2C buses. The Pinpoint is
also I2C but has a different address, so it can share a bus with one color
sensor (check this when wiring). Each present sensor adds one I2C read per
loop: **measure the loop time on the robot with all 4 sensors** (`Loop (ms)` in
V2 TeleOp and in the tuning OpMode) before trusting the debounce times.

### Gate (in `IntakeHardware.java`)
One servo that blocks balls.

| Constant | Value | Meaning |
|---|---|---|
| `NAME` | `gate` (`Servo`) | UNVERIFIED |
| `OPEN_POS`, `CLOSED_POS` | **NaN** | Servo positions. **If either is NaN, nothing is ever sent.** |

- `init(HardwareMap)`: gets the servo and sends **no position command**
  (match rule G403). **Throws** if the servo is missing.
- `isConfigured()`: servo found **and** both positions set.
- `command(GateCommand)`: sends the position only when the command changes.
  The OpMode must not call it in TeleOp init or init_loop, so **the first gate
  command is sent on Start**.
- `getLastCommand()`: the last command actually sent (null if none).
- `positionFor(cmd, open, closed)` is the pure helper, unit-tested in `GateTest`.
- **Autonomous note (later stage):** under rule **R103.B** (as given by the
  team, not checked here), AUTO init may pre-position the gate. Nothing does
  that yet.

### Open assumptions (all UNVERIFIED)
- Names `intake`, `transfer`, `intakeColorSensor`, `intakeColorSensor2`,
  `magazineColorSensor`, `magazineColorSensor2`, `gate`.
- 4 sensors (two per position), their placement and I2C wiring.
- Intake direction (fixed by the copied file), transfer direction and `POWER`.
- Both position thresholds, the gain, `COMBINE_MODE` and `IGNORE_INVALID`.
- Gate `OPEN_POS` / `CLOSED_POS`.

---

## V2 shooter hardware (Stage F Part 2; all in `ShooterHardware.java`)

> **Status: compiles; pure helpers unit-tested (`ShooterHardwareTest`). NOT
> verified on hardware.** Used by `teleop/V2TeleOp` (Part 4) and `tuning/V2ShooterDataCollection` (Part 3).
> Control decisions live in `Utils/ShooterLogic`; these wrappers only send and
> read. No FTC Dashboard. A missing config never throws.

Import as e.g. `org.firstinspires.ftc.teamcode.robot.ShooterHardware.Flywheel`.
Team facts (UNVERIFIED until built): 2 flywheel motors **with encoders**, a hood
servo that moves over the gear-contact range.

### Flywheel (in `ShooterHardware.java`)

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

### Hood (in `ShooterHardware.java`)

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
  `Utils/ShooterLogic.HoodSelector`) and sends only when the position changes.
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

## Wedge (V2 flower wedge, Stage H; `Wedge.java`)

> **Compiles; NOT verified on hardware.** Logic in `Utils/WedgeLogic` (unit-tested).

Two servos facing each other, driven in opposite directions, with two positions
(UP and DOWN). Toggled by a driver button in both INTAKE and SHOOT
(`teleop/V2TeleOp`). **Treated as LINKED** (both servos move one part) until the
mech team says otherwise.

| Constant | Value | Notes |
|---|---|---|
| `LEFT_NAME`, `RIGHT_NAME` | `wedgeLeft`, `wedgeRight` (`Servo`) | UNVERIFIED placeholders |
| `LEFT_DIRECTION`, `RIGHT_DIRECTION` | FORWARD, REVERSE | Mirrored. UNVERIFIED |
| `LEFT_UP`, `LEFT_DOWN`, `RIGHT_UP`, `RIGHT_DOWN` | **NaN** | Logical positions 0–1 (after the direction). **Any NaN for a state = nothing sent for that state.** Find them with **Tune: V2 Wedge**. |
| `FIRST_PRESS_STATE` | `DOWN` (deployed) | The first press after Start goes here. UNVERIFIED: assumes the wedge starts raised to fit R102. |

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

**Servo count (R503):** turret 3 CRServos + gate 1 + hood 1 + wedge 2 = **7 of 8**.

### Open assumptions (all UNVERIFIED)
- Names, directions, all four positions and `FIRST_PRESS_STATE`.
- That the two servos are linked. If they are independent, the tuning OpMode
  should move each one on its own; the TeleOp wiring stays the same.
