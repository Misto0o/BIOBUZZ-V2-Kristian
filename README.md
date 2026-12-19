# BIOBUZZ V2 — FTC Team 6183

Robot code for FTC Team 6183's **V2 robot** in the **BIOBUZZ (2026–2027)** season.

- Built on the [Pedro Pathing](https://pedropathing.com) Quickstart.
- FTC SDK **12.0.0**, Pedro Pathing **3.0.2** (`revhub`) with `tuning` **1.0.3**,
  FTC Dashboard **0.6.0**.
- The drivetrain is **robot-centric** (no field-centric driving). Field-centric exists only as a
  comparison test, **Tune: V2 Field Centric** (`tuning/`, TUNING ONLY, not in V2TeleOp).

> The FTC SDK's own README (setup, release notes) is kept in
> [`SDK_README.md`](SDK_README.md).

New to the code? Read this page, then the README in each folder below.

**Build day:** [`BUILD_DAY_CHECKLIST.md`](BUILD_DAY_CHECKLIST.md) lists every
UNVERIFIED value, placeholder and hardware-config name in the code (24 names since
the turret went from 3 to 2 servos,
including the digital ball sensors `entryBeam` / `exitSensor1..4`, `prism` for
the status LEDs and `Webcam 1` for the ThriftyCam),
in a safe bring-up order (config → no-movement checks → low-power motion →
tuning), pointing to the tool for each item (Stage J bring-up tools in `tuning/`), with the match-rule checks (G403, R503, R704, G407) and the open
Dashboard question for the FTA.
Rules for working on the code (for people and AI assistants) are in
[`CLAUDE.md`](CLAUDE.md).

## Folder map

All team code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

| Folder | What's in it |
|---|---|
| [`teleop/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/README.md) | Driver-controlled OpModes: `V2TeleOp` (drive, odometry, V2 turret, intake path, shooter and flower wedge wiring) and `V2DriveOnly` ("V2 Drive Only": drivetrain only, scaled to 0.3, for the first drive test). |
| [`robot/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/README.md) | Robot subsystems: `Drivetrain`, `Pinpoint` (odometry), `Turret` (old-robot scaffolding), `TurretHardware` (V2 turret hardware: `TurretServos` + `AnalogTurretEncoder`, unverified), `Intake` (copied from the old robot), `IntakeHardware` (V2 intake-path hardware: `TransferMotor`, `BallSensors` (digital entry beam + exit sensors), `Gate`, unverified), `ShooterHardware` (V2 shooter hardware: `Flywheel`, `Hood`, unverified), `Wedge` (V2 flower wedge: 2 mirrored servos, unverified), `PrismLeds` (status LEDs on the goBILDA Prism, I2C, optional, unverified). |
| [`Vision/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Vision/README.md) | `Limelight` camera / AprilTag code, and `ThriftyCam` (monochrome UVC webcam: POLLEN found by brightness, all thresholds NaN, live view off, not wired in). |
| [`Utils/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/README.md) | Pure-logic helpers (no hardware imports), consolidated into 8 files with the classes as nested static classes (same names): `TurretLogic.java` (`TurretAiming`: `TurretAim`, `HiveTargets`, `TurretTargetSelector`; `TurretControl`: `TurretEncoderTracker`, `TurretController`, `TurretLoop`, `RawAngleSource`, `PowerOutput`, guard; `TurretTuning`: limit guard, jog ramp, runaway / stall cutoff, direction tests), `IntakeLogic.java` (`BallCounter` (digital ball count), `BallPassCounter`, `GateLogic`, `IntakeTransferController`, `SensorPairCombiner`, and `WedgeLogic` (V2 flower wedge toggle and positions)), `ShooterLogic.java` (`DistanceTable`, `ShotTables`, `FlywheelController`, `HoodSelector`, `cycleStep`, `ShotLog` (tuning shot log), `ThresholdCapture` (sensor threshold helper), and the legacy `Interpolator` lookup table), `ShooterTables.java` (legacy `ShooterTables`, empty, old-robot scaffolding; its own file again so V2 points can be added), `DriveLogic.java` (`DriftFilter` (Pinpoint drift Kalman filter and drift-logger statistics, all NaN, not wired in), `MovingShot` (shoot-on-the-move aiming logic, default off, not wired in), `FieldCentricMath` (field-centric stick rotation for the tuning test only)), `RobotLogic.java` (`RobotMode`, `LedStatus` (status-LED priority, anti-flicker and rate limit), `BringUpLogic` (bring-up tool logic)), `FloorVision.java` (floor camera logic: blob filters, nearest POLLEN, xError, distance from radius, pixel-to-floor; calibration NaN) and `Aliance.java` (`Aliance` enum; its own file because `Vision/Limelight.java` imports it). |
| [`tuning/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/README.md) | **TUNING ONLY** OpModes: `V2BallSensorTuning` ("Tune: V2 Ball Sensors"), `V2ExitSensorSetup` ("Tune: V2 Exit Sensor Setup", one-time Brushland I2C setup, writes only on a button press), `V2ShooterDataCollection` ("Tune: V2 Shooter Data"), `V2TurretTuning` ("Tune: V2 Turret"), `V2WedgeTuning` ("Tune: V2 Wedge"), and the bring-up tools `V2ConfigCheck`, `V2PinpointCheck`, `V2DriveTest`, `V2MechanismTest` (Stage J), `V2DriftLogger` ("Tune: V2 Drift Logger", read-only), `V2CameraTuning` ("Tune: V2 Camera", ThriftyCam only, live view on), `V2LedTuning` ("Tune: V2 LEDs", Prism only, no Dashboard), `V2FieldCentricTest` ("Tune: V2 Field Centric", drivetrain only, field vs robot-centric comparison, no Dashboard) and `V2LowerMechTest` ("Tune: V2 Lower Mechanisms", DELETABLE, intake / transfer / wedge only, no Dashboard). The only V2 code that uses FTC Dashboard. |
| [`Prism/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Prism/README.md) | **Vendor code, unchanged:** goBILDA Prism I2C driver (`GoBildaPrismDriver`, `PrismAnimations`, `Color`, `Direction`), MIT license (Base 10 Assets, LLC). |
| `pedro/` | Pedro Pathing setup from the Quickstart: `Constants` (stub), `Tuning` (empty placeholder), and `procedures/` tuner building blocks. Not team-written; no README here. |

Other folders you might see:
- `FtcRobotController/` — the FTC SDK app module. Don't edit it.
- `TeamCode/src/main/java/.../teamcode/readme.md` — the SDK's generic TeamCode
  readme (out of date for this project, kept for reference).

Package names are case-sensitive: `teleop`, `robot`, `Vision`, `Utils`, `tuning`, `pedro`.

## How to build

**Android Studio (normal way):** open this folder as a project, wait for Gradle
sync, then use **Build › Make Project**, or press Run with the Control Hub /
Robot Controller phone connected to deploy.

**Command line (quick compile check):**

```sh
./gradlew :TeamCode:compileDebugJavaWithJavac
```

If you get `JAVA_HOME is not set`, point it at the JDK bundled with Android
Studio, e.g. in Git Bash:

```sh
JAVA_HOME="/c/Program Files/Android/Android Studio/jbr" ./gradlew :TeamCode:compileDebugJavaWithJavac
```

A successful compile only means the code builds. It does **not** mean it works
on the robot.

**Unit tests (run on your PC, no robot needed):**

```sh
./gradlew :TeamCode:testDebugUnitTest
```

Tests live in `TeamCode/src/test/java/...` and use JUnit 4
(`testImplementation 'junit:junit:4.13.2'` in `TeamCode/build.gradle`). Mostly
pure-logic classes (no hardware imports) are tested, for example
`Utils/TurretLogic.TurretAiming.TurretAim`. A few tests read source text instead (an OpMode
can't run on a PC): `HardwareNamesSyncTest`, `FlywheelEncoderCheckSignTest`,
`BallSensorTuningGainTest`, `teleop/V2DriveOnlySourceTest` (V2DriveOnly: no Dashboard, no
Pinpoint / Turret / Intake), `Vision/ThriftyCamSourceTest` (no Dashboard in ThriftyCam, live view and thresholds default off / NaN, not in V2TeleOp, camera tuning is camera-only), `robot/PrismLedsSourceTest` (no Dashboard in PrismLeds, sends only on change, TeleOp LED calls guarded), `tuning/FieldCentricAndLowerMechSourceTest` (the two new tuning tests: no Dashboard, field-centric only uses `Drivetrain.drive`, lower-mech touches only intake / transfer / wedge, nothing moves in init), and **`MatchRuleSourceTest`** (review Run 3: no FTC
Dashboard code in `teleop/`, no `com.qualcomm` / `android` code in `Utils/`).
`robot/SingletonInitResetTest` drives two hardware wrappers with fake devices.
Passing tests don't prove anything about the robot either.

## Current status / not yet done

Nothing in this repo has been tested on the V2 robot yet.

- **Ball-count rework (logic unit-tested, hardware compiles, NOT verified on the
  robot).** The four REV Color Sensor V3 are **removed** (team design change).
  Counting is `Utils/IntakeLogic.BallCounter`: a **Pololu Digital Distance Sensor
  v2, 5 cm** (`entryBeam`, Digital Device, **pin low = detected**) counts balls in
  (+1; −1 when a ball goes back out while the intake reverses), and **1 to 4
  Brushland Color Rangefinders** (`exitSensor1..4`, Digital Devices, Pin 0 = ball)
  count balls leaving (−1, only in SHOOT with the gate open; two sensors seeing
  one ball = one). Clamped 0..4 (G407), drift fix, entry-stuck fault (LED FAULT),
  missing entry beam = count **unavailable** (not zero). **No I2C in the loop**:
  the Brushland sensors are set up once over I2C with **Tune: V2 Exit Sensor
  Setup**, then read as digital channels. All times are NaN until tuned with
  **Tune: V2 Ball Sensors**. The Pololu cable is JST SH, the hub is JST PH: an
  adapter is needed. Open item: V2 TeleOp does not turn on hub bulk caching, so
  each digital read is its own hub command (see `BUILD_DAY_CHECKLIST.md`).

- **V2 Drive Only exists** (`teleop/V2DriveOnly`, shown as "V2 Drive Only", group V2):
  starts only `robot/Drivetrain`, robot-centric drive from gamepad 1 with every stick
  input scaled by `FIRST_TEST_SCALE = 0.3` (a UI choice for first tests, not a robot
  value). Compiles; source-text test only; **not run on the robot.** See
  `BUILD_DAY_CHECKLIST.md` B.1.
- **V2 TeleOp exists** (`teleop/V2TeleOp`, shown as "V2 TeleOp"): drive,
  odometry, and the V2 turret (Stage D: hold Cross in init to home, Left
  bumper toggles the up CELL). Untested on the robot. **The turret can't move
  yet** because its placeholders are unset; telemetry shows the status. If the
  turret hardware is missing, it shows `TURRET: not configured` and still
  drives. **Intake / transfer / gate are wired in (Stage E Part 4)**: Right
  trigger = manual intake, Left trigger = intake reverse, Circle = transfer
  reverse, Square = feed, Triangle = reset ball count. With today's
  placeholders only the **intake** can move, and only while a trigger is held.
  **The shooter is wired in (Stage F Part 4):** SHOOT spins the flywheel, and
  the gate / transfer wait for flywheel READY (rumble on READY). With today's
  placeholders the flywheel and hood can't move, so SHOOT doesn't feed yet.
  No Autonomous yet.
- **Pedro is not configured.** `pedro/Constants.create()` returns `null`, and
  `pedro/Tuning` is an empty placeholder.
- **Turret and ShooterTables are old-robot scaffolding** awaiting a V2 rewrite.
  `ShooterTables` has no data points, so `Turret.distanceToVelocity()` and
  `Turret.distanceToPosition()` throw an exception until points are added.
- **V2 turret: logic unit-tested, hardware class compiles, NOTHING verified on
  the robot.**
  - Logic (`Utils/TurretLogic.java`: `TurretAiming` and `TurretControl`, as nested
    classes): `TurretAim` (aiming math, Stage A), `HiveTargets` (which
    CELL is up, Stage B), `TurretEncoderTracker` + `TurretController` (turn
    counting with homing, PD with limits, AUTO → TeleOp handoff, Stage C Part 1),
    `TurretLoop` (one control loop, Stage C Part 2), and `TurretTargetSelector`
    (target + status, Stage D).
  - Hardware (`robot/TurretHardware.java`, as nested classes): `TurretServos`
    (2 Axon servos in continuous-rotation mode + encoder; was 3, the super servos
    did not arrive, 12/2026; `turretServoC` removed) and
    `AnalogTurretEncoder` (**assumes** an analog encoder). Used by `V2TeleOp`.
    It can't move the turret yet on purpose: the limits are NaN and the
    gains are 0.
  - **Runaway / stale guard (review Fix 3), logic unit-tested, NOT verified on
    the robot:** inside `TurretLoop`, power 0 and a latched status
    (`RUNAWAY_*`, `STALE_*`) on motion against the power, a growing error, power
    with no motion (stale / unplugged encoder) or an invalid reading; cleared only
    by re-homing (restart the OpMode, hold Cross in init). Its five thresholds in
    `TurretServos` (`RUNAWAY_*`, `STALL_*`) are NaN, and **while any is NaN the
    V2TeleOp turret never moves** (`TURRET GUARD UNSET`). New
    `TurretTuning.StallDetector` ("power but no motion").
  - Tuning (Stage G): **Tune: V2 Turret** (`tuning/V2TurretTuning`, logic in
    `Utils/TurretLogic.TurretTuning`) homes by holding Cross, records the limits by hand,
    checks the ratio, encoder sign and servo directions (all-servo and
    per-servo tests), jogs, and tunes the PD gains with the real
    `TurretController`, then prints lines to paste into `TurretServos`. JOG and
    GAINS output 0 until the direction test passes, and have a runaway cutoff.
    Every setting starts at NaN. Logic unit-tested; compiles; **NOT verified on
    hardware.** It copies the wiring in `TurretServos.init()`, so keep the two in
    sync. Safety rules are in `tuning/README.md`.
  - Unknown: servo and encoder hardware names (placeholders), servo directions,
    encoder type and direction, turret limits, home angle, gains, handoff
    tolerance, the pivot offset, the 4 CELL target coordinates, and each
    alliance's starting up CELL.
- **V2 shooter: logic only (Stage F Part 1), unit-tested, NOT verified on the
  robot.** Wired into `V2TeleOp` (Stage F Part 4) and the shooter tuning OpMode. `Utils/ShooterLogic.java`: distance
  tables (lookups never throw), bang-bang flywheel control with a ready
  detector and status, hood selector. All tolerances, timings and hood limits
  are NaN, and the V2 shot tables are **empty**, so the flywheel would stay off
  (`TABLE_EMPTY`). The old `ShooterTables` / `Turret` are unchanged and unused by V2.
  - Fallback speed for an unknown distance (Stage F Part 2): `fallbackTps`, NaN = off.
  - Hardware (Stage F Part 2), compiles, NOT verified: `robot/ShooterHardware.java`
    (nested classes): `Flywheel` (2 motors, FLOAT, power 0 in init, both
    encoder readings go to the controller) and `Hood` (limits NaN, so it sends nothing).
  - **Two-encoder safety (review Fix 2), unit-tested, NOT verified on the robot:**
    bang-bang on the **faster** encoder (a dead or stuck-low encoder can't cause
    overspeed), READY needs **both** in tolerance, power 0 on `OVERSPEED`
    (`FLYWHEEL_MAX_TPS`) and `ENCODER_MISMATCH` (`Flywheel.MISMATCH_TPS`; since
    review Run 4 the power cut needs the mismatch to last `MISMATCH_HOLD_SEC`,
    NaN = never cut, never READY). Review Run 4 spin-up check: power 1 with
    neither encoder above `MIN_SPINUP_TPS` for `SPINUP_TIMEOUT_SEC` = power 0,
    `ENCODER_DEAD`, latched until SHOOT is left (both encoders dead).
    **`FLYWHEEL_MAX_TPS`, `MIN_SPINUP_TPS` or `SPINUP_TIMEOUT_SEC` NaN = the
    flywheel refuses to run; `MISMATCH_TPS` NaN = it runs but is never READY.**
    All are NaN today.
    Used by `V2TeleOp` and the tuning OpMode.
  - TeleOp (Stage F Part 4): the flywheel runs only in SHOOT; **the gate and
    transfer wait for flywheel READY** when the flywheel is configured. With
    today's empty tables and NaN settings it never becomes READY, so SHOOT
    doesn't feed yet. One rumble on READY; telemetry for status, speeds, target
    and hood. A missing shooter never blocks driving.
  - Stage F5: **Cross (hold) = fire override** in SHOOT (logic in
    `IntakeLogic`, tested); `FEED_WITHOUT_SHOOTER` (true, UNVERIFIED) decides
    whether SHOOT feeds when the shooter motors are missing; the loop runs
    through `ShooterLogic.cycleStep`, which the full-cycle unit test
    (`ShooterCycleTest`) also drives; TeleOp and the tuning OpMode share one
    distance helper, pivot offset (`TurretServos`) and targets (`HiveTargets.createV2()`).
  - Tuning (Stage F Part 3): **Tune: V2 Shooter Data** (`tuning/`) collects
    distance → speed / hood points (tape distance, or the shared odometry distance), prints lines to
    paste into `ShotTables` and saves them to `/sdcard/FIRST/v2_shot_points.txt`.
    Compiles; NOT verified on hardware. The hood needs `Hood.MIN_POS` / `MAX_POS` first.
- **Shoot on the move: logic only, unit-tested, NOT wired into any OpMode, NOT
  verified on the robot.** `Utils/DriveLogic.java` (`MovingShot`): virtual aim point and
  effective distance from pose, velocity, latency and a travel-time table, with a
  status for every fallback. The switch is off and every setting is NaN, so it
  can only return the normal static aim.
- **Pinpoint drift filter: logic only, unit-tested, NOT wired in, NOT verified
  on the robot.** `Utils/DriveLogic.java` (`DriftFilter`): a per-axis Kalman filter that
  estimates Pinpoint drift from vision positions. Every production value is NaN,
  so it passes the Pinpoint value through. **Tune: V2 Drift Logger** (`tuning/`,
  no actuator commands) measures its Q and R on a still robot; Q is corrected for
  the 1 s window averaging (review Fix 1, the team's own correction). `REVIEW_REPORT.md`
  has the code review and the open decisions from this run.
- **Review Run 4 (unit-tested, NOT verified on the robot):** flywheel spin-up
  check (`ENCODER_DEAD`) and mismatch hold (above); optional turret
  `TurretServos.SETTLED_DEADBAND_DEG` (NaN = off): near the target the stall
  check is suspended; the entry sensor **counts balls in SHOOT too**, the count
  is kept across manual mode switches and reset only by `EMPTIED` / Triangle;
  the turret tuning paste lines print `// KD: not tuned, leave the current value`
  instead of a NaN gain. New settings and their order: `BUILD_DAY_CHECKLIST.md`
  C.1 / C.3; details in `REVIEW_REPORT.md` ("Run 4").
- **Review Run 3 (hardening, unit-tested, NOT verified on the robot):** intake
  reverse counts balls **down** instead of resetting the count, transfer reverse
  never changes it, and Triangle shows a `count reset ... G407` warning; the
  SHOOT empty check only starts after the top sensors have seen a ball; stale
  ball-counter debounce timers are cleared; `TurretAim.chooseReachable` handles
  any travel range and returns NaN for non-finite input; see `REVIEW_REPORT.md`.
- **V2 intake / transfer / gate: logic only (Stage E Part 1), unit-tested, NOT
  verified on the robot.** `Utils/IntakeLogic.java` (nested classes
  `BallPassCounter`, `GateLogic`, `IntakeTransferController`, and since Stage E1
  `SensorPairCombiner`). All sensor thresholds and debounce times are NaN
  (unset) until measured.
  - Hardware (Stage E Part 2), compiles, NOT verified: `robot/Intake` (copied
    unchanged) and `robot/IntakeHardware.java` (nested classes): `TransferMotor`
    (`POWER` NaN, so it can't run), `BallSensors`
    (since the ball-count rework: digital entry beam + 1 to 4 exit sensors, each
    optional, see above), `Gate` (Axon positional servo; `CLOSED_POS` = 0.0 per the
    team, servos zeroed 12/16; `OPEN_POS` NaN, so it never opens). Used by `V2TeleOp`, each part optional.
  - **Gate / transfer sequence + interlock (12/2026, mechanical team: the gate can't
    hold 4 balls against two motors), logic unit-tested, NOT verified on the robot.**
    INTAKE: intake full, transfer at the LOW `TransferMotor.INTAKE_TRANSFER_POWER`
    (NaN = stopped, the old behavior), gate closed. SHOOT: when the fire condition is
    true (fire button + flywheel READY, or the fire override) the gate opens and the
    transfer goes FULL in the same loop, intake full; when it ends, gate closed and
    transfer LOW in the same loop. One interlock in `IntakeTransferController`: the
    transfer is never above LOW unless the gate is commanded open in that loop;
    `TransferMotor` / `Gate` accept only the controller's output. **With `OPEN_POS`
    NaN firing is blocked.** Tune with **Tune: V2 Mechanism Test**, SEQUENCE: first
    the gate open position, then `INTAKE_TRANSFER_POWER`.
  - Tuning (Stage E Part 3, reworked for the digital sensors): **Tune: V2 Ball
    Sensors** (`tuning/`) shows the pin states, the count and its events.
    Compiles; NOT verified on hardware.
- **V2 flower wedge (Stage H): logic unit-tested, hardware compiles, NOT
  verified on the robot.** `Utils/IntakeLogic.WedgeLogic` has the toggle, the state (UP / DOWN /
  UNKNOWN) and a position per servo. `robot/Wedge` has the 2 mirrored servos,
  `wedgeLeft` / `wedgeRight` (names UNVERIFIED, no command in init). In `V2TeleOp`,
  **Dpad right** toggles it in both modes. Nothing is sent until the first press,
  which goes to `FIRST_PRESS_STATE` (DOWN = deployed, UNVERIFIED). All four
  positions are NaN, so telemetry shows `WEDGE POSITIONS UNSET`. Tuning: **Tune:
  V2 Wedge** (`tuning/`), with the servos treated as linked. There is no feedback:
  the state is assumed from the last command, and an Autonomous that deploys the
  wedge must hand its state to TeleOp (Autonomous stage). Servo count: **6 of 8** (R503: turret 2, gate, hood, wedge 2).
- **ThriftyCam (POLLEN by brightness): compiles, logic unit-tested, NOT verified
  on the robot, NOT wired into any match OpMode.** `Vision/ThriftyCam` uses the
  SDK 12.0.0 `ColorBlobLocatorProcessor` on the Y (brightness) channel, because the
  camera is **monochrome** and can't see colour. The assumption that yellow POLLEN
  is much brighter than red / blue NECTAR is **UNVERIFIED** (infrared, glossy
  highlights). Config name `Webcam 1` (UNVERIFIED, not in Config Check's 22).
  Every production threshold is NaN, so it detects nothing until tuned; live view
  defaults to off (R704.D). Noise filters after area and circularity: **size by row**
  (radius = a + b·y, calibrated with 4-5 ball positions in Tune: V2 Camera, NaN = off)
  and **persistence** (N of M frames, NaN = off). Pure logic in `Utils/FloorVision`; tuning with
  **Tune: V2 Camera** (raw vs filtered counts, reject reasons). Details and risks: `Vision/README.md`.
- **Status LEDs (goBILDA Prism): compiles, unit-tested, NOT verified on the robot.**
  Vendor driver copied unchanged into `Prism/` (MIT, from goBILDA's `Add-Prism` branch).
  `Utils/RobotLogic.LedStatus` picks the state (fault > override > ready > SHOOT > FULL > INTAKE
  fill count/4 > not-configured > idle in alliance colour), with anti-flicker, a 0.25 s rate
  limit and a 1 Hz slow blink (R202.J). `robot/PrismLeds` (`prism`, 24 LEDs, both UNVERIFIED)
  sends only on change and never throws. **V2TeleOp** updates it in init and loop from
  existing signals; with no Prism it behaves as before. Tuning: **Tune: V2 LEDs**.
- **Two tuning-only test OpModes (compile; NOT run on the robot; not in V2TeleOp):**
  **Tune: V2 Field Centric** (`tuning/V2FieldCentricTest`) rotates the sticks by −heading
  (`Utils/DriveLogic.FieldCentricMath`, unit-tested) and calls the existing robot-centric
  `Drivetrain.drive()`; heading from the Pinpoint, else the Control Hub IMU (orientation unset =
  field-centric refuses to run); Triangle zeroes the heading (offset only), Cross toggles
  field / robot, scale 0.3. **Tune: V2 Lower Mechanisms** (`tuning/V2LowerMechTest`, DELETABLE):
  hold-to-run intake / transfer at a 0.3 cap (UNVERIFIED), wedge stepped 0.01 per press from a
  hand-typed start position (NaN = locked). See `tuning/README.md` and `BUILD_DAY_CHECKLIST.md` B.1b / B.2.
- **Old-robot constants are unverified on V2:** Pinpoint pod offsets and encoder
  directions, Drivetrain motor directions, and Limelight camera/AprilTag
  constants all come from the previous robot.
- Hardware-map names in the code (`fl`, `pinpoint`, `limelight`, …) are the old
  robot's names. The V2 robot configuration must use the same names, or the
  code must be changed.
