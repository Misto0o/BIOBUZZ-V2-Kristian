> **OLD REFERENCE, written before the 12/2026 cleanup. Where it disagrees with [README.md](README.md) or the code, they win.**
> Moved: `IntakeLogic` -> `Utils/Automation`; `TransferMotor` -> `robot/Transfer`; `Gate` -> `robot/Gate`; `Wedge` -> `robot/FlowerWedge`;
> `BallSensors` -> `Utils/DistanceSensor` + `Utils/BrushlandColorSensor`; `TurretSystem` -> `robot/V2Turret` (`TurretTuning` -> `tuning/TurretTools`); `robot/Leds` -> `Utils/Leds`;
> `Interpolator` -> `Utils/ShooterTables`. Deleted: `MovingShot`, the drift filter, `ThresholdCapture`, Full Robot Test, Mechanism Test,
> Lower Mechanisms, Wedge tuning. Deleted code is in git history (commit 849095c).

# tuning/ — technical details

> **New here? Read [README.md](README.md) first.** It explains this folder in plain English.
> This file is the full engineering reference: every constant, status, rule and open assumption.

> **TUNING ONLY.** OpModes for measuring and tuning values on the robot. They
> are not match code. This is the **only** place new V2 code uses FTC
> Dashboard (robot classes and match OpModes use plain telemetry).

> **Old file names in on-screen paste hints (Run 2).** Some printed hints still name the old files:
> "Paste into robot/IntakeHardware.java" / "robot/ShooterHardware.java" (**Tune: V2 Mechanism Test**),
> "// robot/TurretHardware.java, TurretServos:" and "// Utils/TurretLogic.java, TurretControl..."
> (**Tune: V2 Turret**), "// robot/Wedge.java:" (**Tune: V2 Wedge**). Since the Run 2 consolidation those
> classes are in `robot/Intake.java` (`IntakeHardware`, `Wedge`), `robot/Shooter.java` (`ShooterHardware`)
> and `robot/TurretSystem.java` (`TurretHardware`, `TurretLogic`). The constant names are unchanged. The
> printed text was left as it is because Run 2 changed no behavior; update it in a later change.

| OpMode (Driver Station name) | Class | Status |
|---|---|---|
| **Tune: V2 Ball Sensors** (group `Tuning`) | `V2BallSensorTuning` | Digital entry beam + exit sensors, live count and events (ball-count rework). Moves nothing. Compiles; source-text tested; **NOT verified on hardware.** |
| **Tune: V2 Exit Sensor Setup** (group `Tuning`) | `V2ExitSensorSetup` | One-time I2C setup of the Brushland exit sensors (writes only on a button press). Sensors only. Compiles; source-text tested; **NOT verified on hardware.** |
| **Tune: V2 Shooter Data** (group `Tuning`) | `V2ShooterDataCollection` | Compiles; **NOT verified on hardware.** |
| **Tune: V2 Turret** (group `Tuning`) | `V2TurretTuning` | Compiles; logic unit-tested; **NOT verified on hardware.** |
| **Tune: V2 Wedge** (group `Tuning`) | `V2WedgeTuning` | Compiles; logic unit-tested; **NOT verified on hardware.** |
| **Tune: V2 Config Check** (group `Tuning`) | `V2ConfigCheck` | Bring-up (Stage J). Compiles; **NOT verified on hardware.** No Dashboard. |
| **Tune: V2 Pinpoint Check** (group `Tuning`) | `V2PinpointCheck` | Bring-up (Stage J). Compiles; logic unit-tested; **NOT verified on hardware.** |
| **Tune: V2 Drive Test** (group `Tuning`) | `V2DriveTest` | Bring-up (Stage J). Compiles; logic unit-tested; **NOT verified on hardware.** |
| **Tune: V2 Mechanism Test** (group `Tuning`) | `V2MechanismTest` | Bring-up (Stage J), plus the **SEQUENCE** mode (12/2026) for the gate open position and `INTAKE_TRANSFER_POWER`. Compiles; logic unit-tested; **NOT verified on hardware.** |
| **Tune: V2 Drift Logger** (group `Tuning`) | `V2DriftLogger` | Review run, Stream 2. Read-only (no actuator). Compiles; statistics unit-tested; **NOT verified on hardware.** |
| **Tune: V2 LEDs** (group `Tuning`) | `V2LedTuning` | Prism status LEDs: every state, brightness, send results, 1-minute loop-time test. LEDs only, no Dashboard. Compiles; source-text tested; **NOT verified on hardware.** |
| **Tune: V2 Camera** (group `Tuning`) | `V2CameraTuning` | ThriftyCam POLLEN-by-brightness tuning. Camera only, no actuator. Compiles; source-text tested; **NOT verified on hardware.** |
| **Tune: V2 Field Centric** (group `Tuning`) | `V2FieldCentricTest` | Field-centric vs robot-centric drive comparison. Drivetrain only (+ Pinpoint or IMU heading), no Dashboard, NOT wired into V2TeleOp. Compiles; rotation math unit-tested (`Utils/DriveLogic.FieldCentricMath`), source-text tested; **NOT verified on hardware.** |
| **Tune: V2 Lower Mechanisms** (group `Tuning`) | `V2LowerMechTest` | **DELETABLE.** Intake, transfer and the two wedge servos only: hold-to-run motors at a low cap, wedge stepped. No Dashboard. Compiles; source-text tested; **NOT verified on hardware.** |
| **Tune: V2 Full Robot Test** (group `Tuning`) | `V2FullRobotTest` | Drive + intake + transfer + gate + wedge together, no flywheels. Gamepad 1: sticks = drive (full speed, no limiter), Triangle = intake on (latched), Circle = kill (IDLE), Square = SHOOT with a fake rev (`FAKE_REV_SECONDS` 2.0, REVVING then READY), hold Square in READY = fire, Dpad up / down = wedge DOWN / UP. Real `IntakeTransferController` with `requireShooterReady` = true: `shooterReady` = fake rev done, `feed` = Square held in READY (no fire override), so gate open + transfer FULL only by the real rule. Button state machine = nested pure `ShootTestLogic` (unit-tested). Wrappers only, no Dashboard; full table in `README.md`. Compiles; source-text and unit tested; **NOT verified on hardware.** |

---

## V2BallSensorTuning ("Tune: V2 Ball Sensors")

> **TUNING ONLY.** Compiles; source-text tested (`BallSensorsTest`,
> `BallSensorTuningGainTest`); **NOT verified on hardware.** Uses FTC Dashboard.

Reworked for the **digital** ball sensors (ball-count rework; the four REV Color
Sensor V3 and their gain / distance thresholds are gone). Use it to set the
`BallSensors` counting times and to check `EXIT_ACTIVE_LOW` and
`EXIT_PIN0_CHANNEL` (see [`robot/DETAILS.md`](../robot/DETAILS.md)).

**Moves nothing.** It uses only the robot's `BallSensors` wrapper (same names,
polarity and INPUT mode as V2 TeleOp): no motor, no servo, no drivetrain.
Digital reads only (no I2C). Readings start during init.

**Shown live:**
- Entry beam `entryBeam`: pin HIGH / LOW and BLOCKED / clear (**pin low =
  detected**, Pololu 5 cm), and its port.
- Each exit sensor `exitSensor1..4`: pin level, BALL / no ball, and its channel
  compared with `EXIT_PIN0_CHANNEL` ("not fitted / missing" if absent).
- The count (`BallCounter`, same rules as V2 TeleOp) or **UNAVAILABLE** with the
  reason, the stuck flag, and the events: entries +1, reverse −1, entries
  ignored because full (G407), exits −1, merged double-sensor exits, exits
  ignored with exit counting off, drift fixes. Also the loop time.

The six times (`ENTRY_DEBOUNCE_SEC`, `ENTRY_MIN_CLEAR_SEC`, `ENTRY_STUCK_SEC`,
`EXIT_DEBOUNCE_SEC`, `EXIT_MERGE_WINDOW_SEC`, `DRIFT_FIX_SEC`) are **Dashboard
fields that start from the `BallSensors` constants** (NaN today, so nothing
counts until you set them). Changing one restarts the count. Copy the values
that work into `BallSensors`.

### Controls (gamepad 1)

| Control | Action |
|---|---|
| Triangle | Reset the count to 0 (same button as V2 TeleOp) |
| Right bumper | Toggle "exit counting on" (stands in for SHOOT with the gate open) |
| Hold Left trigger | "Intake reversing": a ball out through the entry counts −1 |
| Options | Clear the event counters |

### How to use
1. Configure `entryBeam` and the fitted `exitSensorN` as **Digital Device**s
   (exit sensors already set up with **Tune: V2 Exit Sensor Setup**).
2. Hand in front of the entry beam: it must read **LOW = BLOCKED** within about
   5 cm and HIGH = clear beyond.
3. Ball at each exit sensor: it must read **BALL**. If the pin never changes,
   that name is probably on the Pin 1 channel: move it to the other channel of
   the port, then record the working parity in `BallSensors.EXIT_PIN0_CHANNEL`.
   If it reads BALL with **no** ball and "no ball" with one, flip
   `BallSensors.EXIT_ACTIVE_LOW`.
4. Set the times on Dashboard, pass real balls by hand (and with the intake,
   from another OpMode) and watch the events: one +1 per ball, one −1 per ball
   leaving with exit counting on, merged > 0 when two sensors see one ball.
5. Copy the times into `BallSensors` (**UNVERIFIED** until checked in matches).

---

## V2ExitSensorSetup ("Tune: V2 Exit Sensor Setup")

> **TUNING ONLY.** Compiles; source-text tested (`BallSensorsTest`); **NOT
> verified on hardware.** Uses a Dashboard `@Config` field only.

One-time setup of the **Brushland Labs Color Rangefinder** exit sensors over
I2C. Contains the team-provided `ColorRangefinder` helper as a package-private
class in the same file (credit comment and the docs link
https://docs.brushlandlabs.com kept). No drivetrain, no mechanisms.

**It never writes on its own.** It writes only when you press **Cross**, and then
prints exactly what was written (register and bytes). It shows each sensor's
**own distance reading over I2C** in mm, so you can pick the threshold.

| Control | Action |
|---|---|
| Dpad left / right | Select `exitSensor1..4` (only names found as REV Color Sensor V3) |
| Cross | Write **Pin 0 = digital, DISTANCE 0..`PIN0_MAX_DISTANCE_MM`** ("ball present" when closer) |

`PIN0_MAX_DISTANCE_MM` is a Dashboard field, default **NaN = Cross does nothing**
(refused, and the reason is shown). It must be > 0 and ≤ 100 mm (the helper's
distance range). Pin 1 is unused for now and is never written.

**Procedure (once per sensor):**
1. Plug the sensor into an **I2C port** and configure it there as
   **"REV Color Sensor V3"** named `exitSensorN` (default I2C address **0x52**,
   so one sensor per I2C bus). A separate setup configuration file is easiest.
2. Run **Tune: V2 Exit Sensor Setup**. Hold a ball where it passes and read the
   mm value; set `PIN0_MAX_DISTANCE_MM` on Dashboard a little above it (and
   below the empty reading).
3. Press **Cross** once and check the printed write.
4. **Move the cable to a digital port** and configure that port's Pin 0 channel
   as a **Digital Device** named `exitSensorN` (robot configuration). The sensor
   keeps its setup.
5. Check it with **Tune: V2 Ball Sensors**.
6. **Holding the sensor's reset button returns it to I2C mode** (and the address
   to 0x52) if you need to set it up again.

Notes from the helper (UNVERIFIED here): analog output needs the sensor's
switch flipped away from the connector side, so for digital leave it in the
other position; `setDigital` waits 25 ms after each write; its `invertHue`
returns a negative number for hues below 180 (unused here).

## V2ShooterDataCollection

> **TUNING ONLY.** Compiles; **NOT verified on hardware.** Uses FTC Dashboard.

Adapted from the old robot's `tuning/DataCollection`, without the spindexer,
flick, rescan and dwell code. Use it to collect the V2 shot tables: **distance →
flywheel speed** and **distance → hood position**, printed as lines to paste
into `Shooter.ShooterLogicV2.ShotTables` (`loadSpeed` / `loadHood`).

**Dashboard values** (`V2ShooterDataCollection` on the Dashboard config page).
**All start at NaN**, so nothing spins until you type values in:

| Value | Meaning |
|---|---|
| `targetTps` | Flywheel speed, ticks/s. The old robot started at 1000 (reference only). |
| `hoodPos` | Hood servo position 0–1, clamped to `Hood.MIN_POS` / `MAX_POS`. |
| `distanceIn` | **Tape-measured** distance from the turret pivot to the target, inches. If NaN, the odometry distance is used (below). |
| `bangBandTps`, `readyTolTps`, `dropTolTps`, `readyHoldSec` | `FlywheelController` settings. With any of the band / ready values NaN the flywheel stays off or never reaches READY. Values found here go into V2TeleOp later (Part 4). |
| `maxTps` | Hard overspeed cutoff on either encoder (review Fix 2). **NaN = the flywheel refuses to run**, so set it (above `targetTps`) before anything spins. The value you trust goes into `V2TeleOp.FLYWHEEL_MAX_TPS`. |

The controller gets **both** encoder readings (review Fix 2): bang-bang on the
faster one, READY only with both in tolerance, `ENCODER_MISMATCH` (never READY)
on a difference beyond `Flywheel.MISMATCH_TPS`. While `MISMATCH_TPS` is NaN the flywheel runs but is
**never READY**, so nothing can be fed or logged here until it is set (measure
it first with **Tune: V2 Mechanism Test**, FLYWHEEL step 2).

Review Run 4: this OpMode uses the same `Flywheel` spin-up and hold settings as
V2TeleOp. **While `Flywheel.MIN_SPINUP_TPS` or `SPINUP_TIMEOUT_SEC` is NaN the
flywheel refuses to run here too** (`SPIN-UP CHECK UNSET ...: flywheel off`), so set
them in code before using this OpMode. `ENCODER_DEAD` (both encoders below
`MIN_SPINUP_TPS` for `SPINUP_TIMEOUT_SEC` at power 1) latches until RB turns the
flywheel off. A mismatch cuts power only once it lasted `Flywheel.MISMATCH_HOLD_SEC`
(NaN = never cut, never READY).

Changing `targetTps` or a controller setting rebuilds the controller, which
resets READY. Invalid settings (e.g. `dropTolTps < readyTolTps`) show
`invalid settings: ...` and keep the flywheel at power 0.

**What it uses:** `Drivetrain`, `Pinpoint`, `ShooterHardware.Flywheel` /
`Hood`, `Intake`, `IntakeHardware.TransferMotor` / `Gate`, and
`Shooter.ShooterLogicV2` (`FlywheelController` with a one-point table, `ShotLog`).
**The turret is not used** (not initialized, no power): aim with the robot
heading. Each part is optional: a missing one shows `not configured (...)`.

**Safety:** init sends power 0 only and no servo position (G403). The hood only
moves after Start and only once `Hood.MIN_POS` / `MAX_POS` are set (**measure
those first**, inside the gear-contact range, never into the hard stop). Feeding
is only allowed while the flywheel is READY. With today's placeholders the
transfer gets 0 (`POWER` and `INTAKE_TRANSFER_POWER` NaN) and the gate is sent
closed (`CLOSED_POS` 0.0) on the first loop after Start and never opens (`OPEN_POS` NaN).

### Controls (gamepad 1)

| Control | Action |
|---|---|
| Init: Dpad up / down | Alliance BLUE / RED (for the odometry distance) |
| Sticks | Drive (robot-centric) |
| Left bumper | Toggle our up CELL (same as V2TeleOp) |
| Right bumper | Flywheel on / off |
| Square (hold) | Feed: gate open + transfer FULL in the same loop, **only while READY**. Goes through the same `IntakeTransferController` interlock as V2TeleOp (as its fire override): with `Gate.OPEN_POS` NaN the gate stays closed and the transfer only gets `INTAKE_TRANSFER_POWER` (feed blocked). |
| Right trigger (hold) | Intake on |
| Cross | Log a point (only when READY, `distanceIn` set and a hood position actually sent). Rumbles twice. |
| Triangle | Undo the last logged point |
| Circle | Kill: flywheel off, feed stops |

One rumble when the flywheel becomes READY (as on the old robot).

**Telemetry:** flywheel status, target, motor 1 / motor 2 speed, average, RPM,
power, encoder-mismatch warning; hood sent position (or why nothing was sent);
feed parts; distance and Pinpoint pose; loop time; and the logged points as
`S#: t.addPoint(dist, tps);` and `H#: t.addPoint(dist, hood);`.

**Turret:** flywheel on = aims at the up CELL; flywheel off = parks at 270
(`TurretTools.shooterDataTarget`). Unlike V2 TeleOp, it does not track with the
flywheel off. Homing is hold Cross in init.

**Distance (Stage F5): same as V2TeleOp.** The odometry distance uses the same
helper, pivot offset and target as V2TeleOp: `TurretAim.distanceToUpCellIn`
(`TurretSystem.TurretLogic.TurretAiming`) with `TurretServos.PIVOT_FORWARD_IN` / `PIVOT_LEFT_IN`
(`TurretSystem.TurretHardware`) and `HiveTargets.createV2()` (`TurretSystem.TurretLogic.TurretAiming`), for the
chosen alliance and up CELL. It is NaN today (CELL points and pivot unset).
Telemetry shows the tape distance, the odometry distance and their difference.
**Logged distance = tape if `distanceIn` is set, otherwise odometry**; the source,
both distances, alliance and up CELL are written to the file comment. A large
tape − odometry difference means the tape was measured from a different point
than the code uses (pivot → CELL point): fix that before collecting.

**Saved file:** every logged point is also appended to
`/sdcard/FIRST/v2_shot_points.txt` on the robot, with the time and pose as a
comment (`// UNDO last point` when undone). A file error only shows in
telemetry; it never stops the OpMode.

**Duplicates:** distances are rounded to 0.1 in. Logging the same rounded
distance again **replaces** the earlier point (telemetry says so), so the
printed lines never contain a duplicate distance (which `DistanceTable.addPoint`
would reject). Undo after a replace removes the new point; the replaced one is
not restored. The logging logic is `Shooter.ShooterLogicV2.ShotLog` (unit-tested).

### How to collect a point
1. Measure and set `Hood.MIN_POS` / `MAX_POS` in `robot/Shooter.java`
   (inside the gear-contact range) and the robot config names.
2. Run **Tune: V2 Shooter Data**. On Dashboard set the four controller settings
   and a starting `targetTps` and `hoodPos`.
3. Drive to a spot. Tape-measure turret pivot → target and set `distanceIn`
   (or leave it NaN once the odometry distance works).
4. Right bumper: spin up. Wait for the rumble (READY).
5. Hold Square to feed a ball. Adjust `targetTps` / `hoodPos` until shots go in
   consistently.
6. Press Cross to log. Copy the `S` lines into `ShotTables.loadSpeed` and the
   `H` lines into `ShotTables.loadHood` (or take them from the saved file).
7. Repeat at other distances.

---

## V2TurretTuning

> **TUNING ONLY.** Compiles; logic unit-tested; **NOT verified on hardware.**
> Uses FTC Dashboard.

Stage G. Use it to measure and tune the V2 turret: the limit angles, the
encoder ratio, `ENCODER_SIGN`, the `SERVO_DIRECTIONS` (one per servo; V2 has 2 Axon servos in CR mode since 12/2026), and the PD gains.
It prints lines to paste into `TurretSystem.TurretHardware.TurretServos` (`MIN_DEG`,
`MAX_DEG`, `ENCODER_SIGN`, `SERVO_DIRECTIONS`, `KP`, `KD`, `MAX_POWER`) and
`TurretSystem.TurretLogic.TurretControl.TurretEncoderTracker` (`HOME_ANGLE_DEG`). The old robot's
`tuning/TestTurret` gave the idea of recording limits with the dpad and a
power-off mode for pushing by hand. No code was copied.

**Directions.** Turret angles are degrees, **counter-clockwise (CCW) positive as
seen from ABOVE the robot**, with 270 = facing forward, toward the intake. "LEFT" means turned CCW
from above, and "RIGHT" means turned CW. Positive power must make the angle
increase.

**Wiring is duplicated.** `TurretServos` has no way to send raw power or read
the raw encoder. So this OpMode gets the servos, the encoder, the ratio and the
sign itself, **copying `TurretServos.init()`** (`SERVO_NAMES`,
`SERVO_DIRECTIONS`, `ENCODER_NAME`, `AnalogTurretEncoder`, `RATIO`,
`ENCODER_SIGN`). **If `TurretServos.init()` changes, update
`V2TurretTuning.init()` with it.** `TurretServos.INSTANCE` is not used. A
missing servo or encoder shows `TURRET: not configured (...)`, and nothing runs.

**Logic used:** `TurretEncoderTracker` (angle, homing) and `TurretController`
(the real PD controller, GAINS mode) from `TurretSystem.TurretLogic.TurretControl`. All new logic
is in `TurretSystem.TurretLogic.TurretTuning` (unit-tested): `LimitGuard`, `JogRamp`,
`RunawayDetector`, `DirectionTest`, `DirectionStatus`, `StepResponse`,
`HoldButton`, `measuredRatio`, `adjust` and `pasteLines`.

### Safety rules

Servos can stall against a hard stop (R502). **Never drive the turret into a
hard stop.**

1. **Init sends no power** (G403). **Homing never sends power.** Nothing is
   sent to the servos until Start.
2. **Every Dashboard setting starts at NaN** (except `HOME_HOLD_SEC`, below).
   Anything whose settings are NaN outputs 0.
3. **JOG and GAINS output 0 unless all of these are true:** started; homed;
   both limits recorded and `LIMIT_MARGIN_DEG` set; **the all-servo direction
   test passed this session** (otherwise `DIRECTION NOT VERIFIED`); both runaway
   thresholds set; and no RUNAWAY trip. A per-servo result of DECREASED also
   cancels the pass until the all-servo test is run again.
4. **Software limits** are the recorded limits moved inward by
   `LIMIT_MARGIN_DEG`, which must be > 0. Jog and the controller never push
   past them. A warning shows within `WARN_MARGIN_DEG` of a limit.
5. **Runaway cutoff (JOG, GAINS):** power goes to 0 and `RUNAWAY` is shown if
   either (a) the angle moves **against** the power's direction by more than
   `RUNAWAY_OPPOSITE_DEG` while the power keeps the same sign, or (b) the error
   grows more than `RUNAWAY_ERROR_GROWTH_DEG` while the power pushes toward the
   target. The trip stays latched until Options (mode change) or the right stick
   button. **A big overshoot coasting past the target can also trip it**: set
   both thresholds above the normal overshoot. A trip during gain tuning may
   just mean the gains are too high.
6. **The direction tests never rely on the assumed sign.** They abort as soon
   as the **measured** angle comes within `LIMIT_MARGIN_DEG` of **either**
   limit, and also on the time limit (`DIR_TEST_SEC`) and the travel limit
   (`DIR_TEST_MAX_DEG`). Start them with the turret near the middle.
7. **Re-homing** needs a deliberate **hold of Cross for `HOME_HOLD_SEC`**, and
   only works in init or HAND mode. It sends power 0 first, then **clears the
   recorded limits and the direction pass**: record and test again.
   `HOME_HOLD_SEC = 1.0` is a UI timing, not a robot measurement. Change it
   freely.
8. **Right stick button = power 0 and back to HAND mode.** The PS button isn't
   used: the SDK says the OS may capture it. **The Driver Station STOP is the
   real stop.**
9. **Hand-push slowly.** Turn counting fails if the encoder moves more than
   180 encoder degrees (28.8° of turret) between two loops.
10. **If the turret creeps at power 0,** the servos' neutral (center) point may
    need calibrating (servo programmer / adjustment). The software can't fix that.
11. Re-home after every restart. The angle is NaN until homed.

### Dashboard values (`V2TurretTuning`)

| Value | Meaning |
|---|---|
| `MAX_JOG_POWER` | Largest jog power, 0–1. NaN = jog disabled. |
| `JOG_RAMP_PER_SEC` | How fast jog power may rise (power per second). Power drops to 0 at once on release. |
| `JOG_DEADBAND` | Stick values at or below this count as 0. |
| `LIMIT_MARGIN_DEG` | Kept away from each recorded limit (> 0). |
| `WARN_MARGIN_DEG` | Warn when this close to a safe limit. |
| `RUNAWAY_OPPOSITE_DEG`, `RUNAWAY_ERROR_GROWTH_DEG` | Runaway thresholds (above). |
| `DIR_TEST_POWER`, `DIR_TEST_SEC`, `DIR_TEST_MAX_DEG`, `DIR_TEST_MIN_MOVE_DEG` | Direction test power (0–1), time limit, travel limit, and the least movement that counts (must be < `DIR_TEST_MAX_DEG`). |
| `TARGET_STEP_DEG`, `KP_STEP`, `KD_STEP`, `MAX_POWER_STEP` | Step sizes for the GAINS buttons. NaN = that button does nothing. |
| `kP`, `kD`, `maxPower` | Working gains. They start at `TurretServos.KP` / `KD` / `MAX_POWER` (0) and can be changed with the buttons or here. |
| `protractorDeg` | Turret angle read off a protractor, for the ratio check. |
| `HOME_HOLD_SEC` | How long to hold Cross to home (1.0 s, UI only). |

### Modes and controls (gamepad 1)

Options cycles HAND → JOG → DIR TEST → GAINS (after Start only). Every mode
change sends power 0 and resets the ramp, the runaway trip and the controller,
and aborts a running test.

| Mode | Control | Action |
|---|---|---|
| Init / HAND | Hold Cross `HOME_HOLD_SEC` | Home at `HOME_ANGLE_DEG` (turret facing forward, toward the intake). No power. |
| Init / HAND | Dpad ← / → | Record the LEFT / RIGHT limit at the current angle (only while homed). |
| Init / HAND | Share | Clear both limits. |
| HAND | — | Power 0 always: push the turret by hand and read the angle. |
| JOG | Left stick X | Jog. Stick right = turret CW from above (angle decreasing). Never past a limit. |
| DIR TEST | Triangle | All-servo test: `DIR_TEST_POWER` to every servo (2 on V2), then report INCREASED / DECREASED / NO_MOVEMENT. |
| DIR TEST | Square | Per-servo test of the selected servo, the others at 0. **Only after the all-servo test passed.** Same limits and aborts. Two servos on one gear may need opposite directions: this finds out. |
| DIR TEST | Dpad ← / → | Select the servo for the per-servo test. |
| DIR TEST | Circle | Abort the running test (nothing recorded). |
| GAINS | Dpad ↑ / ↓ | Target ± `TARGET_STEP_DEG` (clamped to the safe limits). Entering GAINS sets the target to the current angle. |
| GAINS | Triangle / Cross | kP + / − `KP_STEP` |
| GAINS | Circle / Square | kD + / − `KD_STEP` |
| GAINS | RB / LB | maxPower + / − `MAX_POWER_STEP` (0–1) |
| Any (after Start) | Right stick button | Power 0, back to HAND. |

**Telemetry:** mode, status, direction verified or not, runaway status, raw
encoder degrees, unwrapped encoder total, homed state, turret angle, the power
sent to each servo, the ratio and sign in use, loop time, the recorded and safe
limits, the near-limit and LEFT < RIGHT warnings, the ratio check, the direction
results and advice, the gains, target, error and overshoot, and the lines to
paste. MIN/MAX in the paste lines are the **safe** limits (recorded minus the
margin). The directions include this session's suggested flips. An untuned
gain (NaN `kP`, `kD` or `maxPower`) prints `// KD: not tuned, leave the current
value` instead of a line (review Run 4: a NaN gain would make `TurretServos.init()`
throw); unset limits and home still print `Double.NaN`.

### How to tune
1. Set the robot config names to match `TurretServos.SERVO_NAMES` /
   `ENCODER_NAME` (or change those and this OpMode together).
2. Init. Point the turret by hand forward, toward the intake, and **hold Cross** to
   home. Telemetry shows `Homed: true` and angle = `HOME_ANGLE_DEG`.
3. **Encoder sign:** push the turret slowly **CCW as seen from above**. The angle
   must increase. If it decreases, flip `ENCODER_SIGN`, redeploy and start again.
4. **Ratio:** push to a few known protractor angles and type each into
   `protractorDeg`. `Measured ratio` should be about 6.25 (100T:16T). If it
   isn't, the ratio or the pulleys are wrong.
5. **Limits:** push slowly toward each end, stopping **short of the hard stop**,
   and press Dpad ← (LEFT, CCW) and Dpad → (RIGHT, CW). LEFT should be the larger
   angle. If not, re-check step 3.
6. Set `LIMIT_MARGIN_DEG`, `WARN_MARGIN_DEG`, the four `DIR_TEST_*` values
   (start with a small power) and the two runaway thresholds on Dashboard.
7. Press Start. Push the turret near the middle. Go to DIR TEST (Options) and
   press **Triangle**. On DECREASED, flip every entry of `SERVO_DIRECTIONS` (if step
   3 passed). On NO_MOVEMENT, raise `DIR_TEST_POWER` a little, or check the
   wiring.
8. After it passes, run **Square** for each servo (Dpad ←/→ to select). A
   servo that DECREASED fights the others: flip only that one. NO_MOVEMENT alone
   is inconclusive (one servo may be too weak by itself): check it by eye.
9. **JOG:** set `MAX_JOG_POWER` (low), `JOG_RAMP_PER_SEC` and `JOG_DEADBAND`.
   Jog near each limit and check that it stops at the safe limit.
10. **GAINS:** set the step sizes. Start with a small `maxPower` and small `kP`
    (`kD` 0), step the target with Dpad ↑/↓, and watch the error and overshoot.
    Raise `kP` until it reaches the target quickly, then add `kD` to cut the
    overshoot.
11. Copy the paste lines into `TurretHardware.TurretServos` and
    `TurretControl.TurretEncoderTracker`. Gains and settings changed here last
    only until the robot app restarts; only the pasted constants are permanent.
12. **Match-path guard thresholds (review Fix 3).** V2TeleOp's turret refuses to
    move until all five `TurretServos` guard constants are set (NaN = power 0,
    `TURRET GUARD UNSET`). This OpMode has **no tool that computes them** and
    does not print paste lines for them; set them by hand, in this order, after
    the gains (step 10):
    1. `RUNAWAY_OPPOSITE_DEG`, `RUNAWAY_ERROR_GROWTH_DEG`: the values that worked
       here (same detector, same meaning), above the largest overshoot seen in
       GAINS step responses.
    2. `STALL_MIN_POWER`: a power at which the turret **always** moves (find the
       smallest that reliably moves it in JOG, then use more, not less). Below
       it the stall check does nothing, so the slow approach near a target can't
       trip it.
    3. `STALL_MIN_MOVE_DEG`: above the angle noise seen in HAND mode with the
       turret still.
    4. `STALL_SEC`: comfortably longer than the turret takes to move
       `STALL_MIN_MOVE_DEG` at `STALL_MIN_POWER` (and longer than a loop-time
       hiccup).

    5. Optional, last (review Run 4): `SETTLED_DEADBAND_DEG`, only if the turret
       trips `STALE_NO_MOTION` while parked just short of a target (P power
       `>= STALL_MIN_POWER` but not enough to move it). Inside it the stall check is
       suspended. Keep it small, so `KP * SETTLED_DEADBAND_DEG` is close to
       `STALL_MIN_POWER`: an encoder that freezes inside it is not caught. NaN = no
       exemption (the default; the turret still moves).

    Then check on the robot: unplug the encoder with the turret homed and a target
    set, on blocks, hand on STOP: telemetry must show `STALE_NO_MOTION` and the
    servos stop within `STALL_SEC`. With `SETTLED_DEADBAND_DEG` set, do this with
    the target well outside the deadband.

---

## V2WedgeTuning

> **TUNING ONLY.** Compiles; logic unit-tested; **NOT verified on hardware.**
> Uses FTC Dashboard.

Stage H. Use it to find the four flower-wedge positions. It prints them as
lines to paste into `Intake.Wedge` (`LEFT_UP`, `LEFT_DOWN`, `RIGHT_UP`,
`RIGHT_DOWN`). It uses `Intake.Wedge` (`setPositions`) and `Intake.IntakeLogic.WedgeLogic`
(step, trim, paste lines).

**Linked servos.** The two servos are treated as **LINKED** (they move one
part) until the mech team says otherwise. So both always move **together**,
mirrored by `Wedge.LEFT_DIRECTION` / `RIGHT_DIRECTION`, each with a small trim
(at most ±`MAX_TRIM`). **If they turn out to be independent,** change this
OpMode to move each servo on its own. The TeleOp wiring stays the same.

### Safety
- **Never force the mechanism past its stop.** A servo held against a stop
  stalls and draws high current (R502). Use small steps and watch the mechanism.
- **Init sends nothing** (G403). **After Start it still sends nothing until
  `startPos` is typed on Dashboard**, because a positional servo jumps straight
  to its first command. **Set `startPos` to the servos' physical position right
  now**, so the first command doesn't make them jump.
- **Run the first test with the linkage free or one horn off**, so a wrong
  direction or a bad `startPos` can't drive the mechanism into a stop.
- One `STEP` per press (no auto-repeat). The Driver Station STOP is the real stop.

### Dashboard values (`V2WedgeTuning`)

| Value | Meaning |
|---|---|
| `startPos` | Logical position (0–1) the servos are physically at. NaN = nothing sent. |
| `STEP` | 0.01 per press. **A UI choice (slow), not a robot measurement.** |
| `MAX_TRIM` | 0.05, the largest per-servo trim either way. A UI choice. |

### Controls (gamepad 1, after Start)

| Control | Action |
|---|---|
| Dpad ↑ / ↓ | Both servos + / − `STEP` |
| RB / LB | Left trim + / − `STEP` |
| Dpad → / ← | Right trim + / − `STEP` |
| Triangle | Record the current left / right positions as **UP** |
| Cross | Record the current left / right positions as **DOWN** |
| Options | Re-read `startPos` (base = `startPos`, trims back to 0) |

**Telemetry:** the warning, status, `startPos`, step, base, trims, the
positions sent to the left / right servos, and the four paste lines (NaN until
recorded). A missing servo shows `WEDGE: not configured (...)`.

### How to tune
1. Configure `wedgeLeft` / `wedgeRight` in the robot config (or change the names in `Wedge`).
2. Free the linkage or take one horn off. Init, press Start, and type `startPos` =
   where the servos physically are.
3. Step with Dpad ↑/↓. Check that both servos turn the mirrored way. If one
   turns the wrong way, flip its direction in `Wedge`.
4. Reconnect the linkage. Step slowly to the raised position, stopping **before**
   the stop. Use the trims so both sides line up without fighting. Press Triangle.
5. Step to the deployed position the same way and press Cross.
6. Paste the four lines into `Intake.Wedge`.

---

## Bring-up tools (Stage J)

> **TUNING ONLY.** Compiles; logic unit-tested (`Utils/RobotLogic.BringUpLogic`,
> `HardwareNamesSyncTest`); **NOT verified on hardware.** Use them in the order
> of [`BUILD_DAY_CHECKLIST.md`](../../../../../../../../../BUILD_DAY_CHECKLIST.md):
> Config Check → Pinpoint Check → Mechanism Test (flywheel step 1) → Drive Test →
> Mechanism Test.

> **These tools BYPASS the robot wrappers.** `V2DriveTest` runs single drive
> motors directly; `V2MechanismTest` gets the `intake`, `transfer`, `gate` and
> `hood` hardware by name (the wrappers can't run at a capped power or send unset
> positions). What they find must still be pasted into the real classes, and
> protected files (`Drivetrain`, `Pinpoint`, `Intake`, `Limelight`) need asking
> first.

**Names kept in sync.** Names that exist only as strings inside protected files
are in `Utils/RobotLogic.BringUpLogic.ProtectedNames`. `HardwareNamesSyncTest` reads the
source text of `Drivetrain.java`, `Pinpoint.java`, `Intake.java` and
`Limelight.java` and fails (naming the file and line) if a name drifts, if a
drive motor's `setDirection` stops using its own constant (`FL_DIR`, `BL_DIR`,
`FR_DIR`, `BR_DIR`), or if a constant's declaration no longer has the form the
Drive Test prints (`FL_DIR = DcMotor.Direction.REVERSE`). The values are read from
the file, not hardcoded in the test. Everything else uses the public robot constants.

**Common safety:** nothing moves in init; every power cap / speed cap /
threshold starts **NaN = disabled**; motors run only while a button is **held**,
ramp up, and drop to 0 on release; more than one button held = nothing runs.
Servos send nothing until a start position is typed, then one step per press
(stall warning, R502). The Driver Station STOP is the real stop.

### V2ConfigCheck ("Tune: V2 Config Check")

For each of the **24 names** (checklist §0.1; `turretServoC` removed 12/2026), in its own try/catch, it shows
**FOUND / MISSING / WRONG TYPE** (with the actual type) and the expected type.
**No actuator commands at all** (no `setPower`, `setPosition`, `setDirection`,
`setMode`). Live readings: motor encoder counts, the digital pin level of
`entryBeam` (LOW = BLOCKED) and of each `exitSensorN` (with its channel compared
with `BallSensors.EXIT_PIN0_CHANNEL`), analog encoder volts and raw degrees
(`AnalogTurretEncoder.voltsToDegrees`), Pinpoint status and raw encoders. The
Prism (`prism`) and the webcam (`Webcam 1`) are only looked up (nothing sent, no
camera stream). Also: found / expected totals (motors, servos, I2C, analog,
digital, Limelight, webcam), the R503 check, and configured names the code
doesn't use (this list can include hubs and built-in devices). A MISSING
`exitSensorN` is fine when that sensor is not fitted (1 to 4 are supported).
Ball-count rework: the four REV color sensor names were removed; `entryBeam`,
`exitSensor1..4`, `prism` and `Webcam 1` were added (22 → 25).

**Limelight:** Triangle calls `start()` (needed for `isConnected()`), Square
reads `getStatus()` **once** (it is a network request). `stop()` is always
called on exit if it was started. No Dashboard in this OpMode.

### V2PinpointCheck ("Tune: V2 Pinpoint Check")

**Read-only** (no actuator). Calls the unchanged `Pinpoint.INSTANCE.init()`
(which resets position and IMU: **robot still**), then reads the same `pinpoint`
device for raw encoder X / Y, device status and loop time. `Pinpoint.java` is not
edited.

| Control | Test | Expected |
|---|---|---|
| Dpad ↑ | PUSH FORWARD | x rises |
| Dpad ← | PUSH LEFT | y rises |
| Triangle | ROTATE CCW (from above) | heading rises; x / y should barely move |

Each press restarts that test. Verdicts need `MIN_MOVE_IN` / `MIN_TURN_DEG`
(Dashboard, NaN = changes only). Advice: x fell → flip the **X (first)**
argument of `setEncoderDirections`; y fell → flip the **Y (second)** argument;
the other axis moved more → pods may be swapped; heading fell → **no constant in
`Pinpoint.java` sets this, investigate**. Rotating in place with large Δx / Δy
means the offsets are off; **no tool computes the offset values yet** (Pedro's
tuner once Pedro is configured).

### V2DriveTest ("Tune: V2 Drive Test")

`Drivetrain.init()` (unchanged) sets directions and BRAKE; the test then gets the
same 4 motors. Robot **on blocks**. Options switches mode only while nothing is
held.

| Mode | Hold | Then |
|---|---|---|
| **SINGLE** | Dpad ↑ fl, ↓ bl, ← fr, → br: that motor alone at `DRIVE_TEST_POWER` × its stick-forward sign from `drive()` | Triangle = the wheel rolled the robot **FORWARD**, Cross = **BACKWARD** |
| **COMPOSITE** | Dpad ↑ forward, Dpad → strafe right, RB turn clockwise: the **real `Drivetrain.drive()`** at `COMPOSITE_INPUT` | Triangle = **PASS**, Cross = **FAIL** |

Dashboard: `DRIVE_TEST_POWER`, `COMPOSITE_INPUT`, `RAMP_PER_SEC` (all NaN =
disabled). Telemetry: each motor's name, direction (as the motor reports it),
encoder count, power, and its result **by name**.

**Advice order:** a wheel that rolls the wrong way alone → flip **that motor's**
direction constant in `robot/Drivetrain.java` (protected: ask first): the test
prints the line to set, e.g. `FL_DIR = DcMotor.Direction.REVERSE` (the opposite of
the direction the motor reports; `V2DriveTest.flipConstantLine`), then **re-run the
composite test**. That constant line is built only by `V2DriveTest`
(`BringUpLogic.DriveCheck.Results.motorAdvice` returns just "BACKWARD" for that
case; the old `flipLine` / `setDirection(DcMotor.Direction.X)` advice was removed
in the Utils merge). If every wheel passes alone but a
composite test fails → the cause is the **signs inside `Drivetrain.drive()`**
(protected: ask first). The stick-forward signs (fl +, bl −, fr −, br +) are
copied from `drive()` in `BringUpLogic.DriveCheck.FORWARD_SIGNS`.

### V2MechanismTest ("Tune: V2 Mechanism Test")

One mechanism at a time; a banner shows which. **Options switches only while no
control button is held**, and switching sends 0 first.

| Mechanism | Controls | Result printed |
|---|---|---|
| INTAKE (`intake`, by name) | Hold RB forward / LB reverse (≤ `MOTOR_POWER_CAP`, ramp `MOTOR_RAMP_PER_SEC`); after a forward run, Triangle = right way, Cross = wrong way | Observation only: `robot/Intake.java` is protected (powers 1.0 / −1.0, no direction set) |
| TRANSFER (`TransferMotor.NAME`, `DIRECTION` applied) | Same | `TransferMotor.DIRECTION` (flipped if wrong) and `POWER` = the cap you tested |
| GATE (`Gate.NAME`) | Type `GATE_START_POS` = physical position; Dpad ↑/↓ ± `SERVO_STEP`; Triangle = OPEN, Cross = CLOSED | `OPEN_POS`, `CLOSED_POS` (`CLOSED_POS` is already 0.0, team value: confirm it, don't overwrite it without reason) |
| HOOD (`Hood.NAME`) | Type `HOOD_START_POS`; Dpad ↑/↓; Triangle = MAX, Cross = MIN (inside the gear-contact range) | `MIN_POS`, `MAX_POS` |
| SEQUENCE (12/2026; intake + transfer + gate through the **real** `IntakeTransferController`, the same interlock as V2TeleOp) | Hold **RB** = INTAKE (intake + transfer LOW, gate closed); hold **LB** = SHOOT (gate closed); hold **LB + Cross** = FIRE (fire override: gate open + transfer FULL in the same loop, intake full). Release = motors 0, gate back to closed. **Dpad ↑/↓** = LOW trial ± `SEQ_POWER_STEP` (0.02, UI choice); **Dpad →/←** = gate open trial ± `SERVO_STEP` (starts from `Gate.OPEN_POS`, else the GATE mode's recorded OPEN, else `CLOSED_POS`). FULL here = `MOTOR_POWER_CAP` (NaN = disabled); LOW is capped to it. Telemetry: mode, fire condition, status, gate command + position, transfer power + level, intake power. Gate open trial unset = firing blocked (shown) | `Gate.OPEN_POS` and `TransferMotor.INTAKE_TRANSFER_POWER` = the trial values. **Tune the gate open position first, then `INTAKE_TRANSFER_POWER`** (lowest that keeps balls moving up, with 4 balls the closed gate must still hold) |
| FLYWHEEL (`Flywheel` wrapper) | **Step 1, no power** (works in init too): spin by hand the shooting way; both encoders ≥ `MIN_CHECK_TPS`, both positive = PASS. **Step 2, only after step 1 passed this session:** hold RB (≤ `FLYWHEEL_POWER_CAP`, ramp `FLYWHEEL_RAMP_PER_SEC`); power 0 above `FLYWHEEL_SPEED_CAP_TPS` (checked on the **faster** encoder since review Fix 2, so a dead encoder can't hide the speed) or with no reading | `MOTOR1_DIRECTION` / `MOTOR2_DIRECTION` from the last hand-spin result; the largest motor 1 − motor 2 difference seen (data for `MISMATCH_TPS`, **not** a recommendation) |

The step-1 check reads the **signed** speeds (`Flywheel.getSignedVelocity1Tps()` /
`2Tps()`, review fix B1). Before that fix it read the absolute values, so it
could never report a wrong direction; `FlywheelEncoderCheckSignTest` guards this.

Flywheel telemetry: **"KEEP CLEAR: the flywheel coasts after release"**, and
the time since power-off while the speed (faster encoder, review Fix 2) is above
`COAST_THRESHOLD_TPS` (NaN = not shown). `SERVO_STEP = 0.01` is a UI choice, not a robot value. Wiring copied
from the wrappers: intake `RUN_WITHOUT_ENCODER` with no direction (as
`Intake.init`); transfer `TransferMotor.DIRECTION` + `RUN_WITHOUT_ENCODER` (as
`TransferMotor.init`). Init sends no power except `Flywheel.init()`'s power 0 (as
every OpMode). SEQUENCE runs only in `loop()` (G403; source-tested in
`GateInterlockSourceTest`). The other modes still bypass the wrappers on purpose
(bring-up: e.g. GATE must open the gate with no transfer to find `OPEN_POS`).

---

## V2DriftLogger ("Tune: V2 Drift Logger")

> **TUNING ONLY.** Compiles; statistics unit-tested (`DriftFilterTest`); **NOT
> verified on hardware.** Uses FTC Dashboard telemetry. **Sends NO actuator
> commands**: no motor or servo is even looked up.

Measures the two numbers the Pinpoint drift filter (`Utils/DriveLogic.DriftFilter`) needs.

**How to use it:** put the robot where the camera sees a tag, leave it
**completely still**, press Init (still: `Pinpoint.init()` resets the pose and
IMU), press Start, and let it run for several minutes. Cross restarts the
measurement.

| Number | How |
|---|---|
| **Q** (`SIGMA_X / Y_IN_PER_SQRT_SEC`) | Pinpoint x / y averaged over 1 s windows; `DriftFilter.randomWalkSigma` (differences between windows at lags 1, 2, 4, 8 s, divided by sqrt(lag), **corrected for the window averaging**, review Fix 1). Needs at least 9 windows. Each lag is shown separately (corrected); the uncorrected value (`randomWalkSigmaRaw`) is shown for comparison. The paste line uses the corrected value. |
| **R** (`R_X / Y_IN2`) | Variance of the Limelight MegaTag 2 position, each new camera frame counted once. MegaTag 1 std is shown too. |

It prints the 4 lines to paste into `DriftFilter.V2Config`. `INITIAL_VARIANCE_IN2`,
`GATE`, `MAX_AGE_SEC`, `MAX_SPEED_IN_PER_SEC` and `MAX_OMEGA_DPS` are **not**
measured: the team chooses them.

**What it uses:** `Pinpoint.INSTANCE.init()` / `periodic()` / getters, and
`Vision/Limelight` read-only: `initialize`, `setRobotOrientation(heading)` (MT2
needs the yaw), `getRawResult()` (frame timestamp and staleness),
`getMegaTagPose()`, `getMT1Pose()`. **Neither protected file is edited.**

**Caveats:**
- `Limelight.initialize()` starts the camera polling, and `Limelight.stop()` does
  nothing in that class, so the camera keeps polling after the OpMode ends.
- Whether the Pinpoint heading is the yaw the Limelight expects for MT2 is
  **UNVERIFIED** (Limelight stage). A wrong yaw shifts the MT2 position but
  should not change its spread much; compare with the MT1 line.
- `Limelight.getMegaTagPose()` drops readings outside the 0-144 field or at the
  raw origin, so those never reach the statistics.
- The Q correction (review Fix 1) is the team's own, not the article's (it could
  not be fetched), and assumes many Pinpoint samples per 1 s window: with a very
  slow loop (one sample per window) Q reads about 22% high. Details in
  `Utils/DETAILS.md` ("Drift-logger statistics").
- The tag IDs and field conversion in `Limelight.java` are still DECODE's.

## V2CameraTuning

**TUNING ONLY.** Tunes `Vision.ThriftyCam` (monochrome webcam, POLLEN found by
**brightness**). **Camera only:** no drivetrain, no mechanism, no actuator
command (a unit test checks it references no other mechanism). Compiles;
**NOT verified on hardware.**

- Config name: **`Webcam 1`** (UNVERIFIED). Status `NOT_CONFIGURED` = the name is
  missing or wrong.
- It turns **live view ON** (match code never does) and draws contours.
- Runs in **INIT and after Start**. The camera is closed in a `finally` block.
- Dashboard: the settings are in the nested `@Config("V2 Camera Tuning")` class
  `V2CameraTuning.CameraTune`. They are **re-read every loop**.

### How to run it

1. Select **Tune: V2 Camera** and press **INIT** only (don't press Start).
2. On the Driver Station, open the **three-dot menu → Camera Stream**. Tap the
   image to refresh it. (The DS Camera Stream only works in INIT.)
3. Put POLLEN and red / blue NECTAR in front of the camera, at the distances
   you'll use, under the venue's lighting if you can.

### Dashboard values

All defaults are a **tuning starting guess, NOT a measured value**.

| Value | Start | Applies |
|---|---|---|
| `MIN_BRIGHTNESS`, `MAX_BRIGHTNESS` | 170, 255 (Y channel, 0..255) | **Rebuild needed** |
| `ROI_LEFT`, `ROI_TOP`, `ROI_RIGHT`, `ROI_BOTTOM` | NaN = whole frame (pixels) | **Rebuild needed** |
| `MIN_AREA`, `MAX_AREA` | 120, 30000 (px at 640x480) | Live |
| `MIN_CIRCULARITY` | 0.60 | Live |
| `EXPOSURE_MS`, `GAIN` | NaN = camera auto | Live (sent when changed) |
| `SIZE_A`, `SIZE_B` | NaN = not calibrated (Triangle fills them in) | Live |
| `SIZE_TOLERANCE` | NaN = size filter off. **You choose it** (the tool prints the largest deviation) | Live |
| `PERSIST_HITS` (N), `PERSIST_FRAMES` (M), `PERSIST_MAX_DIST_PX` | NaN = persistence off. No starting guess given | Live (a change clears the history) |

**Rebuild needed:** the brightness window and the ROI are baked into the SDK
processor. When one changes, telemetry shows `REBUILD NEEDED`: press **Cross**
(gamepad 1). It closes and reopens the camera, which takes a moment. The Camera
Stream may need reopening after a rebuild.

### Controls (gamepad 1, INIT or running)

| Button | Action |
|---|---|
| Cross | Rebuild the camera with the current settings |
| Square | Size calibration: record (y, radius) of the closest blob that passed **area + circularity** (not size / persistence, so an old model can't block it) |
| Triangle | Fit `radius = a + b·y` from the samples; print paste lines; put the fit into `SIZE_A` / `SIZE_B` for this session |
| Share | Clear the samples |

### Tuning steps (in this order: exposure first)

1. **Exposure:** set manual `EXPOSURE_MS` and **lower** it until POLLEN is no
   longer a white blob saturated at 255 and its edges are sharp (less motion blur).
   Then `GAIN` only if the picture is too dark. With auto exposure the brightness
   moves with the lighting, so everything after this step drifts.
2. **Brightness window** (then Cross):
   **ball not outlined?** lower `MIN_BRIGHTNESS`;
   **red or blue NECTAR outlined?** raise `MIN_BRIGHTNESS`.
   If no window separates them, go back to step 1. If it still fails, the
   brightness idea doesn't work for this camera (see the risks in `Vision/DETAILS.md`).
3. **Size:** `MIN_AREA` / `MAX_AREA` (small specks counted: raise `MIN_AREA`; close
   ball rejected: raise `MAX_AREA`), then the **size-by-row calibration** below.
4. **Roundness:** highlights or edges counted: raise `MIN_CIRCULARITY` (a ball
   partly out of frame has low circularity).
5. **ROI** (then Cross): ignore the field walls or the robot's own parts.
6. **Persistence** last, only if one-frame flicker remains: set `PERSIST_HITS`,
   `PERSIST_FRAMES`, `PERSIST_MAX_DIST_PX` (larger N = steadier but slower to see
   a new ball; the distance must exceed how far a ball moves in one frame).
7. Write the values down. **No match OpMode uses ThriftyCam yet**, so nothing is
   pasted anywhere. Production defaults in `ThriftyCam.Settings` stay NaN.

### Size-by-row calibration

1. Exposure, brightness, area and circularity tuned first (steps 1-4), so the
   closest blob really is the ball.
2. Put **one** POLLEN on the floor at **4 or 5 floor positions**, from near the
   robot to the farthest you care about, so the samples spread over **different
   rows** (y) of the image. At each position press **Square** once and check
   `Sample n: y, radius` on screen.
3. Press **Triangle**. It needs at least 3 samples at different rows; otherwise it
   says `Fit FAILED`. It prints:
   `sizeA = ...;`, `sizeB = ...;` and
   `// largest observed deviation: ... Choose sizeTolerance yourself`.
   The fit is used at once (it fills `SIZE_A` / `SIZE_B`).
4. **Choose `SIZE_TOLERANCE` yourself**, above the largest observed deviation. The
   tool doesn't pick it. While it is NaN the size filter stays off and telemetry says
   `OFF (SIZE_TOLERANCE unset)`.
5. Move the ball around and watch `Closest size deviation` and `Rejected ... size`.
6. Write `sizeA`, `sizeB` and your tolerance down. Recalibrate if the camera mount
   moves. **Share** clears the samples.

**Telemetry:** status (with the reason), FPS, exposure / gain note,
**raw blobs / POLLEN count**, **reject reasons** (`area`, `round`, `size`,
`persist`, `bad`), whether the size-by-row and persistence filters are ON / OFF (and
why), the closest target's x, y, radius (and area), circularity, xError and size
deviation, and the calibration message, sample count and paste lines.

**Caveats:** watch the FPS and the Control Hub loop time. Manual exposure may be
refused by the camera (the note says so). Only POLLEN can ever be found, because
the camera can't see colour (G408, see `Vision/DETAILS.md`).

## V2LedTuning

**TUNING ONLY.** goBILDA Prism status LEDs (`Leds.PrismLeds`). **LEDs only**: no
drivetrain, no mechanism, **no Dashboard** (a unit test checks this). Runs in INIT
and after Start (LEDs are not an actuator). LEDs go off (black) when it stops.
Compiles; **NOT verified on hardware.**

| Control (gamepad 1) | Action |
|---|---|
| Dpad right / left | Next / previous state from `LedStatus.examples()` (13 states: OFF, idle and not-configured for both alliances, INTAKE 1-3, FULL, SHOOT, READY, OVERRIDE, FAULT) |
| Dpad up / down | Brightness ±10, from 0 up to the `PrismLeds.BRIGHTNESS` cap (50) |
| Square | Start / stop the **one-minute loop-time test** |

**Telemetry:** Prism status (`not configured (prism)` if missing), `LED_COUNT` in
the code vs `getNumberOfLEDs()` from the device, the current state, brightness, the
**result of the last I2C send** (OK / FAILED with the error, and its time in ms),
the total sends, and the loop test.

**Loop-time test (the cost of the Prism):** for 60 s the state changes every
1 s (`AUTO_CYCLE_SEC`, 1 Hz: under the 5 Hz limit). It records the loop count,
mean and max loop time, and the number of sends with their mean and max time.
Compare the mean loop time with the max send time: in TeleOp a send only
happens when the state changes (at most every 0.25 s).

**Steps:** robot on blocks; check every state's colour and fill; check that
`getNumberOfLEDs()` matches `LED_COUNT` (24, UNVERIFIED); pick a brightness that
drivers can see without glare (write it down: `PrismLeds.BRIGHTNESS` is the
cap); run the loop test and write the numbers in `BUILD_DAY_CHECKLIST.md` A.7.
Don't press the Dpad fast: manual presses aren't rate-limited (R202.J, 5 Hz).

## V2FieldCentricTest ("Tune: V2 Field Centric")

**TUNING ONLY, drivetrain only.** The match drivetrain stays **robot-centric**; this test only
lets you compare. It is NOT wired into V2TeleOp. No FTC Dashboard. Compiles; the rotation math
is unit-tested (`Utils/DriveLogic.FieldCentricMath`, `FieldCentricMathTest`); source-text tested
(`FieldCentricAndLowerMechSourceTest`); **NOT verified on hardware.**

How it works: the stick vector is rotated by the **negative** of the heading (gm0 formula,
`rotX = x·cos(−h) − y·sin(−h)`, `rotY = x·sin(−h) + y·cos(−h)`), then the **existing**
robot-centric `Drivetrain.drive(y, x, rx)` is called. `Drivetrain` is not changed.

Heading source (shown on telemetry):
1. **Pinpoint** (`robot/Pinpoint`, public API only) if `pinpoint` is in the configuration.
   `Pinpoint.init()` resets its position and IMU, so keep the robot **still during INIT**.
2. Otherwise the **Control Hub IMU** (`IMU_NAME = "imu"`, UNVERIFIED), but only if
   `IMU_LOGO` and `IMU_USB` are set. Both are **null (unset)** today.
3. Otherwise **NONE**: field-centric **refuses to run** (zero motion, `FIELD-CENTRIC REFUSED`
   on telemetry). Robot-centric still works.

| Constant | Value | Meaning |
|---|---|---|
| `POWER_SCALE` | 0.3 | Stick scale (UI choice for a slow test, not a robot value). Invalid = no motion. |
| `IMU_NAME` | `"imu"` | UNVERIFIED (SDK default name; not in V2ConfigCheck's list). |
| `IMU_LOGO`, `IMU_USB` | null | Control Hub mounting, UNVERIFIED / unset = IMU not used. |

Controls (gamepad 1): left stick = drive / strafe, right stick X = turn (as V2 Drive Only).
**Triangle = zero the heading** (stores the current heading as an offset; the hardware is
**never** reset by this button). **Cross = toggle FIELD / ROBOT-centric** (starts in FIELD).
Telemetry: mode, heading in degrees (zeroed), heading offset, source, scale, the `drive()` values.

What to check (robot on the floor, open space, hand on STOP, after B.1 passes):
- [ ] Point the robot at "forward", press **Triangle**: heading reads ~0.
- [ ] FIELD mode, push the left stick forward: the robot drives forward.
- [ ] Turn the robot ~90° (right stick or by hand): heading reads about ±90. Push forward again:
      the robot must still move toward the **original** forward (it strafes).
- [ ] Turning left (CCW) should make the heading go **positive**. If it goes negative, or the robot
      moves the wrong way after turning, the heading sign is wrong for this formula: write it down,
      don't patch it here.
- [ ] Cross to ROBOT mode: forward is the robot's own front again (compare).

## V2LowerMechTest ("Tune: V2 Lower Mechanisms")

**TUNING ONLY, DELETABLE** (a quick hand test; nothing depends on it). Intake motor, transfer motor
and the two flower-wedge servos **only**: no drivetrain, turret, shooter, vision or LEDs (checked by
`FieldCentricAndLowerMechSourceTest`). No FTC Dashboard. Compiles; **NOT verified on hardware.**

Uses the existing names (`intake` via `BringUpLogic.ProtectedNames.INTAKE`, `TransferMotor.NAME`,
`Wedge.LEFT_NAME` / `RIGHT_NAME`) and copies their wiring (intake: no direction, as `robot/Intake`;
transfer: `TransferMotor.DIRECTION`; wedge: `Wedge.LEFT_DIRECTION` / `RIGHT_DIRECTION`). Each device
is optional: a missing one shows `not configured, skipped`. Nothing moves in INIT (G403).

| Constant | Value | Meaning |
|---|---|---|
| `POWER_CAP` | 0.3 | UNVERIFIED placeholder (low UI choice). Invalid = motors send 0. |
| `TRIGGER_THRESHOLD` | 0.5 | Trigger counts as held above this. |
| `SERVO_STEP` | 0.01 | Wedge step per press. |
| `LEFT_START_POS`, `RIGHT_START_POS` | NaN | Where each wedge servo **physically** is now. NaN = that servo is locked (no guessed jump). |

Controls (gamepad 1, after Start):
- Hold **RB** = intake forward, hold **LB** = intake reverse (release = stop, both = stop).
- Hold **RT** = transfer forward, hold **LT** = transfer reverse.
- **Dpad up / down** = both wedge servos ± `SERVO_STEP` (one step per press, position on telemetry).
- **Dpad left / right** = wedge to the **saved** UP / DOWN positions in `Intake.Wedge` (checked with
  `WedgeLogic.outputFor`), only if saved (all four measured on the robot 12/20).

What to check: each motor runs only while its button is held and stops on release; + moves balls
in / toward the shooter (else note it, see `BUILD_DAY_CHECKLIST.md` B.2 / B.3); the wedge moves a
small step per press and never hits a stop. Per-side wedge trim and paste lines: use **Tune: V2 Wedge**.
