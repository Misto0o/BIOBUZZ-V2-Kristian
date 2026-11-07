# tuning/

> **TUNING ONLY.** OpModes for measuring and tuning values on the robot. They
> are not match code. This is the **only** place new V2 code uses FTC
> Dashboard (robot classes and match OpModes use plain telemetry).

| OpMode (Driver Station name) | Class | Status |
|---|---|---|
| **Tune: V2 Ball Sensors** (group `Tuning`) | `V2BallSensorTuning` | Compiles; **NOT verified on hardware.** |
| **Tune: V2 Shooter Data** (group `Tuning`) | `V2ShooterDataCollection` | Compiles; **NOT verified on hardware.** |
| **Tune: V2 Turret** (group `Tuning`) | `V2TurretTuning` | Compiles; logic unit-tested; **NOT verified on hardware.** |
| **Tune: V2 Wedge** (group `Tuning`) | `V2WedgeTuning` | Compiles; logic unit-tested; **NOT verified on hardware.** |

---

## V2BallSensorTuning

Adapted from the old robot's `Utils/SensorColor`, without the Spindexer
dependency or the purple/green color ranges. Use it to choose
`BallSensors.SENSOR1_THRESHOLD_IN`, `SENSOR2_THRESHOLD_IN` and `GAIN` (see
[`robot/README.md`](../robot/README.md)).

**Moves nothing.** It gets only the four color sensors (names from
`BallSensors.NAMES`: entry A/B, top A/B), each in its own try/catch, so a
missing sensor shows `not configured (...)` and the others still work.
Readings start during init.

**Shown for each sensor:** distance (inches; the SDK reports 0.25–6.0, and 6.0
when it sees nothing), raw hue / saturation / value and gain.

**Shown for each position (entry pair, top pair):** the combined distance for
both `ANY` and `ALL` with the combiner status, whether the current position
threshold would call it "present" (or `threshold unset`), which mode the robot
uses (`BallSensors.COMBINE_MODE`), the captured empty and ball min/max, and a
suggested threshold. Also the loop time in ms, to see what the 4 sensor reads
cost (**check it on the robot**; each sensor needs its own I2C bus, see
`robot/README.md`).

### Controls (gamepad 1)

| Control | Action |
|---|---|
| Left bumper | Select entry sensor A / B for the gain buttons |
| Right bumper | Select top sensor A / B for the gain buttons |
| Cross / Triangle | Selected entry sensor gain +0.1 / −0.1 per press (never below 1) |
| Circle / Square | Selected top sensor gain +0.1 / −0.1 per press (never below 1) |
| Hold Dpad up / down | Capture entry pair **empty** / **ball** readings (both sensors) |
| Hold Dpad left / right | Capture top pair **empty** / **ball** readings (both sensors) |
| Options | Clear all captures |

The gain starts at whatever the sensor reports (`getGain()`); it isn't set by
the code until you press a gain button. The old robot used gain 2 (reference
only). Gain changes last only while this OpMode runs.

### How to pick a threshold
1. Configure all four sensors on the robot as **REV Color Sensor V3** with the
   names above (or change the names in `BallSensors`).
2. Run **Tune: V2 Ball Sensors**. Adjust the gain if needed.
3. With **no ball** at the intake entry, hold **Dpad up** for a few seconds.
   Move a ball around where it really passes and hold **Dpad down**. Both
   entry sensors are captured together (invalid readings skipped), because
   they share one threshold. Repeat for the top pair with Dpad left / right.
4. If it shows a **suggested threshold** (the midpoint between the largest
   ball reading and the smallest empty reading), copy it into
   `BallSensors.SENSORx_THRESHOLD_IN` and the gain into `BallSensors.GAIN`.
   If it shows **OVERLAP**, distance alone can't tell empty from ball at that
   spot: move the sensor or try another gain.
5. Re-check with the real balls, lighting and robot. The suggestion is a
   starting point only (**UNVERIFIED**).

The suggestion math is `Utils/ThresholdCapture` (unit-tested).

---

## V2ShooterDataCollection

> **TUNING ONLY.** Compiles; **NOT verified on hardware.** Uses FTC Dashboard.

Adapted from the old robot's `tuning/DataCollection`, without the spindexer,
flick, rescan and dwell code. Use it to collect the V2 shot tables: **distance →
flywheel speed** and **distance → hood position**, printed as lines to paste
into `Utils/ShooterLogic.ShotTables` (`loadSpeed` / `loadHood`).

**Dashboard values** (`V2ShooterDataCollection` on the Dashboard config page).
**All start at NaN**, so nothing spins until you type values in:

| Value | Meaning |
|---|---|
| `targetTps` | Flywheel speed, ticks/s. The old robot started at 1000 (reference only). |
| `hoodPos` | Hood servo position 0–1, clamped to `Hood.MIN_POS` / `MAX_POS`. |
| `distanceIn` | **Tape-measured** distance from the turret pivot to the target, inches. If NaN, the odometry distance is used (below). |
| `bangBandTps`, `readyTolTps`, `dropTolTps`, `readyHoldSec` | `FlywheelController` settings. With any of the band / ready values NaN the flywheel stays off or never reaches READY. Values found here go into V2TeleOp later (Part 4). |

Changing `targetTps` or a controller setting rebuilds the controller, which
resets READY. Invalid settings (e.g. `dropTolTps < readyTolTps`) show
`invalid settings: ...` and keep the flywheel at power 0.

**What it uses:** `Drivetrain`, `Pinpoint`, `ShooterHardware.Flywheel` /
`Hood`, `Intake`, `IntakeHardware.TransferMotor` / `Gate`, and
`Utils/ShooterLogic` (`FlywheelController` with a one-point table, `ShotLog`).
**The turret is not used** (not initialized, no power): aim with the robot
heading. Each part is optional: a missing one shows `not configured (...)`.

**Safety:** init sends power 0 only and no servo position (G403). The hood only
moves after Start and only once `Hood.MIN_POS` / `MAX_POS` are set (**measure
those first**, inside the gear-contact range, never into the hard stop). Feeding
is only allowed while the flywheel is READY. With today's placeholders the
transfer (`POWER` NaN) and gate (positions NaN) send nothing.

### Controls (gamepad 1)

| Control | Action |
|---|---|
| Init: Dpad up / down | Alliance BLUE / RED (for the odometry distance) |
| Sticks | Drive (robot-centric) |
| Left bumper | Toggle our up CELL (same as V2TeleOp) |
| Right bumper | Flywheel on / off |
| Square (hold) | Feed: gate open + transfer forward, **only while READY** |
| Right trigger (hold) | Intake on |
| Cross | Log a point (only when READY, `distanceIn` set and a hood position actually sent). Rumbles twice. |
| Triangle | Undo the last logged point |
| Circle | Kill: flywheel off, feed stops |

One rumble when the flywheel becomes READY (as on the old robot).

**Telemetry:** flywheel status, target, motor 1 / motor 2 speed, average, RPM,
power, encoder-mismatch warning; hood sent position (or why nothing was sent);
feed parts; distance and Pinpoint pose; loop time; and the logged points as
`S#: t.addPoint(dist, tps);` and `H#: t.addPoint(dist, hood);`.

**Distance (Stage F5): same as V2TeleOp.** The odometry distance uses the same
helper, pivot offset and target as V2TeleOp: `TurretAim.distanceToUpCellIn`
(`Utils/TurretAiming`) with `TurretServos.PIVOT_FORWARD_IN` / `PIVOT_LEFT_IN`
(`robot/TurretHardware`) and `HiveTargets.createV2()` (`Utils/TurretAiming`), for the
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
not restored. The logging logic is `Utils/ShotLog` (unit-tested).

### How to collect a point
1. Measure and set `Hood.MIN_POS` / `MAX_POS` in `robot/ShooterHardware.java`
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
encoder ratio, `ENCODER_SIGN`, the three `SERVO_DIRECTIONS`, and the PD gains.
It prints lines to paste into `robot/TurretHardware.TurretServos` (`MIN_DEG`,
`MAX_DEG`, `ENCODER_SIGN`, `SERVO_DIRECTIONS`, `KP`, `KD`, `MAX_POWER`) and
`Utils/TurretControl.TurretEncoderTracker` (`HOME_ANGLE_DEG`). The old robot's
`tuning/TestTurret` gave the idea of recording limits with the dpad and a
power-off mode for pushing by hand. No code was copied.

**Directions.** Turret angles are degrees, **counter-clockwise (CCW) positive as
seen from ABOVE the robot**, with 0 = robot forward. "LEFT" means turned CCW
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
(the real PD controller, GAINS mode) from `Utils/TurretControl`. All new logic
is in `Utils/TurretTuning` (unit-tested): `LimitGuard`, `JogRamp`,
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
   both limits recorded and `LIMIT_MARGIN_DEG` set; **the all-three direction
   test passed this session** (otherwise `DIRECTION NOT VERIFIED`); both runaway
   thresholds set; and no RUNAWAY trip. A per-servo result of DECREASED also
   cancels the pass until the all-three test is run again.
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
| Init / HAND | Hold Cross `HOME_HOLD_SEC` | Home at `HOME_ANGLE_DEG` (turret parked facing robot-forward). No power. |
| Init / HAND | Dpad ← / → | Record the LEFT / RIGHT limit at the current angle (only while homed). |
| Init / HAND | Share | Clear both limits. |
| HAND | — | Power 0 always: push the turret by hand and read the angle. |
| JOG | Left stick X | Jog. Stick right = turret CW from above (angle decreasing). Never past a limit. |
| DIR TEST | Triangle | All-three test: `DIR_TEST_POWER` to all servos, then report INCREASED / DECREASED / NO_MOVEMENT. |
| DIR TEST | Square | Per-servo test of the selected servo, the others at 0. **Only after the all-three test passed.** Same limits and aborts. |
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
margin). The directions include this session's suggested flips.

### How to tune
1. Set the robot config names to match `TurretServos.SERVO_NAMES` /
   `ENCODER_NAME` (or change those and this OpMode together).
2. Init. Park the turret by hand facing robot-forward and **hold Cross** to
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
   press **Triangle**. On DECREASED, flip all three `SERVO_DIRECTIONS` (if step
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

---

## V2WedgeTuning

> **TUNING ONLY.** Compiles; logic unit-tested; **NOT verified on hardware.**
> Uses FTC Dashboard.

Stage H. Use it to find the four flower-wedge positions. It prints them as
lines to paste into `robot/Wedge` (`LEFT_UP`, `LEFT_DOWN`, `RIGHT_UP`,
`RIGHT_DOWN`). It uses `robot/Wedge` (`setPositions`) and `Utils/WedgeLogic`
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
6. Paste the four lines into `robot/Wedge`.
