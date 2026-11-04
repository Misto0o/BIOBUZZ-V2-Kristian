# tuning/

> **TUNING ONLY.** OpModes for measuring and tuning values on the robot. They
> are not match code. This is the **only** place new V2 code uses FTC
> Dashboard (robot classes and match OpModes use plain telemetry).

| OpMode (Driver Station name) | Class | Status |
|---|---|---|
| **Tune: V2 Ball Sensors** (group `Tuning`) | `V2BallSensorTuning` | Compiles; **NOT verified on hardware.** |
| **Tune: V2 Shooter Data** (group `Tuning`) | `V2ShooterDataCollection` | Compiles; **NOT verified on hardware.** |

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
