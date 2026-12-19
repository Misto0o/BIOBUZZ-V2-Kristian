# Utils/

Small helper classes with no hardware of their own (pure logic: no `com.qualcomm` or
`android` imports; `MatchRuleSourceTest` checks this).

## File layout (Utils merge)

Utils is consolidated into **8 files**. Each former file's class is kept, with the **same
name and unchanged code**, as a `public static` nested class of its group file, so a search
for a class name still finds it. Inside each group file a banner comment with a TITLE (e.g.
`TURRET AIMING   (was Utils/TurretAiming.java)`) starts each former file.

| File | Nested classes (former file in brackets where it moved) |
|---|---|
| `TurretLogic.java` | `TurretAiming` (`TurretAim`, `HiveTargets`, `TurretTargetSelector`), `TurretControl` (`RawAngleSource`, `PowerOutput`, `TurretEncoderTracker`, `TurretController`, `GuardConfig`, `GuardStatus`, `TurretLoop`), `TurretTuning` (`LimitGuard`, `JogRamp`, `RunawayDetector`, `StallDetector`, `DirectionTest`, `DirectionStatus`, `StepResponse`, `HoldButton`, helpers). [were `TurretAiming.java`, `TurretControl.java`, `TurretTuning.java`] |
| `IntakeLogic.java` | `BallPassCounter`, `BallCounter`, `GateLogic`, `IntakeTransferController`, `SensorPairCombiner`, `WedgeLogic` [was `WedgeLogic.java`]. |
| `ShooterLogic.java` | `DistanceTable`, `ShotTables`, `FlywheelController`, `HoodSelector`, `CycleResult` / `cycleStep`, `ShotLog` [was `ShotLog.java`], `ThresholdCapture` [was `ThresholdCapture.java`], legacy DECODE `Interpolator` [was `Interpolator.java`; used only by the legacy `robot/Turret.java`]. |
| `DriveLogic.java` | `DriftFilter`, `MovingShot`, `FieldCentricMath` [were `DriftFilter.java`, `MovingShot.java`, `FieldCentricMath.java`]. |
| `RobotLogic.java` | `RobotMode`, `LedStatus`, `BringUpLogic` [were `RobotMode.java`, `LedStatus.java`, `BringUpLogic.java`]. |
| `ShooterTables.java` | Legacy DECODE `ShooterTables` (top-level class, empty tables). Nested in `ShooterLogic` by the Utils merge, then moved back to its own file (no behavior change) because V2 distance/speed points will be added to it. Used only by the legacy `robot/Turret.java`. |
| `FloorVision.java` | Unchanged (floor camera logic). |
| `Aliance.java` | Unchanged. Kept as its own file because `Vision/Limelight.java` (not edited in the merge) imports `Utils.Aliance`. |

Code imports the nested class and then uses the short name as before, e.g.
`import org.firstinspires.ftc.teamcode.Utils.TurretLogic.TurretControl.TurretLoop;` or
`import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;` then
`BringUpLogic.flipDirection(...)`. The class table and sections below use the short names.

| Class | What it is | Status |
|---|---|---|
| `Aliance` | Which alliance we're on: `BLUE` or `RED`. | Ready to use. |
| `ShooterLogic.Interpolator` | A lookup table that estimates a value at any (x, y) field position. | Ready to use. |
| `ShooterTables` | Fills Turret's lookup tables (own file `ShooterTables.java`). | **Empty old-robot scaffolding.** |
| `TurretLogic.TurretAiming.TurretAim` | V2 turret aiming math (angle, distance, reachable angle). | Math only, unit-tested. **NOT verified on the robot.** |
| `TurretLogic.TurretAiming.HiveTargets` | V2 target selector: which HIVE CELL is up, and its target point. | Logic only, unit-tested. **NOT verified on the robot.** |
| `TurretLogic.TurretControl.RawAngleSource` | Interface: "give me the raw encoder angle (0–360)", any sensor. | Interface only. Implemented by `robot/TurretHardware.AnalogTurretEncoder`. |
| `TurretLogic.TurretControl.TurretEncoderTracker` | V2 turret angle from a geared absolute encoder (turn counting + homing). | Logic only, unit-tested. **NOT verified on the robot.** |
| `TurretLogic.TurretControl.TurretController` | V2 turret PD controller with software limits. | Logic only, unit-tested. Gains **UNTUNED**. **NOT verified on the robot.** |
| `TurretLogic.TurretControl.PowerOutput` | Interface: "send this power" (implemented by hardware). | Interface only. |
| `TurretLogic.TurretControl.TurretLoop` | One V2 turret control loop: read → track → guard → control → output. Review Fix 3 added the runaway / stale guard (`GuardConfig`, `GuardStatus`). | Logic only, unit-tested. **NOT verified on the robot.** Used by `robot/TurretHardware.TurretServos`. |
| `RobotLogic.RobotMode` | `INTAKE` or `SHOOT`. Shared by `teleop/V2TeleOp` and `TurretTargetSelector`. | Ready to use. |
| `TurretLogic.TurretAiming.TurretTargetSelector` | V2: decides the turret target this loop and a status saying why (or why not). | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp`. |
| `IntakeLogic.BallCounter` | V2 (ball-count rework): ball count from the digital entry beam (+1, reverse −1, stuck fault) and 1–4 exit sensors (−1 only with the gate open / SHOOT, double-sensor merge, drift fix), clamped 0..4 (G407). | Logic only, unit-tested (`BallCounterTest`). **NOT verified on the robot.** Used by `teleop/V2TeleOp` (through `IntakeTransferController`) and `tuning/V2BallSensorTuning`. |
| `IntakeLogic.BallPassCounter` | V2: debounced ball counter for the old distance entry sensor (max 4). | Logic only, unit-tested. **No longer used by the robot** (REV sensors removed); kept for the controller's distance path, which the gate / transfer / shooter tests still use. |
| `IntakeLogic.GateLogic` | V2: ball gate OPEN/CLOSED from mode, time and shooterReady. | Logic only, unit-tested. **NOT verified on the robot.** Since 12/2026 `IntakeTransferController` uses it **only to time the SHOOT-entry delay**; the gate follows the fire condition. |
| `IntakeLogic.IntakeTransferController` | V2: one loop of intake / transfer / gate decisions with a status, and **the one gate / transfer interlock** (12/2026). | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp`, `tuning/V2ShooterDataCollection`, `tuning/V2MechanismTest` (SEQUENCE). |
| `IntakeLogic.SensorPairCombiner` | V2: combines two distance readings at one position into one distance (ANY / ALL). | Logic only, unit-tested. **No longer used by any OpMode** (the four REV Color Sensor V3 were removed in the ball-count rework). Kept with its tests. |
| `ShooterLogic.DistanceTable` | V2: 1D distance → value table (linear, clamped). Lookups never throw. | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp` and the tuning OpMode. |
| `ShooterLogic.ShotTables` | V2: flywheel speed and hood tables by distance. | **Empty until collected on V2.** |
| `ShooterLogic.FlywheelController` | V2: bang-bang flywheel control + ready detector with status. | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp` and `tuning/V2ShooterDataCollection`. |
| `ShooterLogic.HoodSelector` | V2: hood position from the table, clamped; NaN = send nothing. | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp`. |
| `ShooterLogic.ShotLog` | V2: logged shot points, printed as lines to paste into `ShotTables`. Own file from Stage F5 until the Utils merge, which nested it back in `ShooterLogic` (no behavior change). | Logic only, unit-tested. Used by `tuning/V2ShooterDataCollection`. |
| `ShooterLogic.ThresholdCapture` | V2: collects empty/ball distance samples and suggests a "ball present" threshold. | Logic only, unit-tested. **No longer used by any OpMode** (it served the REV color sensors, removed in the ball-count rework). Kept with its tests. |
| `IntakeLogic.WedgeLogic` | V2 flower wedge (Stage H): `WedgeToggle` (edge-detected toggle, UNKNOWN until the first press after Start), `WedgeState`, `outputFor` (a position per servo or nothing), tuning helpers. | Logic only, unit-tested. **NOT verified on the robot.** Used by `robot/Wedge`, `teleop/V2TeleOp`, `tuning/V2WedgeTuning`. |
| `RobotLogic.BringUpLogic` | Bring-up tool logic (Stage J): `ProtectedNames`, `DriveCheck`, `PushTest`, `encoderPair`, `speedAllowed`, `CoastTimer`, `Tally`, helpers. | Logic only, unit-tested. **NOT verified on the robot.** Used by the 4 bring-up OpModes in `tuning/`. |
| `DriveLogic.MovingShot` | V2 shoot-on-the-move aiming (review run, Stream 1): `compute` (virtual aim point, effective distance, status), `Config` / `V2Config` (all NaN / off), `VelocityEstimator`, turret-rate feasibility. | Logic only, unit-tested. **NOT verified on the robot. Not wired into any OpMode.** |
| `DriveLogic.DriftFilter` | Pinpoint drift filter (review run, Stream 2): `AxisFilter`, `PoseFilter`, `Config` / `V2Config` (all NaN), and the drift-logger statistics (`WindowAverager`, `randomWalkSigma` (corrected for window averaging, Fix 1), `randomWalkSigmaRaw`, `lagSigma`, `lagSigmaCorrected`, `windowAverageBias`, `RunningStats`). | Logic only, unit-tested. **NOT verified on the robot. Not wired into anything.** Statistics used by `tuning/V2DriftLogger`. |
| `TurretLogic.TurretTuning` | V2 turret tuning logic (Stage G): `LimitGuard`, `JogRamp`, `RunawayDetector`, `StallDetector` (review Fix 3), `DirectionTest`, `DirectionStatus`, `StepResponse`, `HoldButton`, `measuredRatio`, `adjust`, `pasteLines`. | Logic only, unit-tested. **NOT verified on the robot.** Used by `tuning/V2TurretTuning`; `RunawayDetector` and `StallDetector` also by `TurretLoop` (review Fix 3). |
| `RobotLogic.LedStatus` | Status-LED logic: `desired(Inputs)` by priority (fault > override > ready > SHOOT > FULL > INTAKE fill count/4 > not-configured > idle in alliance colour), `isFault`, `Selector` (anti-flicker + rate limit, same object when unchanged), `State` / `Look` / `Pattern`, `examples()`. | Logic only, unit-tested (`LedStatusTest`). **NOT verified on the robot.** Used by `robot/PrismLeds`, `teleop/V2TeleOp`, `tuning/V2LedTuning`. |
| `FloorVision` | Floor camera logic (ThriftyCam, POLLEN by brightness): `Target` (x, y, radius, area, circularity, xError), brightness / area / circularity filters, `select` and `nearest` (largest radius), `xError`, `distanceFromRadius` / `radiusCalibration`, `pixelToFloor` (`FloorPoint`), `sameSetting`; noise filters `SizeByRow` (radius = a + b·y fit), `Persistence` (N of M frames), and `filter` (`Selection` with per-filter reject counts). | Logic only, unit-tested (`FloorVisionTest`). **NOT verified on the robot.** Used by `Vision/ThriftyCam` and `tuning/V2CameraTuning`. Not wired into any match OpMode. |
| `DriveLogic.FieldCentricMath` | Field-centric stick math for the **tuning** test only: `rotate` (by −heading, gm0 formula), `fieldCentricCommand` / `robotCentricCommand` (scaled `{y, x, rx}` for `Drivetrain.drive`), `zeroedHeadingRad` (offset zero, wrapped), `wrapRad`, `validScale`. NaN heading / stick / invalid scale = zero motion. | Logic only, unit-tested (`FieldCentricMathTest`: 0, 90, 180, −90 degrees, NaN). **NOT verified on the robot.** Used only by `tuning/V2FieldCentricTest`; the match drivetrain stays robot-centric. |


**V2 turret file layout.** All V2 turret logic is in `TurretLogic.java`:
`TurretAiming` (`TurretAim`, `HiveTargets`, `TurretTargetSelector`), `TurretControl`
(`RawAngleSource`, `PowerOutput`, `TurretEncoderTracker`, `TurretController`, `TurretLoop`)
and `TurretTuning`, each a static nested class (merged with no behavior change).

---

## Aliance (own file `Aliance.java`)

An enum with two values, `Aliance.BLUE` and `Aliance.RED`. Code that behaves
differently per alliance (aiming targets, AprilTag IDs) takes one of these.

**Gotcha:** the name is misspelled (`Aliance`, one "l"), and code must use it
exactly as spelled.

---

## Interpolator (legacy; in `ShooterLogic.java`)

A 2D lookup table. You add measured points (x, y → value), then ask for the value
at any (x, y). It's used for things like "at this spot on the field, what
shooter speed works?"

**Key methods**
- `addPoint(x, y, value)`: add one measured point.
- `get(x, y)`: estimate the value at (x, y). It takes the **4 closest points**
  and averages them, giving closer points much more weight (inverse distance
  squared). If (x, y) is almost exactly on a point, it returns that point's value.

**Gotchas**
- `get()` **throws `IllegalStateException`** if no points have been added.
- The class comment says "Nearest Neighbor". That's out of date: it's the
  weighted 4-point average described above.
- It sorts every point on each `get()` call. That's fine for small tables.

---

## ShooterTables (legacy; own file `ShooterTables.java`)

> **Status: old-robot scaffolding, currently empty.** The old robot's data points
> were removed. Points are to be re-collected for V2.

Four static methods each fill one `Interpolator` (`ShooterLogic.Interpolator`) for `robot/Turret`:
`loadBlueShooter`, `loadBlueHood`, `loadRedShooter`, `loadRedHood`.
Each method currently contains only a comment, so they add nothing.

**Gotcha:** because these tables are empty,
`Turret.distanceToVelocity()` and `Turret.distanceToPosition()` throw an
exception until points are added.

---

## TurretAim (in `TurretLogic.java` (`TurretAiming`))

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
- Output turret angle is **relative to robot forward**, degrees,
  counter-clockwise positive, in **(-180, 180]**. A target directly behind
  returns +180.
- No encoder or motor mapping here (the old robot's parked angle of 270° is
  not used). That belongs to the hardware stage.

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

---

## HiveTargets (in `TurretLogic.java` (`TurretAiming`))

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

---

## V2 turret angle and control (Stage C, Part 1; all in `TurretLogic.java` (`TurretControl`))

> **Status: logic only.** `TurretEncoderTracker` and `TurretController` are
> unit-tested on a PC (`TurretEncoderTrackerTest`, `TurretControllerTest`).
> **NOT verified on the robot.** No hardware wrapper or OpMode uses them yet.

V2 turret hardware (from the team): 3 continuous-rotation servos driven with
the same power, and an absolute encoder on a **100T : 16T** pulley, so the
encoder turns **6.25 times per turret turn**. The encoder's sensor type is
**not confirmed**, so the math only takes plain degree values.

Angles everywhere: degrees, **counter-clockwise positive, 0 = robot forward**
(the same convention as `TurretAim`).

### RawAngleSource

A one-method interface, `readRawDegrees()`, returning the encoder angle (0–360),
or NaN if unavailable. The hardware wrapper (Stage C Part 2) will implement it
for the real sensor.

### TurretEncoderTracker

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
  - `HOME_ANGLE_DEG = 0.0`: turret facing robot-forward (the intake side).
    **UNVERIFIED.**
- `isHomed()`, `getTurretAngleDeg()` (NaN until homed), `getUnwrappedEncoderDeg()`.

**Gotchas**
- If the encoder moves more than 180° between two `update()` calls (28.8° of
  turret at 6.25:1), the count goes wrong. Keep loops fast and call it every loop.
- The angle is continuous, not wrapped: it can go past ±180 if the limits allow.
- After a power cycle or code restart, home again.

### TurretController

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

### AUTO → TELEOP handoff (snapshot / restore)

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

### PowerOutput and TurretLoop (Stage C Part 2)

> **Status: logic only, unit-tested (`TurretLoopTest`). NOT verified on the
> robot.** Used by `robot/TurretHardware.TurretServos`, which `teleop/V2TeleOp` uses (Stage D).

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

### TurretTargetSelector (in `TurretLogic.java` (`TurretAiming`)) and RobotMode (Stage D)

> **Status: logic only, unit-tested (`TurretTargetSelectorTest`, every
> status). NOT verified on the robot.** Used by `teleop/V2TeleOp`.

`RobotMode` is a plain enum: `INTAKE`, `SHOOT`.

`TurretTargetSelector.select(mode, robotX, robotY, robotHeadingDeg, alliance,
hive, pivotForwardIn, pivotLeftIn, minDeg, maxDeg, currentDeg, homed)` returns a
`Result` with a `status` and a `targetDeg` (NaN when there is no target). It
uses `TurretAim.aimAngleDeg` and `TurretAim.chooseReachable`. Checks run in
this order and the first match wins:

| # | Condition | Status | `targetDeg` |
|---|---|---|---|
| 1 | mode is INTAKE | `PARKED` | `TurretEncoderTracker.HOME_ANGLE_DEG` |
| 2 | not homed, or current angle NaN | `NOT_HOMED` | NaN |
| 3 | a limit is NaN/infinite, or min > max | `LIMITS_UNSET` | NaN |
| 4 | a pivot offset is NaN/infinite | `PIVOT_UNSET` | NaN |
| 5 | the up CELL's point is unset, or the pose isn't finite | `NO_TARGET` | NaN |
| 6 | no candidate angle fits the limits | `UNREACHABLE` | nearest limit |
| 7 | otherwise | `OK` | reachable aim angle |

- The aim point only ever comes from `HiveTargets`, so it never aims at (0, 0)
  or a guessed value.
- `PARKED` doesn't require homing; the turret loop still sends 0 power while
  unhomed, so nothing moves.
- `UNREACHABLE` returns the nearest limit (not NaN) so the turret waits at the
  edge instead of getting 0 power and drifting.
- A null mode, alliance or `hive` throws `IllegalArgumentException`.

### Open assumptions (all UNVERIFIED for V2)
- Encoder sensor type (analog or other) and its direction (`sign`).
- Software limits `minDeg` / `maxDeg`: unknown; leave NaN until measured.
- Home angle and home position (`HOME_ANGLE_DEG = 0.0`, robot-forward).
- Gains `kP`, `kD`, `maxPower`.
- Handoff `toleranceDeg` (encoder degrees).
- Turret pivot offset (forward/left inches), placeholders in `teleop/V2TeleOp`.

### Old robot reference only (DECODE, single DC motor + 1:1 analog encoder)
Not used as defaults. Values from the old `robot/Turret.java`:
`turretKp = 0.05`, `turretKd = 0.005` (D per loop, not per second),
`maxPower = 0.4`, `turretOffSet = 340`, parked angle `270`, limits `80`–`350`.
The old `Subsystems.md` disagrees with that code (`0.03` / `0.002` / offset `350`).
The old robot had a different actuator and no gear ratio, so none of these
transfer directly.

**Run the tests:** `./gradlew :TeamCode:testDebugUnitTest`

---

## V2 intake, transfer and gate logic (Stage E Part 1; all in `IntakeLogic.java`)

`BallPassCounter`, `GateLogic` (with `GateCommand`) and `IntakeTransferController`
live in `IntakeLogic.java` as static nested classes (merged with no behavior
change). Import them as e.g.
`org.firstinspires.ftc.teamcode.Utils.IntakeLogic.IntakeTransferController`
and `org.firstinspires.ftc.teamcode.Utils.IntakeLogic.GateLogic.GateCommand`.
`ThresholdCapture` stays in its own file.

> **Status: logic only, unit-tested (`BallPassCounterTest`, `GateLogicTest`,
> `IntakeTransferControllerTest`, `SensorPairCombinerTest`, `BallCounterTest`). NOT verified on the robot.** Used by
> `teleop/V2TeleOp` (Stage E Part 4) with the `robot/` hardware classes.

> **Ball-count rework:** the four REV Color Sensor V3 are **removed**. V2 TeleOp
> now counts with **`BallCounter`** (digital entry beam + exit sensors, below) by
> setting `Config.digitalCounter`. The distance path described next
> (`BallPassCounter`, `SensorPairCombiner`, `sensor1/2…`) is unchanged and still
> unit-tested, because the gate / transfer / fire-override / shooter-cycle tests
> drive the controller through it; no OpMode uses it any more.

### BallCounter (ball-count rework)
Pure logic, unit-tested (`BallCounterTest`); **NOT verified on the robot.**
Sensors (read by `robot/IntakeHardware.BallSensors` as **digital channels**, never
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

### BallPassCounter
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

### GateLogic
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

### IntakeTransferController
Built from a `Config` (public fields). Unknowns default to **NaN = unset**:

| Field | Default | Meaning |
|---|---|---|
| `digitalCounter` | null | Ball-count rework: non-null = count with `BallCounter` from `Inputs.digital` (V2 TeleOp sets it from `BallSensors.counterConfig()`); the distance fields below are then ignored. |
| `sensor1ThresholdIn`, `sensor2ThresholdIn` | NaN | Distance path only. "Ball present" distance, inches. UNVERIFIED. |
| `presentDebounceSec`, `absentDebounceSec` | NaN | Counter debounces. UNVERIFIED. |
| `emptyDebounceSec` | NaN | Sensor 2 must read empty this long. UNVERIFIED. |
| `runOnSec` | 0.0 | Transfer keeps running after the intake auto-stops. Team default, UNVERIFIED. |
| `gateOpenDelaySec` | 0.0 | Gate delay after entering SHOOT. UNVERIFIED. |
| `requireShooterReady` | false | Default false. `teleop/V2TeleOp` sets it from `ShooterLogic.requireShooterReady(...)` (true when the flywheel is configured, or when it isn't and `FEED_WITHOUT_SHOOTER` is false; Stage F Part 4 / F5). |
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

#### Gate / transfer sequence and interlock (12/2026)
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
> gets power 0 **on that same loop** (`ShooterLogic.cycleStep`). If the hold time is
> shorter than the travel, the last ball meets a closing gate or a stopping flywheel.

### Open assumptions (all UNVERIFIED)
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

### SensorPairCombiner (Stage E1)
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

## ThresholdCapture (Stage E Part 3; in `ShooterLogic.java`)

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
  chosen value into `robot/IntakeHardware.BallSensors`.

---

## V2 shooter logic (Stage F Part 1; all in `ShooterLogic.java`)

> **Status: logic only, unit-tested (`DistanceTableTest`, `FlywheelControllerTest`,
> `HoodSelectorTest`). NOT verified on the robot.** Used by `teleop/V2TeleOp` (`DistanceTable`,
> `ShotTables`, `FlywheelController`, `HoodSelector`; Stage F Part 4) and
> `tuning/V2ShooterDataCollection` (`FlywheelController`). `ShotLog` was its own
> file from Stage F5 and is nested in `ShooterLogic.java` again since the Utils merge.

Static nested classes, imported as e.g.
`org.firstinspires.ftc.teamcode.Utils.ShooterLogic.FlywheelController`.
**Units:** speeds are encoder **ticks per second** (as the old robot's
`Turret.getVelocity()`); distances are **inches** from the turret pivot to the
target (`TurretAim.distanceToTargetIn`). The old `ShooterTables`,
`Interpolator` and `robot/Turret` are **not** used and stay unchanged.

Hardware this is written for (all **UNVERIFIED** until the robot exists): 2
flywheel motors that spin only in SHOOT, a hood servo, and speed / hood
position from tables built by distance. The gate opens only once the flywheel
is ready (wired in Part 4 with `requireShooterReady`).

### DistanceTable
A 1D table, distance (in) → value, **shared by both alliances** (the distance
is already measured to that alliance's target).
- `addPoint(distIn, value)`: points may be added in any order. Throws for a
  negative or non-finite distance, a non-finite value, or a duplicate distance.
- `get(distIn)` **never throws**: NaN if the table is empty or the distance is
  NaN / infinite. Linear interpolation between the two neighbouring points;
  **clamped to the end values** outside the measured range; one point = that value.
- `isEmpty()`, `size()`, `minDistIn()`, `maxDistIn()` (NaN when empty).

### ShotTables
`loadSpeed(DistanceTable)` (ticks/s) and `loadHood(DistanceTable)` (servo 0–1).
**Both empty** until data is collected on V2; the Part 3 tuning OpMode will print
`t.addPoint(distIn, value);` lines to paste here. With empty tables the flywheel
stays off (`TABLE_EMPTY`) and the hood gets nothing.

### FlywheelController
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

### HoodSelector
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

### requireShooterReady (review Run 3)
`ShooterLogic.requireShooterReady(require, flywheelConfigured, feedWithoutShooter)`
= `require && (flywheelConfigured || !feedWithoutShooter)`: whether the gate and
transfer wait for flywheel READY. Moved unchanged out of `V2TeleOp.init()` so it
has a unit test (`ShooterCycleTest.requireShooterReadyTruthTable`). V2TeleOp
passes `REQUIRE_SHOOTER_READY`, "flywheel configured" and `FEED_WITHOUT_SHOOTER`.

### cycleStep (Stage F5)
`ShooterLogic.cycleStep(mode, nowSec, distanceIn, tps1, tps2, inputs, itc,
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

### ShotLog (Stage F Part 3; nested in `ShooterLogic.java`, own file from Stage F5 until the Utils merge)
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

### Open assumptions (all UNVERIFIED)
- Every Config value (including `fallbackTps`) and both hood limits (NaN until measured).
- That one distance table per quantity works for both alliances.
- That bang-bang control (as on the old robot) suits the V2 flywheel.
- That motor 1's encoder speed represents the flywheel (Part 2).

---

## V2 turret tuning logic (Stage G; all in `TurretLogic.java` (`TurretTuning`))

> **Logic only, unit-tested. NOT verified on the robot.** Used only by
> `tuning/V2TurretTuning` (TUNING ONLY). See [`tuning/README.md`](../tuning/README.md)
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

## V2 flower wedge logic (Stage H; `IntakeLogic.java` (`WedgeLogic`))

> **Logic only, unit-tested. NOT verified on the robot.**

- `WedgeState`: `UP`, `DOWN`, `UNKNOWN`.
- `WedgeToggle(firstPressState)`: call `update(pressed, started)` once per loop,
  also in init_loop with `started = false`, so a press held through Start
  doesn't count. It starts `UNKNOWN`. The first press after Start goes to
  `firstPressState` (UP or DOWN, from `robot/Wedge.FIRST_PRESS_STATE`). Later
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

Tests: `WedgeLogicTest`, and `robot/WedgeTest` for the placeholders.

---

## Bring-up tool logic (Stage J; `RobotLogic.java` (`BringUpLogic`))

> **Logic only, unit-tested (`BringUpLogicTest`). NOT verified on the robot.**
> Used by `tuning/V2ConfigCheck`, `V2PinpointCheck`, `V2DriveTest`, `V2MechanismTest`.

- `ProtectedNames`: `DRIVE` (`fl`, `bl`, `fr`, `br`), `PINPOINT`, `INTAKE`,
  `LIMELIGHT`: names that exist only as strings in protected files. Checked
  against their source text by `tuning/HardwareNamesSyncTest`.
- `singlePressed(...)` (index of the only held button, −1 for none or several),
  `anyPressed(...)`.
- `DriveCheck`: `FIELD_NAMES` and `FORWARD_SIGNS` (+1, −1, −1, +1, copied from
  `Drivetrain.drive()` for stick forward), `indexOf(name)`, `Results` (per motor
  **by name** and per composite test; `motorAdvice` gives "OK (rolls the robot
  forward)", "not run" or just "BACKWARD", and `compositeAdvice`: all wheels OK
  alone but composite fails → the signs in `drive()`). The flip advice for a
  BACKWARD wheel (the `FL_DIR = DcMotor.Direction.X` constant line to set) is built
  **only** by `tuning/V2DriveTest.motorAdvice`. The old `flipLine` (the
  `setDirection(DcMotor.Direction.X)` form, which nothing printed any more) was
  removed in the Utils merge.
- `trend(delta, min)` (RISING / FALLING / TOO_SMALL / UNSET), `angleDiffDeg`,
  `PushTest` (forward → x, left → y, CCW → heading summed loop to loop so it is
  wrap-safe; swapped-axis check; advice).
- `encoderPair(v1, v2, minTps)` + `encoderPairAdvice`: hand-spin flywheel check
  (PASS, BOTH / MOTOR1 / MOTOR2_NEGATIVE, TOO_SLOW, NO_READING, UNSET).
- `speedAllowed(speed, cap)`: false when the cap is unset, the speed is NaN or
  above the cap.
- `CoastTimer`: seconds since power-off while the speed is above a threshold.
- `Tally` (motors, servos = SERVO + CRSERVO, I2C = COLOR_V3 + PINPOINT + PRISM,
  analog, digital, Limelight, webcam; `r503Ok()`), `firstDuplicate`, `num3`,
  `flipDirection`. Kinds `DIGITAL`, `PRISM`, `WEBCAM` added in the ball-count
  rework (`COLOR_V3` is kept but no longer listed by the config check).
- `digitalChannel(connectionInfo)`: the channel number from a REV digital
  channel's connection info (`"…; digital port N"`, SDK 12.0), or −1.

The power ramp in these tools reuses `TurretTuning.JogRamp`; servo stepping
reuses `WedgeLogic.step` / `validPosition`.

---

## V2 shoot on the move (`DriveLogic.java` (`MovingShot`))

> **Logic only, unit-tested (`MovingShotTest`). NOT verified on the robot. NOT
> wired into `V2TeleOp` or anything else.** Every setting is a NaN placeholder and
> the switch is off, so it can only return the normal static aim.

**Idea.** A ball keeps the robot's velocity when it leaves the shooter. So the
turret aims at a **virtual target** = real target - (pivot velocity x ball
travel time), and the flywheel / hood tables are looked up with the distance to
that virtual target.

Reference: Ethan's DECODE `ShootingWhileMoving` (worked, never fully tuned). It
was read, not copied. What is different here:

| Old weak point | Here |
|---|---|
| Static mutable state | None. `compute(Inputs, Config, table)` is a pure function. |
| DECODE goals and constants | None carried over. The target comes from `HiveTargets` (`Inputs.setTarget(hive, alliance)` = the up CELL; an unset CELL is "no aim", never (0, 0)). |
| Near / far step in travel time (the aim jumped at the boundary) | A continuous `DistanceTable` (distance in -> seconds, linear between points). Empty table = SOTM off. |
| Travel time from the real distance | Refined `ITERATIONS = 5` times using the distance to the virtual target. `Result.residualIn` shows how far the last pass moved it. |
| The 0.9 "dampening" factor | An explicit latency lead: the pose is predicted forward by `latencySec` (position and heading) before anything else. |
| Rotation and the pivot offset ignored | Pivot velocity = v + omega x r (`pivotVelocity`). |
| Pedro / Dashboard types in the logic | Plain doubles only. |

**Inputs (`Inputs`)**: pose (`robotX`, `robotY`, `headingDeg`), **field-frame**
velocity (`velXInPerSec`, `velYInPerSec`), `omegaDps` (CCW +), pivot offset
(`pivotForwardIn`, `pivotLeftIn`), target (`targetX`, `targetY`).
**Settings (`Config`)**: `enabled` (default false), `latencySec`,
`maxSpeedInPerSec`, `maxTurretRateDps` (all default NaN).

**Outputs (`Result`)**: `status`, `aimX` / `aimY` (the point to aim at),
`effectiveDistanceIn` (for the flywheel / hood tables), `staticDistanceIn`,
`aimAngleDeg` (turret angle, `TurretAim` convention, for the predicted pose),
`travelTimeSec`, `residualIn`, `requiredTurretRateDps`, `feasibility`,
`usingLead()`.

**Status** (first match wins):

| Status | When | What you get |
|---|---|---|
| `NO_STATIC_AIM` | pose, pivot offset or target NaN / unset | **No aim at all**: everything NaN |
| `DISABLED` | `enabled` false | Static aim |
| `CONFIG_UNSET` | `latencySec` or `maxSpeedInPerSec` NaN, negative or infinite | Static aim |
| `NO_VELOCITY` | a velocity input is NaN / infinite | Static aim |
| `TOO_FAST` | speed > `maxSpeedInPerSec` | Static aim |
| `TABLE_EMPTY` | travel-time table null or empty | Static aim |
| `BAD_TRAVEL_TIME` | the table gave a negative / non-finite time, or the result was not finite | Static aim |
| `OK` | otherwise | Virtual target |

"Static aim" is exactly `TurretAim.distanceToTargetIn` / `aimAngleDeg` on the
current pose and the real target. **With zero velocity the `OK` result equals the
static result exactly** (tested with delta 0.0).

**Turret feasibility** (`feasibility`, a status only; it does not change the
aim): `requiredTurretRateDps` is the rate of the field bearing to the aim point
minus the robot's own turn rate. `RATE_UNSET` (max NaN), `NO_DATA`, `OK`,
`TOO_FAST`.

**`VelocityEstimator(tauSec)`**: finite difference of pose samples plus a
first-order low-pass (`alpha = dt / (tau + dt)`). `tauSec` NaN = not configured =
outputs NaN (so `compute` says `NO_VELOCITY`); 0 = no filtering. A NaN sample
resets it; `dt <= 0` is ignored; the heading difference is wrapped. **Call
`reset()` after any pose jump** (the Dpad Up corner reset), or the jump becomes a
huge velocity.

**Could the Pinpoint supply velocity instead?** The device can; the wrapper
can't. The SDK 12.0.0 `GoBildaPinpointDriver` has `getVelX(DistanceUnit)`,
`getVelY(DistanceUnit)` and `getHeadingVelocity(UnnormalizedAngleUnit)` (checked
in `Hardware-12.0.0-sources.jar`). `robot/Pinpoint.java` keeps the driver private
and exposes none of them, and it is protected, so it was **not** edited. Options
for later: (a) add three getters to `Pinpoint.java` (needs approval); (b) fetch
the same `pinpoint` device by name and read it after `Pinpoint.periodic()`, as
`tuning/V2PinpointCheck` already does; (c) use `VelocityEstimator`. **Unverified:**
whether the Pinpoint's velocity is in the same field frame as its position (the
driver's javadoc only says "estimated X (forward) velocity"), and how noisy it is.

**Production placeholders (`MovingShot.V2Config`)**:

| Constant | Value | Meaning |
|---|---|---|
| `ENABLED` | `false` | Default-off switch |
| `LATENCY_SEC` | **NaN** | Pose reading -> ball leaving, seconds. NaN = SOTM off |
| `MAX_SOTM_SPEED_IN_PER_SEC` | **NaN** | Above this speed, static aim. NaN = SOTM off |
| `MAX_TURRET_RATE_DPS` | **NaN** | For the feasibility status. NaN = not checked |
| `VELOCITY_FILTER_TAU_SEC` | **NaN** | `VelocityEstimator` time constant. NaN = no velocity |
| `loadTravelTime(table)` | empty | distance (in) -> travel time (s). Empty = SOTM off |

**Where `V2TeleOp` would call it (NOT done; needs its own approved stage).**
In `loop()`, after `Pinpoint.INSTANCE.periodic()`:
1. `velocity.update(x, y, heading, getRuntime())`; `velocity.reset()` on the Dpad
   Up corner reset.
2. Fill `Inputs` (pose, velocity, `TurretServos.PIVOT_*`, `setTarget(hive, alliance)`)
   and call `MovingShot.compute(in, MovingShot.V2Config.create(), travelTimeTable)`.
3. Use `result.effectiveDistanceIn` where `shotDistanceIn` is computed today
   (it feeds `ShooterLogic.cycleStep`, so the flywheel and hood follow).
4. The turret: `TurretTargetSelector.select` takes a `HiveTargets`, not a point,
   so it needs a small addition that accepts `result.aimX / aimY` (and the
   predicted pose). That is a change to existing code, so it was left out.

With `V2Config.ENABLED = false` every step returns the static values, so wiring
it in would not change behavior until the constants are set.

**Open assumptions (all UNVERIFIED):** the ball leaves with the pivot's full
velocity (no slip, no spin effect); constant velocity over the latency and the
flight; travel time depends only on distance; the turret is on the aim angle when
the ball leaves (the gate does not wait for the turret today).

---

## Pinpoint drift filter (`DriveLogic.java` (`DriftFilter`))

> **Logic only, unit-tested (`DriftFilterTest`). NOT verified on the robot. NOT
> wired into `Limelight.java`, `V2TeleOp` or anything else.** Every production
> value is NaN, so the filter is a pass-through.

Reference: "How to make a zero-drift FTC localizer with Kalman Filters" (Nishant
Vikramaditya, Medium). **The article could not be fetched during this run (HTTP
403), so this follows the team lead's summary of it, not the article text.** The
article's claim that flywheel vibration causes the drift is unverified and nothing
here relies on it.

**Model, per axis (x and y separately).** Pinpoint reading = true position +
drift. The drift is a slow random walk. Vision reads the true position plus noise.

```
predict(dt):  P += Q * dt              Q = sigma^2, sigma in inches per sqrt(second)
update:       K = P / (P + R)
              drift += K * (pinpoint - vision - drift)
              P = (1 - K) * P
corrected = pinpoint - drift
```

### AxisFilter (one axis)

`new AxisFilter(sigmaPerSqrtSec, measurementVariance, initialVariance, gate)`.
No defaults: NaN = unset. Set values out of range throw (sigma < 0, R <= 0,
initial P <= 0, gate <= 0).

- `predict(dtSec)`: call every loop. Ignored if dt is not > 0 (0, negative, NaN).
- `update(pinpointValue, visionValue)` or `update(pinpointValue, visionValue,
  measurementVariance)`: call **only when a new vision reading exists**. Returns
  `APPLIED`, `NOT_CONFIGURED`, `BAD_INPUT` (NaN / infinite / variance not > 0),
  `GATE_UNSET` (gate NaN: every update rejected) or `OUTLIER`
  (`|innovation| > gate * sqrt(P + R)`). A rejected update changes nothing.
  (The task brief wrote `update(visionValue, measurementVariance)`; the Pinpoint
  value at that moment is needed too, so it is the first argument.)
- `check(...)`: what `update` would return, without changing anything.
- `reset()`: drift 0, P back to the initial value.
- `getCorrected(pinpointValue)`: `pinpointValue - drift`. **Not configured (sigma,
  R or initial P unset) = the Pinpoint value unchanged.**
- Telemetry: `getDrift()`, `getVariance()` (P), `getStdDev()`,
  `getLastInnovation()`, `getLastGain()`, `getAppliedCount()`, `getRejectedCount()`.

P is updated as `P * R / (P + R)` (the same value as `(1 - K) * P`), so it can
never go negative; the initial P must be > 0.

### PoseFilter (x + y, with the "may this reading be used" checks)

`new PoseFilter(Config)`; `predict(dt)`; `update(pinX, pinY, visionX, visionY,
visionAgeSec, speedInPerSec, omegaDps)` (or with a variance per axis);
`reset()`; `getCorrectedX / Y`; `getX()` / `getY()`; `getLastResult()`.

Checks, first match wins: `NOT_CONFIGURED`, `BAD_INPUT`, `LIMITS_UNSET` (any of
`maxAgeSec`, `maxSpeedInPerSec`, `maxOmegaDps` is NaN: **every update rejected**),
`TOO_OLD`, `MOVING`, `ROTATING`, `GATE_UNSET`, `OUTLIER`, `APPLIED`. A reading is
used for both axes or for neither (an outlier on one axis rejects both).

**`reset()` is for the Dpad Up corner reset**: the Pinpoint was just set to a
known pose, so the drift is 0 again. (The brief wrote `reset(pose)`; the filter
stores no pose, so there is nothing to pass.)

### Heading: left uncorrected (decision)

MegaTag 2 takes the Pinpoint heading as an **input** (`setRobotOrientation`), so
its pose says nothing independent about heading: heading drift is not observable
from MT2. The options were a separate heading filter fed by MegaTag 1 yaw, or
leaving heading alone. **Heading is left uncorrected here**, because MT1 yaw
quality on V2 is unknown and a wrong heading correction would also corrupt the
MT2 positions that feed this filter. Revisit in the Limelight stage.

### Production placeholders (`DriftFilter.V2Config`, all NaN)

| Constant | Meaning | Source |
|---|---|---|
| `SIGMA_X_IN_PER_SQRT_SEC`, `SIGMA_Y_IN_PER_SQRT_SEC` | Q: drift random-walk size | **Tune: V2 Drift Logger** |
| `R_X_IN2`, `R_Y_IN2` | R: vision variance, inches² | **Tune: V2 Drift Logger** |
| `INITIAL_VARIANCE_IN2` | P0, must be > 0 | Team choice (how wrong the start pose can be, squared) |
| `GATE` | Outlier gate, in standard deviations. NaN = updates rejected | Team choice |
| `MAX_AGE_SEC` | Oldest usable vision reading | Team choice / camera latency |
| `MAX_SPEED_IN_PER_SEC`, `MAX_OMEGA_DPS` | Vision only below these | Team choice |

### Drift-logger statistics (used by `tuning/V2DriftLogger`)

- `WindowAverager(windowSec, maxWindows)`: means over fixed time windows.
- `lagSigma(means, windowSec, lag)`: for one lag (in windows), RMS of
  `m[i + lag] - m[i]` divided by `sqrt(lag * windowSec)`. This is the **raw**
  value: the means are window *averages*, not samples, so it reads low by
  `windowAverageBias(lag) = sqrt(1 - 1/(3*lag))` (0.816, 0.913, 0.957, 0.979 at
  lags 1, 2, 4, 8).
- `lagSigmaCorrected(means, windowSec, lag)` = `lagSigma / windowAverageBias(lag)`.
- `randomWalkSigma(means, windowSec)` (**corrected**, review Fix 1, the value the
  drift logger pastes): the average of `lagSigmaCorrected` over `LAGS = {1, 2, 4,
  8}`, using only lags with at least `MIN_DIFFS_PER_LAG = 8` differences. NaN
  without enough data. `randomWalkSigmaRaw` is the same average of the raw
  `lagSigma` values (shown for comparison). `LAGS` and `MIN_DIFFS_PER_LAG` are
  algorithm choices, not robot values.
  **The correction is OURS**, not the article's (the article could not be fetched,
  HTTP 403). Checked by seeded simulation (`DriftSigmaBiasTest`, 400 runs per
  lag): raw / true = 0.816, 0.911, 0.956, 0.975 (predicted 0.816, 0.913, 0.957,
  0.979); corrected within 1% on average; one 10 minute run within 9% (20 seeds).
  It assumes **many samples per window**: with one sample per window (a loop
  slower than the window) the corrected value reads about 22% HIGH. Lag 8 is
  about 0.4% lower than predicted (small-sample RMS bias), and `WindowAverager`
  windows can be one loop period longer than 1 s (not corrected). NOT verified
  on the robot.
- `RunningStats`: count, mean, sample variance.
- `pasteLines(sigmaX, sigmaY, rX, rY)`.

### Integration plan (NOT done; needs the approved Limelight stage)

1. **Where updates come from:** MegaTag 2. Each loop: `predict(dt)`. When a
   **new** camera frame gives an MT2 position (`Limelight.getMegaTagPose()`,
   after `setRobotOrientation(heading)`), call `PoseFilter.update(pinX, pinY,
   mt2X, mt2Y, age, speed, omega)` with the age from `LLResult.getStaleness()`
   and the speed / turn rate from `MovingShot.VelocityEstimator` (or the
   Pinpoint's own velocity).
2. **Who uses the result:** aiming and shot distance read
   `getCorrectedX / Y(pinpoint)` instead of the raw Pinpoint value. **The filter
   never writes to the Pinpoint.**
3. **Dpad Up corner reset:** after `Pinpoint.updatePosition(corner)`, call
   `PoseFilter.reset()` (and `VelocityEstimator.reset()`).
4. **Relation to the old 0.95 / 0.05 blend.** The old robot's TeleOp, when the
   sticks were still, wrote `0.95 * pinpoint + 0.05 * limelight` **back into the
   Pinpoint**. That is this filter with a fixed gain K = 0.05, no outlier gate,
   and the correction applied to the sensor itself. Here the gain comes from P
   and R (large after a reset or a long time without vision, small once it has
   converged), outliers are rejected, and the Pinpoint is left untouched, so a
   bad vision frame can be undone. Use one or the other, never both.

**Open assumptions (all UNVERIFIED):** drift is a random walk and independent in
x and y; vision noise is unbiased (a wrong camera mount or field map is a bias
the filter will follow); the MT2 conversion in `Limelight.java` matches the
BIOBUZZ field; the yaw sent to the Limelight is in the frame it expects.

## Floor camera logic (`FloorVision.java`)

Pure logic for `Vision/ThriftyCam` (no OpenCV, no hardware imports). Unit-tested
on a PC (`FloorVisionTest`); **NOT verified on the robot.** Rule: a NaN (unset)
setting never lets anything through. Filters return false, math returns NaN.

| Method | What it does |
|---|---|
| `validBrightnessWindow(min, max)` / `inBrightnessWindow(y, min, max)` | Y (0..255) window checks. NaN or min > max = invalid. |
| `passesArea(area, min, max)` / `passesCircularity(c, min)` | Shape filters. Any NaN = false. |
| `select(candidates, minArea, maxArea, minCirc)` | Targets that pass both, **largest radius first**. Never null. |
| `nearest(targets)` | Largest radius (closest), or null. |
| `xError(x, width)` | (x − centre) / half-width, clamped to −1..+1. |
| `distanceFromRadius(r, k)` | k / r. **k is a calibration constant, NaN until measured**; get it with `radiusCalibration(tapeDistance, r)`. |
| `pixelToFloor(u, v, camHeight, tiltDownDeg, fx, fy, cx, cy, targetHeight)` | Pinhole projection (no distortion, no roll) to forward / right inches from the point under the lens. NaN in, or a ray at or above the horizon, gives an invalid (NaN) `FloorPoint`. Use the ball's centre height as `targetHeight` (0 = floor). |
| `sameSetting(a, b)` | NaN-aware equality (detects a changed setting). |
| `SizeByRow.fit(ys, radii)` | Least-squares `radius = a + b·y`. Skips NaN / non-positive samples. **UNSET (NaN)** with fewer than `MIN_SAMPLES` (3, a choice) valid samples, or when every y is the same (degenerate). |
| `SizeByRow.accepts(y, r, tol)` | `abs(r − expected) / expected <= tol`. **Unset model or NaN tolerance = always true (filter off).** Expected radius <= 0 (outside the calibrated range) rejects. Also `expectedRadius`, `relativeDeviation`, `largestDeviation` (for choosing a tolerance), `isDisabled`. |
| `Persistence` | `configure(N, M, maxDistPx)` (any NaN or N < 1, M < N, dist < 0 = **disabled, passes everything**; a change clears the history), `update(frame)` returns the detections whose track was hit in >= N of the last M frames. Tracks are matched largest radius first to the nearest track within `maxDistPx` of its last position, so a moving ball is followed. A track with no hit in M frames is dropped. `reset()`. |
| `filter(raw, minArea, maxArea, minCirc, sizeModel, sizeTol, persistence)` | area → circularity → size by row → persistence. Returns `Selection`: `kept` (largest radius first), `bestShape` (largest after area + circularity, used for calibration), `rawCount`, `badRadius`, `areaRejects`, `circularityRejects`, `sizeRejects`, `persistenceRejects`, `filteredCount()`. |

No camera height, tilt, intrinsics or `k` exist anywhere in the repo yet: they
must be measured on the V2 camera mount.

## Status LED logic (`RobotLogic.java` (`LedStatus`))

Pure logic (no hardware or vendor imports). Unit-tested (`LedStatusTest`);
**NOT verified on the robot.** The hardware layer is `robot/PrismLeds`.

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
