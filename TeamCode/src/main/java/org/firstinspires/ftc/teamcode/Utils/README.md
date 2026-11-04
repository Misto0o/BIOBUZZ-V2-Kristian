# Utils/

Small helper classes with no hardware of their own.

| Class | What it is | Status |
|---|---|---|
| `Aliance` | Which alliance we're on: `BLUE` or `RED`. | Ready to use. |
| `Interpolator` | A lookup table that estimates a value at any (x, y) field position. | Ready to use. |
| `ShooterTables` | Fills Turret's lookup tables. | **Empty old-robot scaffolding.** |
| `TurretAiming.TurretAim` | V2 turret aiming math (angle, distance, reachable angle). | Math only, unit-tested. **NOT verified on the robot.** |
| `TurretAiming.HiveTargets` | V2 target selector: which HIVE CELL is up, and its target point. | Logic only, unit-tested. **NOT verified on the robot.** |
| `TurretControl.RawAngleSource` | Interface: "give me the raw encoder angle (0–360)", any sensor. | Interface only. Implemented by `robot/TurretHardware.AnalogTurretEncoder`. |
| `TurretControl.TurretEncoderTracker` | V2 turret angle from a geared absolute encoder (turn counting + homing). | Logic only, unit-tested. **NOT verified on the robot.** |
| `TurretControl.TurretController` | V2 turret PD controller with software limits. | Logic only, unit-tested. Gains **UNTUNED**. **NOT verified on the robot.** |
| `TurretControl.PowerOutput` | Interface: "send this power" (implemented by hardware). | Interface only. |
| `TurretControl.TurretLoop` | One V2 turret control loop: read → track → control → output. | Logic only, unit-tested. **NOT verified on the robot.** Used by `robot/TurretHardware.TurretServos`. |
| `RobotMode` | `INTAKE` or `SHOOT`. Shared by `teleop/V2TeleOp` and `TurretTargetSelector`. | Ready to use. |
| `TurretAiming.TurretTargetSelector` | V2: decides the turret target this loop and a status saying why (or why not). | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp`. |
| `IntakeLogic.BallPassCounter` | V2: debounced ball counter for the intake entry sensor (max 4). | Logic only, unit-tested. **NOT verified on the robot.** Used through `IntakeTransferController`. |
| `IntakeLogic.GateLogic` | V2: ball gate OPEN/CLOSED from mode, time and shooterReady. | Logic only, unit-tested. **NOT verified on the robot.** Used through `IntakeTransferController`. |
| `IntakeLogic.IntakeTransferController` | V2: one loop of intake / transfer / gate decisions with a status. | Logic only, unit-tested. **NOT verified on the robot.** Used by `teleop/V2TeleOp`. |
| `IntakeLogic.SensorPairCombiner` | V2: combines the two ball sensors at one position into one distance (ANY / ALL). | Logic only, unit-tested. **NOT verified on the robot.** Used by `robot/IntakeHardware.BallSensors`, `teleop/V2TeleOp`, `tuning/V2BallSensorTuning`. |
| `ThresholdCapture` | V2: collects empty/ball distance samples and suggests a "ball present" threshold. | Logic only, unit-tested. Used by `tuning/V2BallSensorTuning`. |


**V2 turret file layout.** The V2 turret logic lives in two files, each holding
its classes as static nested classes (merged with no behavior change):
- `TurretAiming.java`: `TurretAim`, `HiveTargets`, `TurretTargetSelector`.
- `TurretControl.java`: `RawAngleSource`, `PowerOutput`, `TurretEncoderTracker`,
  `TurretController`, `TurretLoop`.

Code uses them by importing the nested class, e.g.
`import org.firstinspires.ftc.teamcode.Utils.TurretControl.TurretLoop;`, and
then writes `TurretLoop` as before. The sections below use the short names.

---

## Aliance

An enum with two values, `Aliance.BLUE` and `Aliance.RED`. Code that behaves
differently per alliance (aiming targets, AprilTag IDs) takes one of these.

**Gotcha:** the name is misspelled (`Aliance`, one "l"), and code must use it
exactly as spelled.

---

## Interpolator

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

## ShooterTables

> **Status: old-robot scaffolding, currently empty.** The old robot's data points
> were removed. Points are to be re-collected for V2.

Four static methods each fill one `Interpolator` for `robot/Turret`:
`loadBlueShooter`, `loadBlueHood`, `loadRedShooter`, `loadRedHood`.
Each method currently contains only a comment, so they add nothing.

**Gotcha:** because these tables are empty,
`Turret.distanceToVelocity()` and `Turret.distanceToPosition()` throw an
exception until points are added.

---

## TurretAim (in `TurretAiming.java`)

> **Status: Stage A, math only.** Unit-tested on a PC
> (`TeamCode/src/test/.../Utils/TurretAimTest.java`). **NOT verified on the
> robot.** It isn't used by any OpMode or by `robot/Turret` yet.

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
  `TurretAim.Choice` (`angleDeg`, `reachable`). It tries `desired`,
  `desired + 360` and `desired - 360`, and picks the one inside the limits
  closest to the current angle. If none fits, it returns the nearest limit with
  `reachable = false`. It throws if `minDeg > maxDeg`.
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

## HiveTargets (in `TurretAiming.java`)

> **Status: Stage B, logic only.** Unit-tested on a PC
> (`TeamCode/src/test/.../Utils/HiveTargetsTest.java`). **NOT verified on the
> robot.** Used by `teleop/V2TeleOp` (Stage D) through `TurretTargetSelector`.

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

## V2 turret angle and control (Stage C, Part 1; all in `TurretControl.java`)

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
- `TurretLoop(source, tracker, controller, output)` ties the pieces together.
  - `update(dtSec)` runs every loop: read the raw encoder → `tracker.update` →
    `controller.calculate(...)` → `output.setPower(...)`. It returns the power.
  - `setTargetDeg(deg)` and `setLimits(min, max)` both start as **NaN (unset)**.
    While anything is unset, or the turret isn't homed, the power sent is
    **exactly 0**. A unit test checks every power sent while unhomed.
  - `home(knownDeg)` takes a fresh reading and homes. It returns `false`
    instead of throwing if that reading is invalid.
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

### TurretTargetSelector (in `TurretAiming.java`) and RobotMode (Stage D)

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
> `IntakeTransferControllerTest`, `SensorPairCombinerTest`). NOT verified on the robot.** Used by
> `teleop/V2TeleOp` (Stage E Part 4) with the `robot/` hardware classes.

Hardware these are written for (all **UNVERIFIED** until the robot exists):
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

### IntakeTransferController
Built from a `Config` (public fields). Unknowns default to **NaN = unset**:

| Field | Default | Meaning |
|---|---|---|
| `sensor1ThresholdIn`, `sensor2ThresholdIn` | NaN | "Ball present" distance, inches. UNVERIFIED. |
| `presentDebounceSec`, `absentDebounceSec` | NaN | Counter debounces. UNVERIFIED. |
| `emptyDebounceSec` | NaN | Sensor 2 must read empty this long. UNVERIFIED. |
| `runOnSec` | 0.0 | Transfer keeps running after the intake auto-stops. Team default, UNVERIFIED. |
| `gateOpenDelaySec` | 0.0 | Gate delay after entering SHOOT. UNVERIFIED. |
| `requireShooterReady` | false | The shooter is a later stage. |
| `transferWaitsForGate` | true | |

Each loop: fill an `Inputs` (mode, `nowSec`, both sensor distances (NaN if
missing; with 4 sensors, each position's combined `SensorPairCombiner` distance), `gateConfigured`, `shooterReady`, and the held buttons
`manualIntake`, `intakeReverse`, `transferReverse`, `feed`) and call
`update(inputs)`. The `Output` has:
- `intakePower`: −1 / 0 / +1 (matches `Intake.reverse()` / `idle()` / `on()`).
- `transferDir`: −1 / 0 / +1. The hardware wrapper multiplies it by its own power.
- `gate`, `requestedMode`, `status`, `count`.

**The caller must use `requestedMode` as its mode for the next loop.**
`resetCount()` is the manual count reset (the caller detects the button press).

Status (first match wins):

| Status | When | Intake | Transfer | Count / mode |
|---|---|---|---|---|
| `MANUAL_REVERSE` | intake reverse or transfer reverse held, either mode | −1 if intake reverse | −1 if transfer reverse | **count reset to 0**; only while held |
| `SENSOR_UNCONFIGURED` | INTAKE, sensor 1 threshold / debounce / reading is NaN | +1 **only while manual intake held** | same as intake | count unchanged |
| `INTAKING` | INTAKE, count < 4 | +1 | +1 | counting |
| `FULL` | INTAKE, count = 4 | 0 (manual intake ignored, G407) | +1 for `runOnSec`, then 0 | **no automatic switch to SHOOT** |
| `SENSOR_UNCONFIGURED` | SHOOT, sensor 2 threshold / empty debounce / reading is NaN | +1 while manual intake held | +1 **only while feed held** (and allowed, below) | never switches automatically |
| `WAITING_FOR_GATE` | SHOOT, transfer not allowed yet (gate not open, or shooterReady required and false) | manual | 0 | |
| `GATE_UNCONFIGURED` | SHOOT, gate not configured; the transfer is **not** held up | manual | +1 | empty logic as below |
| `WAITING_FOR_EMPTY` | SHOOT, transfer running, sensor 2 not yet empty for its debounce time | manual | +1 | |
| `EMPTIED` | SHOOT, sensor 2 empty for `emptyDebounceSec` | 0 | 0 | **count reset to 0, `requestedMode` = INTAKE, gate CLOSED** |

Rules:
- In SHOOT the transfer is allowed when `!transferWaitsForGate || !gateConfigured
  || gate OPEN`, **and** (`!requireShooterReady || shooterReady`).
- The empty timer only runs while the transfer runs, and restarts whenever
  sensor 2 sees a ball.
- The counter only updates in INTAKE.
- In SHOOT, manual intake runs whatever the count is. G407 there is up to the driver.
- A **manual** switch back to INTAKE (driver) keeps the count; only `EMPTIED`
  resets it. The gate closes immediately either way.

### Open assumptions (all UNVERIFIED)
- Every threshold and debounce time (NaN until measured with the Part 3
  tuning OpMode).
- `runOnSec = 0`, `gateOpenDelaySec = 0`.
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

## ThresholdCapture (Stage E Part 3)

> **Status: logic only, unit-tested (`ThresholdCaptureTest`).** Used by the
> tuning OpMode `tuning/V2BallSensorTuning`.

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
