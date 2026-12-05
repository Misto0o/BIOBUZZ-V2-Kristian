# REVIEW_REPORT.md

Unattended run, 2026-11-14, branch `v2-teleop-docs` (HEAD `bf6ace2`). Nothing was committed,
pushed, branched or reset. **Nothing here has run on a robot**: every result below is
"compiled" or "unit-tested on a PC" only.

Baseline before any change: compile `BUILD SUCCESSFUL`; **424 tests in 33 classes, 0 failures**.

Notes on the inputs:
- `CLAUDE.md` was already modified in the working tree when the run started (one line removed).
  I did not touch it.
- The SOTM reference was not at `C:\Users\cryst\Desktop\ethan-sotm.txt`; it was found at
  `C:\Users\cryst\OneDrive\Desktop\ethan-sotm.txt` (Desktop is redirected to OneDrive) and read
  from there.

---

## Stream 0 - Review

### What was read
- **All main code in full**: `teleop/`, `robot/`, `Utils/`, `tuning/`, `Vision/`, and the `pedro/`
  stubs (`Constants`, `Tuning`; not the Quickstart `procedures/`).
- **Tests**: `ShooterCycleTest`, `FireOverrideTest`, `HardwareNamesSyncTest`,
  `ShooterHardwareTest` in full, and the `encoderPair` test. **The other 29 test classes were
  reviewed by their test-method inventory only, not line by line.** The "weak tests" list below is
  therefore about missing coverage, not about wrong assertions inside those files.
- READMEs and the checklist were checked against the code for the specific claims listed below,
  **not** verified sentence by sentence (about 2,100 lines).
- SDK sources (`Hardware-12.0.0-sources.jar`) for `GoBildaPinpointDriver` and `LLResult`.

### Definite bug fixed (1)

**B1 - the flywheel hand-spin encoder check could never report a wrong direction.**
- Where: `tuning/V2MechanismTest.java` (`flywheelEncoderCheck()` and `showFlywheel()`), with
  `robot/ShooterHardware.java` `Flywheel.update()`.
- What was wrong: `BringUpLogic.encoderPair(v1, v2, min)` decides PASS / `MOTOR1_NEGATIVE` /
  `MOTOR2_NEGATIVE` / `BOTH_NEGATIVE` from the **sign** of each speed. The OpMode passed
  `Flywheel.getVelocity1Tps()` / `getVelocity2Tps()`, which are `Math.abs(getVelocity())`. So the
  check always said PASS once the wheel was spun fast enough, in either direction, and step 2
  (powered) unlocked even with a motor direction wrong. The checklist (A.4) and `tuning/README.md`
  both promise "both positive = PASS, otherwise it prints which direction to flip".
- Fix (smallest change): `Flywheel` now also keeps the signed readings
  (`getSignedVelocity1Tps()` / `getSignedVelocity2Tps()`); `V2MechanismTest` feeds those to
  `encoderPair` and shows them signed. Control code still uses the absolute values, so
  **V2TeleOp behavior is unchanged**.
- Failing test first: `tuning/FlywheelEncoderCheckSignTest` (reads the OpMode's source text, like
  `HardwareNamesSyncTest`). It failed (`426 tests completed, 1 failed`) before the OpMode change
  and passes after.
- Assumption to confirm on hardware: `DcMotorEx.getVelocity()` follows the motor's `setDirection`
  (it does in the SDK source), so "positive when spun the shooting way" means "positive power
  spins the shooting way".

### Findings not fixed (recommendations)

Paths are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

#### Risks

| # | Where | What is wrong | Suggested fix |
|---|---|---|---|
| R1 | `robot/ShooterHardware.java:40`, `:112-116`; `Utils/ShooterLogic.java:205` | **Flywheel overspeed with one dead encoder.** `MISMATCH_TPS` is NaN (check off), so one encoder reading 0 makes the average half the real speed. Bang-bang then holds power 1 until the real speed is about **2x the target**. Same in "Tune: V2 Shooter Data", and the Mechanism Test speed cap is also on the average. | Set `MISMATCH_TPS` before the first powered SHOOT (the Mechanism Test prints the largest difference seen). Consider cutting power when either encoder is far above the target, whatever the average says. |
| R2 | `Utils/TurretControl.java:364-370`; `robot/TurretHardware.java:98-104` | **TeleOp turret has no stale-encoder or runaway protection.** `TurretLoop.update()` ignores `lastReadingValid()` and keeps controlling on the last angle. An unplugged analog encoder reads a constant voltage (not NaN), so the angle never changes, the limit guard never trips, and the PD pushes into the hard stop (servo stall, R502). Only the tuning OpMode has `RunawayDetector`. | Output 0 when the last reading was invalid; reuse `TurretTuning.RunawayDetector` (or a "power but no motion" timeout) in the TeleOp path. |
| R3 | `Utils/TurretAiming.java:107-131` | `chooseReachable` with a NaN `desiredDeg` returns `minDeg` (a real angle) instead of "no target". Not reachable today because `TurretTargetSelector` checks everything is finite first. | Return an unreachable / NaN choice for non-finite input, with a test. |
| R4 | `Utils/IntakeLogic.java:59-78`, `:366-370` | **Stale debounce timers.** `BallPassCounter.update()` only runs in INTAKE with a valid reading. After a manual SHOOT -> INTAKE switch, or a gap of NaN readings, `presentSince` / `absentSince` still hold the old time, so the first sample after the gap can pass the debounce at once (a one-sample blip counts a ball). | Clear both timers on any loop that skips `counter.update()` (mode change, unconfigured). Needs a test; behavior change, so your call. |
| R5 | `Utils/IntakeLogic.java:357-363`, `:366-369`, `:381` | **Ball count can be lower than the real number (G407).** Any reverse button resets the count to 0 (even a transfer-reverse tap with 4 balls held); manual intake in SHOOT and in SENSOR_UNCONFIGURED is not counted; Triangle resets to 0; no AUTO handoff (checklist Appendix B). | Decide the driver procedure, or count in SHOOT too. At least show a telemetry warning after a reset while balls may be held. |
| R6 | `Utils/IntakeLogic.java:371-374`; `robot/Intake.java:16` | **The intake will run by itself.** Once the entry threshold and debounces are set, INTAKE mode returns intake = 1 and transfer = 1 with no button held, so on Start the intake runs at `POWER_ON = 1.0`. Checklist A.0's last box ("Start with no buttons: nothing moves except as the controls say") will then be false. By design, but nobody is warned. | Say it in `teleop/README.md` and the checklist; first test on blocks. |
| R7 | `teleop/V2TeleOp.java:69`, `:212` | `FEED_WITHOUT_SHOOTER = true`: if `shoot1` / `shoot2` are misnamed on the hub, SHOOT feeds balls into a dead flywheel. | Flip to false as soon as the shooter is wired (already a checklist item). |
| R8 | `teleop/V2TeleOp.java:341-351` | Power 0 is sent to the 3 turret CRServos every loop from the first loop, homed or not. A CRServo whose neutral is off will creep. Documented, but it is the first thing that can move a turret nobody commanded. | Watch at the first Start; trim the servos' neutral. |
| R9 | `teleop/V2TeleOp.java:49-50`, `:261-264` | Dpad Up resets to **DECODE** corner poses. Also, the pose getters return the last bulk read, so the loop that does the reset still aims and measures distance with the old pose (one loop). | Confirm the corners on the BIOBUZZ field before using Dpad Up. |
| R10 | `robot/Pinpoint.java:63-83` (protected) | The getters return **0** when the device is null, not NaN, so "no odometry" looks like a valid pose (0, 0, 0). Not reachable in V2TeleOp (init throws first). | For the Pinpoint owner: return NaN. |
| R11 | `Utils/TurretControl.java:44-45`, `:148`; `robot/IntakeHardware.java:203-207` | Encoder unwrapping needs less than 28.8 turret degrees of motion per loop. Four I2C color sensor reads per loop with no bulk caching may make the loop slow. | Read the "Loop (ms)" telemetry with all 4 sensors before trusting the turret angle at speed. |
| R12 | `robot/IntakeHardware.java:49-56`; `robot/TurretHardware.java:76-95` | Singletons keep the previous OpMode's hardware objects if `init()` throws part-way (`TransferMotor.motor`, `TurretServos.servos` / `loop` are not cleared first). V2TeleOp's `*Ok` flags hide this today. | Null the fields at the top of `init()` (as `Gate`, `Wedge`, `Flywheel` already do). |
| R13 | `tuning/V2BallSensorTuning.java:57-63` vs `robot/IntakeHardware.java:195-199` | The tuning OpMode never applies `BallSensors.GAIN`; the robot does. Once `GAIN` is set, thresholds captured in the tuning OpMode are for a different gain unless someone sets it by hand each time. | Apply `BallSensors.GAIN` in the tuning OpMode's start-up when it is set. |
| R14 | `Utils/IntakeLogic.java:414-427` | The empty timer starts as soon as the transfer is allowed and the top pair reads empty. If the balls take longer than `emptyDebounceSec` to reach the top sensor, SHOOT flips to INTAKE and the gate closes on them. | Tune `emptyDebounceSec` against the real travel time; consider "seen a ball at least once" before arming. |
| R15 | `Vision/Limelight.java:158-168`, `:109-123`, `:324-338` (protected, unused) | For the Limelight stage: `getPositionFromTargetTranslation` uses the **legacy** `Turret` goal constants and `Turret.INSTANCE.getTurretAngle()` (0 on V2); `distanceFromTag` returns 0 and the yaw getters return -1 as "no data"; `getAveragedSnapshotPose` sleeps 20 ms per sample on the loop thread. | Handle in the approved Limelight stage. |

#### Copied wiring that can drift

| Where | Copy of | Drift risk |
|---|---|---|
| `tuning/V2TurretTuning.java:131-146` | `TurretServos.init()` | Uses the `TurretServos` constants, so names, directions, ratio and sign cannot drift. The structure can: a different encoder class in `TurretServos` would not follow. |
| `tuning/V2MechanismTest.java:93-117` | `Intake.init`, `TransferMotor.init`, `Gate`, `Hood` | Intake: name is sync-tested; **direction is not** (if `Intake.java` ever sets one, the tool won't). Transfer / gate / hood use the constants. |
| `Utils/BringUpLogic.java:75` (`FORWARD_SIGNS`) | signs in `Drivetrain.drive()` | The unit test re-implements the formula instead of reading `Drivetrain.java`, so a change in `drive()` would not fail it. |

#### Weak or missing tests

- **V2TeleOp loop ordering.** Only the part inside `ShooterLogic.cycleStep` is tested. Not
  testable while they live in the OpMode: the hardware command order, the
  `requireShooterReady = REQUIRE && (configured || !FEED_WITHOUT_SHOOTER)` expression
  (`V2TeleOp.java:212`), the READY rumble edge, the button toggles and the Dpad Up reset.
  Suggest moving that one expression into a pure helper with a 4-row test.
- **cycleStep.** No test through `cycleStep` for: READY dropping mid-feed (transfer pauses, gate
  stays open); measured speed going NaN mid-SHOOT; the driver toggling SHOOT -> INTAKE mid-feed;
  the fallback-speed path; a second SHOOT entry after EMPTIED.
- **IntakeLogic overrides.** Missing: fire override with the gate unconfigured; reverse during the
  FULL run-on; reverse in SHOOT, then release (does the start delay continue?); the stale-timer case
  (R4); a test that documents the uncounted manual intake in SHOOT (R5).
- **Match rules are not guarded by tests.** A source-text test (same style as
  `HardwareNamesSyncTest`) could assert: no `com.acmerobotics` import in `teleop/`; no
  `com.qualcomm` / `android` import in `Utils/`.

#### README / checklist vs code

- Checklist A.4 and `tuning/README.md` described the sign check that B1 showed was not working.
  Now true.
- Stale code comments (nit): "Not used by any OpMode yet" at `robot/IntakeHardware.java:28`, `:88`
  and `robot/TurretHardware.java:26` (V2TeleOp uses all three);
  `robot/IntakeHardware.java:150` says `Utils/IntakeTransferController` (it is
  `Utils/IntakeLogic.IntakeTransferController`).
- `robot/Pinpoint.java:77` says heading is `[0, 360)`; the SDK returns -180 to 180
  (`robot/README.md` already says so).
- `BUILD_DAY_CHECKLIST.md` header says "Generated ... Stage I" but it includes Stage J tools (nit).
- R6 above: checklist A.0 and `teleop/README.md` do not say the intake auto-runs once tuned.

#### Dead code (nit, no action taken)

`Drivetrain.turnSpeed` / `setTurnSpeed` / `getTurnSpeed`; `BallPassCounter.setCount` (unreachable
through the controller); `TurretServos.snapshot` / `restore` (no Autonomous yet);
`HiveTargets.reset()` (no OpMode calls it); all of `Vision/Limelight`, legacy `robot/Turret`,
`ShooterTables`, `Interpolator` (no OpMode); `Turret.zeroAngleOffset()` (empty).

#### Match rules

No violation found. `teleop/V2TeleOp` has no Dashboard import or call; no robot class sends
Dashboard data; no actuator command in any `init` / `init_loop` beyond the `setPower(0)` calls the
checklist already lists; 8 motors / 7 servos by name. With today's placeholders the only powered
paths are the drivetrain, the intake while a trigger is held, and power 0 to the turret servos.

### The 10 highest-risk places for the first day on a real robot

1. **Turret into a hard stop** (R2): no runaway cutoff in TeleOp; relies on the sign convention,
   the limits and the encoder all being right. `robot/TurretHardware.java`, `Utils/TurretControl.java`.
2. **Flywheel overspeed** with one bad encoder while `MISMATCH_TPS` is NaN (R1); bang-bang is
   full power. `robot/ShooterHardware.java`, `Utils/ShooterLogic.java:205`.
3. **Homing in the wrong pose**: holding Cross in init declares "turret is at home". If it is not,
   every limit is offset and the limit guard protects the wrong place. `teleop/V2TeleOp.java:240-242`.
4. **Positional servos jump on their first command** (gate CLOSED on the first loop after Start,
   hood, wedge): wrong `OPEN_POS` / `MIN_POS` / `LEFT_UP` values drive into a stop at full speed.
   `robot/IntakeHardware.java:121-126`, `robot/ShooterHardware.java:185-191`, `robot/Wedge.java:89-96`.
5. **Intake at full power**, direction never set in code, and auto-running once sensors are tuned
   (R6). `robot/Intake.java`, `Utils/IntakeLogic.java:371-374`.
6. **Drivetrain directions and mixing from the old robot** (protected). Blocks first, "Tune: V2
   Drive Test". `robot/Drivetrain.java:42-54`.
7. **Pinpoint offsets, directions, start pose (0,0,0) and DECODE corner poses**: every aim angle
   and shot distance depends on them. `robot/Pinpoint.java:30-39`, `teleop/V2TeleOp.java:49-50,123`.
8. **CRServo creep at power 0** from the first loop (R8). `teleop/V2TeleOp.java:341-351`.
9. **Ball count / G407** holes (R5) and the early EMPTIED switch (R14). `Utils/IntakeLogic.java`.
10. **Loop time** with 4 I2C color sensors plus Pinpoint: slows the turret unwrap (R11) and the
    bang-bang flywheel. `robot/IntakeHardware.java:203-207`.

Also keep in mind `FEED_WITHOUT_SHOOTER = true` (R7) and that Cross is both "home turret" (init)
and "fire override" (SHOOT).

### Stream 0 results

- Files changed: `robot/ShooterHardware.java`, `tuning/V2MechanismTest.java`,
  `robot/README.md`, `tuning/README.md`.
- Files created: `TeamCode/src/test/.../tuning/FlywheelEncoderCheckSignTest.java`, `REVIEW_REPORT.md`.
- Compile: `BUILD SUCCESSFUL`. Tests: **426 tests in 34 classes, 0 failures, 0 errors, 0 skipped**
  (424 + 2 new).

### Stream 0 open questions

1. R4 (stale debounce timers): fix it? It changes counting behavior slightly.
2. R2: do you want the TeleOp turret to cut power on an invalid reading / runaway? I think yes,
   before the first powered turret test.
3. R1: should a large encoder mismatch be on by default (a non-NaN `MISMATCH_TPS` needs a
   measured value, which I can't invent)?

---

## Stream 1 - Shoot on the move (pure logic, not wired in)

### What was built
- `Utils/MovingShot.java` (new, no hardware imports, no static mutable state):
  - `compute(Inputs, Config, travelTimeTable)` -> `Result` (virtual aim point, effective
    distance, turret aim angle, travel time, residual, status).
  - Steps: latency lead (pose and heading predicted forward by `latencySec`) -> pivot position
    and velocity (v + omega x r) -> virtual target = target - pivot velocity x travel time, refined
    `ITERATIONS = 5` times with the distance to the virtual target.
  - Status: `NO_STATIC_AIM`, `DISABLED`, `CONFIG_UNSET`, `NO_VELOCITY`, `TOO_FAST`, `TABLE_EMPTY`,
    `BAD_TRAVEL_TIME`, `OK`. Every fallback returns the static aim computed by `TurretAim`.
  - Turret feasibility: `requiredTurretRateDps` and `feasibility` (`RATE_UNSET`, `NO_DATA`, `OK`,
    `TOO_FAST`). Status only; it does not change the aim.
  - `VelocityEstimator(tauSec)`: finite difference plus low-pass, NaN-safe, wrap-safe, `reset()`.
  - `V2Config`: `ENABLED = false`, `LATENCY_SEC`, `MAX_SOTM_SPEED_IN_PER_SEC`,
    `MAX_TURRET_RATE_DPS`, `VELOCITY_FILTER_TAU_SEC` all NaN, `loadTravelTime` empty.
- `MovingShotTest` (new, 36 tests): zero velocity equals static **exactly** (delta 0.0);
  perpendicular motion shifts the aim by v x T opposite to the motion; travel time and aim are
  continuous across distance; the virtual target's distance is used; iteration converges; rotation
  with and without a pivot offset; latency for position and heading; heading wrap; every fallback
  status; production config stays off; feasibility; the estimator (NaN, dt = 0, wrap, reset, filter).

### Pinpoint velocity (checked in the SDK sources)
`GoBildaPinpointDriver` (SDK 12.0.0) has `getVelX(DistanceUnit)`, `getVelY(DistanceUnit)` and
`getHeadingVelocity(UnnormalizedAngleUnit)`. `robot/Pinpoint.java` exposes none of them and keeps
the driver private, so the wrapper **cannot** supply velocity without an edit. It was not edited.
Options are written up in `Utils/README.md`.

### Not done, on purpose
- **Not wired into `V2TeleOp`.** `Utils/README.md` ("V2 shoot on the move") says where it would be
  called. The turret part needs a small addition to `TurretTargetSelector` (it takes a
  `HiveTargets`, not a point), which is a change to existing code.

### Files
- Created: `Utils/MovingShot.java`, `test/.../Utils/MovingShotTest.java`.
- Changed (docs only): `Utils/README.md`, `robot/README.md`, `teleop/README.md`, root `README.md`.

### Results
- Compile: `BUILD SUCCESSFUL`. Tests: **462 tests in 35 classes, 0 failures, 0 errors, 0 skipped.**
- One of my own new tests (`iterationConverges`) failed on its first run because the bound I wrote
  was wrong (I assumed a residual under 0.1 in after 5 passes; the real figure for that test's
  speed is 0.175 in). I corrected the test to assert the geometric shrink rate instead. No existing
  test was touched.

### Open questions / decisions
1. **`latencySec` NaN turns the whole feature off**, not just the lead. 0 is a valid "no lead".
   Say if you would rather NaN mean "lead of 0".
2. **Too-fast turret is a status only.** Should `TOO_FAST` feasibility also block feeding, or fall
   back to static aim?
3. **5 fixed passes.** They converge when (travel-time slope in s/in) x (speed in in/s) is well
   under 1. `Result.residualIn` exposes the last correction; there is no "not converged" status
   because the threshold would be an invented number.
4. **Velocity source:** `VelocityEstimator`, or the Pinpoint's own velocity (needs approval to
   edit `Pinpoint.java`, or reading the device by name)?
5. Class name is `MovingShot`; rename if the team prefers something else.

### Unsure about
- The physics model (ball inherits the pivot velocity fully; travel time depends only on
  distance) is the same simplification the DECODE code made. Untested on any robot.
- Whether the Pinpoint's velocity registers are in the field frame.

---

## Stream 2 - Kalman drift filter and drift logger (not wired in)

### The article could not be read
The fetch of the Medium article returned **HTTP 403**. Everything in this stream follows the
summary in the task brief, **not** the article text. In particular the Q method ("differences over
several lags divided by sqrt(lag)") is my reading of that one line. Please compare
`DriftFilter.randomWalkSigma` with the article before trusting its numbers.

### What was built
- `Utils/DriftFilter.java` (new, no hardware imports):
  - `AxisFilter(sigma, R, P0, gate)`: `predict(dt)`, `update(pinpoint, vision[, variance])`,
    `check(...)`, `reset()`, `getCorrected(pinpoint)`, telemetry accessors. Equations as in the
    brief. No default tuning values. Not configured = the Pinpoint value passes through unchanged.
    Gate NaN = every update rejected.
  - `PoseFilter(Config)`: x and y together, plus the age / speed / turn-rate checks (all NaN =
    every update rejected). An outlier on one axis rejects the reading for both.
  - `V2Config`: nine NaN placeholders.
  - Drift-logger statistics: `WindowAverager`, `lagSigma`, `randomWalkSigma`, `RunningStats`,
    `pasteLines`.
- `tuning/V2DriftLogger.java` (new): **"Tune: V2 Drift Logger"**, TUNING ONLY, sends **no actuator
  commands** (no motor or servo is looked up). Pinpoint x / y in 1 s windows -> Q; Limelight MT2
  (and MT1) position variance -> R; prints the paste lines.
- `DriftFilterTest` (new, 28 tests): the equations; seeded simulation (drifting Pinpoint, noisy
  vision at irregular times, 4 seeds, 600 s each) with bounded and converging error; every injected
  30 in outlier rejected; no vision = estimate holds and P grows linearly; reset; not-configured
  pass-through; dt = 0 / negative / NaN; NaN inputs; a 2,000,000-step run and a tiny-R run with P
  staying positive; `PoseFilter` gating; the statistics.

### Decisions I made (please confirm)
1. **Heading is left uncorrected.** MegaTag 2 takes the Pinpoint heading as an input, so heading
   drift is not observable from it. A separate heading filter on MegaTag 1 yaw is possible later;
   I did not build one because MT1 yaw quality on V2 is unknown and a wrong heading correction
   would corrupt the MT2 positions too. Reasoning is in `Utils/README.md`.
2. **`update(pinpointValue, visionValue, variance)`** instead of the brief's
   `update(visionValue, variance)`: the innovation needs the Pinpoint value at that moment.
3. **`reset()` takes no pose.** The filter stores no pose; after the Dpad Up corner reset the
   drift is simply 0 again.
4. **Vision statistics were possible without editing `Limelight.java`**, using its public methods
   (`initialize`, `setRobotOrientation`, `getRawResult`, `getMegaTagPose`, `getMT1Pose`).
5. `LAGS = {1, 2, 4, 8}` windows and `MIN_DIFFS_PER_LAG = 8` are algorithm choices, not robot
   values. RMS about zero is used, so a steady creep also counts as drift.

### Things to know
- **The Q method reads low**: averaging inside each 1 s window shrinks the differences (about 18%
  at lag 1, about 8% for the average of the four lags). The unit test accepts 0.75x to 1.1x. I kept
  the method as described rather than add a correction the article may not have.
- The drift logger starts the Limelight (`initialize()`), and `Limelight.stop()` is a no-op in
  that class, so the camera keeps polling after the OpMode ends.
- Whether the Pinpoint heading is the yaw the Limelight expects for MT2 is unverified.
- The tag IDs and the field conversion in `Limelight.java` are still DECODE's.
- Not wired into `Limelight.java`, `V2TeleOp` or anywhere else. The integration plan (MT2 updates,
  reset on Dpad Up, relation to the old 0.95 / 0.05 blend at
  `FTC6183-Offseason-Kristian/.../teleop/Teleop.java:514-515`) is in `Utils/README.md`.

### Files
- Created: `Utils/DriftFilter.java`, `tuning/V2DriftLogger.java`,
  `test/.../Utils/DriftFilterTest.java`.
- Changed (docs only): `Utils/README.md`, `tuning/README.md`, `Vision/README.md`, root
  `README.md`, `BUILD_DAY_CHECKLIST.md`.

### Results
- Compile: `BUILD SUCCESSFUL`. Tests: **490 tests in 36 classes, 0 failures, 0 errors, 0 skipped.**

---

## Final summary

### Per stream
| Stream | Outcome |
|---|---|
| 0 Review | 1 definite bug fixed (B1, flywheel hand-spin check ignored direction), with a failing test first. 15 risks, 3 drift points, weak-test list, top-10 first-day risks: recommendations only. |
| 1 Shoot on the move | `Utils/MovingShot` + 36 tests. Default off, all NaN, **not wired in**. |
| 2 Drift filter | `Utils/DriftFilter` + 28 tests, `tuning/V2DriftLogger`. All NaN, **not wired in**. |

### Verified, and how
- **Compiled:** `./gradlew :TeamCode:compileDebugJavaWithJavac` -> `BUILD SUCCESSFUL` (only the
  existing "source value 8 is obsolete" warnings).
- **Unit-tested on a PC:** `./gradlew :TeamCode:testDebugUnitTest` -> `BUILD SUCCESSFUL`,
  **490 tests, 36 classes, 0 failures, 0 errors, 0 skipped** (baseline 424 in 33; +2, +36, +28).
- **Run on a robot:** nothing. The two new OpMode-level pieces (`V2DriftLogger`, the
  `V2MechanismTest` change) have only been compiled.
- No existing test was changed, weakened or deleted.

### git status at the end (nothing committed)
```
 M BUILD_DAY_CHECKLIST.md
 M CLAUDE.md                      <- already modified before this run; not touched by me
 M README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Vision/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/ShooterHardware.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/V2MechanismTest.java
?? REVIEW_REPORT.md
?? TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/DriftFilter.java
?? TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/MovingShot.java
?? TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/V2DriftLogger.java
?? TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/DriftFilterTest.java
?? TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/MovingShotTest.java
?? TeamCode/src/test/java/org/firstinspires/ftc/teamcode/tuning/FlywheelEncoderCheckSignTest.java
```
Hard limits checked with `git diff`: `Pinpoint.java`, `Limelight.java`, `Drivetrain.java`,
`Intake.java`, legacy `Turret.java`, `ShooterTables.java`, `Interpolator.java`, `V2TeleOp.java` and
every Gradle file have **no diff**. The old DECODE repo has no changes. The two new `Utils` files
have no hardware, Dashboard or Android imports.

### Java changes to existing code (the whole list)
- `robot/ShooterHardware.java`: `Flywheel` keeps the signed encoder speeds and has two new
  getters. Nothing else changed; control still uses the absolute values.
- `tuning/V2MechanismTest.java`: the two `encoderPair` calls and one telemetry line use the
  signed getters.

### Decisions you need to make
1. **B1**: confirm the fix (it adds two getters to a robot class).
2. **R1 flywheel overspeed with one dead encoder** and **R2 no turret runaway protection in
   TeleOp**: I recommend fixing both before the first powered test. Neither was touched.
3. **R4** stale ball-counter timers, **R5** ball-count holes (G407), **R6** intake auto-run note:
   fix or accept.
4. Stream 1: does `latencySec = NaN` mean "feature off" (current) or "no lead"? Should a too-fast
   turret block feeding? Which velocity source?
5. Stream 2: confirm "heading left uncorrected"; confirm the Q method against the article; choose
   who owns P0, gate, age and motion limits.
6. Wiring either feature into `V2TeleOp` / `Limelight.java` is a separate stage that needs your
   plan approval.

### Things I was unsure about
- The article's exact Q procedure (not readable).
- That `getVelocity()` sign follows `setDirection` on the real hub (true in the SDK source; B1
  relies on it).
- Whether the Pinpoint velocity registers are field-frame.
- Tests: 29 of the 33 existing test classes were reviewed by method inventory only.
- READMEs were not re-verified sentence by sentence; only the claims listed in Stream 0.
- `README.md` and `BUILD_DAY_CHECKLIST.md` still carry their older wording elsewhere (for example
  the checklist header says "Stage I"); I only added to them.

---

## Fix run (2026-11-14, on top of `e3e2579`) - INCOMPLETE: stopped by the usage limit

### Fix 1 - drift sigma estimator bias: DONE
- Hypothesis verified by seeded simulation (400 runs x 300 s at 50 Hz per lag, RMS of differences):

| Lag | raw / true (measured) | predicted sqrt(1 - 1/(3L)) | corrected / true |
|---|---|---|---|
| 1 | 0.8156 | 0.8165 | 0.9989 |
| 2 | 0.9114 | 0.9129 | 0.9983 |
| 4 | 0.9559 | 0.9574 | 0.9984 |
| 8 | 0.9746 | 0.9789 | 0.9956 |

- Combined (average of 4 lags): corrected 0.9988 x true, raw 0.9155 x true. One 600 s run: worst
  error of 20 seeds 8.9%.
- Change: `DriftFilter.randomWalkSigma` is now corrected; new `randomWalkSigmaRaw`,
  `lagSigmaCorrected`, `windowAverageBias`; `lagSigma` unchanged (raw). The drift logger shows
  corrected per-lag values, pastes the corrected value and shows the raw one for comparison.
- Tests: new `DriftSigmaBiasTest` (7 tests; tolerances: 2% averaged over 400 runs per lag, 15% for
  one 10-minute run). No existing test changed.
- Files: `Utils/DriftFilter.java`, `tuning/V2DriftLogger.java`, `Utils/README.md`,
  `tuning/README.md` (note appended at the END of each file, not merged into its section),
  `test/.../Utils/DriftSigmaBiasTest.java`.
- Result before the logger/README edits: compile `BUILD SUCCESSFUL`, **497 tests in 37 classes, 0 failures**.
- Unsure: with 1 sample per window the correction over-reads by 22% (a loop slower than the
  window); lag 8 is 0.4% further low than predicted (small-sample RMS bias);
  `WindowAverager` windows can be one loop period wider than 1 s (not corrected).

### Fix 2 (flywheel overspeed) and Fix 3 (turret runaway / stale): NOT STARTED (no code changed)
Design notes only, for whoever resumes:
- Fix 2: `FlywheelController.update(..., v1, v2)` controlling on the FASTER reading; READY needs both
  within tolerance; `maxTps` NaN = CONFIG_UNSET power 0; new statuses ENCODER_MISMATCH, OVERSPEED;
  `mismatchTps` NaN = runs but never READY. The fixtures of `FlywheelControllerTest`,
  `FlywheelFallbackTest` and `ShooterCycleTest` would need `maxTps` / `mismatchTps` set (no assertion
  change). `ShooterHardwareTest.nanMismatchDisablesCheck` (`measuredTps(0, 1000, NaN) == 500`) is the
  assertion that encodes the unsafe average; plan was to leave it and stop using the average for control.
- Fix 3: `RunawayDetector` has no "power but no motion" check, so a stale check must be added next to
  it; plan was a guard inside `TurretControl.TurretLoop` (NaN thresholds = power 0), reset by `home()`.
- FINAL doc sync (`BUILD_DAY_CHECKLIST.md`, root `README.md`) NOT done.

---

## Resume run (2026-11-20, on top of `e3e2579`, still uncommitted)

The prompt file `C:\Users\cryst\OneDrive\Desktop\resume-prompt.txt` was **empty (0 bytes)**; the
instructions were taken from the text pasted in the same message. Fix 1 was not redone.
Baseline before any change: compile `BUILD SUCCESSFUL`; **497 tests in 37 classes, 0 failures**
(this also confirms the Fix 1 logger/README edits compile and pass).

### Fix 2 - flywheel overspeed with a dead or mismatched encoder: DONE

**Requirement:** a dead, unplugged or stale encoder on one motor must never make the healthy
motor go above the target.

**Design (`Utils/ShooterLogic.FlywheelController`):**
- New `update(mode, nowSec, distanceIn, tps1, tps2)` takes **both** readings. Bang-bang runs on
  the **faster** reading, so a low, dead (0) or stuck-low reading can't raise the power.
- READY uses the **larger** of the two errors, so both motors must be in tolerance.
- New `Config.maxTps` (NaN = refuses to run: power 0, `CONFIG_UNSET`) and `Config.mismatchTps`
  (beyond it: power 0, `ENCODER_MISMATCH`; NaN = runs but **never READY**).
- New statuses: `TARGET_ABOVE_MAX` (table / fallback target above `maxTps`: power 0),
  `OVERSPEED` (either reading above `maxTps`: power 0), `ENCODER_MISMATCH` (one reading NaN, or
  the difference is above `mismatchTps`: power 0). Not latched: re-checked every loop.
- Order: NOT_SHOOT_MODE, TABLE_EMPTY, NO_TARGET_DISTANCE, CONFIG_UNSET (band or maxTps NaN),
  TARGET_ABOVE_MAX, SPINNING_UP (both NaN), ENCODER_MISMATCH (one NaN), OVERSPEED,
  ENCODER_MISMATCH (difference), then bang-bang with CONFIG_UNSET (ready settings or
  mismatchTps NaN) / SPINNING_UP / READY.
- The old `update(mode, nowSec, distanceIn, measuredTps)` and `cycleStep(..., measuredTps, ...)`
  are kept and use the one reading for **both** motors (documented: never pass an average).
  A test checks they give exactly the same result as passing the value twice.

**Wiring:**
- `teleop/V2TeleOp`: new `FLYWHEEL_MAX_TPS = NaN` (UNVERIFIED); `mismatchTps = Flywheel.MISMATCH_TPS`;
  passes `getVelocity1Tps()` / `getVelocity2Tps()` to the two-reading `cycleStep`. Telemetry shows
  target / **faster** reading and `FLYWHEEL_MAX_TPS UNSET` / `MISMATCH_TPS UNSET` lines.
- `tuning/V2ShooterDataCollection`: new Dashboard value `maxTps` (NaN), `mismatchTps` from
  `Flywheel.MISMATCH_TPS`, both readings to the controller, the same two UNSET lines.
- `tuning/V2MechanismTest`: the FLYWHEEL step 2 speed cap and the coast timer now use the
  **faster** reading (R1 said the cap was also on the average).
- `robot/ShooterHardware.Flywheel`: new `getFasterTps()` and pure `fasterTps(v1, v2)`.
  `getMeasuredTps()` (average) is documented as telemetry only.

**Behavior change you should know about:** with today's placeholders nothing changes on the
robot (the flywheel was already off: empty tables, NaN band). Once the tables and band are set,
the flywheel **also needs `FLYWHEEL_MAX_TPS`** to run, and **`MISMATCH_TPS`** to ever be READY
(so SHOOT won't feed without the fire override until it is set). The same holds in
**Tune: V2 Shooter Data** (`maxTps`): points can't be logged until `MISMATCH_TPS` is set.

**Tests:**
- New `FlywheelTwoEncoderTest` (21 tests): a fake flywheel with one encoder at 0 (both
  sides, with and without `mismatchTps`), stuck low (300), stuck high (1200 and above maxTps);
  both NaN; one NaN; mismatch at and beyond the limit; overspeed on either encoder and recovery;
  target above max (table and fallback); bang-bang on the faster reading; maxTps NaN refuses;
  mismatchTps NaN runs but never READY; defaults NaN; invalid values throw; READY needs both;
  READY drops on either; one-reading overload equals two equal readings; `cycleStep` with a dead
  encoder gives power 0 and not ready. One test runs the OLD average behavior through the new
  controller (both readings halved) and shows the real speed reaching ~2x target, for the record.
- New `ShooterHardwareTest.fasterTpsIgnoresADeadEncoder` (1 test).
- **Fixture changes, no assertion changed:** `FlywheelControllerTest.cfg()`,
  `FlywheelFallbackTest.cfg()` and `ShooterCycleTest.build()` now set `maxTps = 5000` and
  `mismatchTps = 50` (TEST values, above every speed those tests use, max 1600). Without them every
  test that expects the flywheel to run would get `CONFIG_UNSET` with power 0, which is the new
  required-setting rule, not a regression.
- **`ShooterHardwareTest.nanMismatchDisablesCheck` was NOT changed.** It asserts
  `measuredTps(0, 1000, NaN) == 500`, the unsafe average, but after this fix that average is no
  longer used for control or for any cap (only telemetry), so the assertion now describes a
  telemetry value and is still true. I used the extra authorization for nothing.
- Two of my own new test expectations were wrong before the first run and were corrected
  before running: the fake flywheel's +80 / -20 steps made bang-bang oscillate wider than the
  ready tolerance (changed to +20 / -5), and (990, MAX+1) gives `OVERSPEED`, not
  `ENCODER_MISMATCH`, because overspeed is checked first. The first actual run passed.

**Results:** compile `BUILD SUCCESSFUL`; **519 tests in 38 classes, 0 failures, 0 errors,
0 skipped** (497 + 22).

**Docs:** `Utils/README.md` (FlywheelController, cycleStep), `robot/README.md` (Flywheel),
`teleop/README.md` (telemetry, `FLYWHEEL_MAX_TPS`), `tuning/README.md` (Shooter Data `maxTps`,
Mechanism Test cap and coast timer).

**Not verified / unsure:**
- Nothing ran on a robot. That both motors turn one wheel (so each encoder reads the wheel speed)
  is still an assumption (`robot/README.md`).
- With a dead encoder and `MISMATCH_TPS` set, the flywheel cycles on and off near
  `MISMATCH_TPS` (non-latching). Safe (far below target) but noisy; latching until SHOOT is left
  would be a later choice.
- `ENCODER_MISMATCH` during a fast spin-up: if the two encoders lag each other by more than
  `MISMATCH_TPS` while accelerating, power drops for that loop. Pick `MISMATCH_TPS` from the
  Mechanism Test's largest difference **during spin-up**, not only at steady speed.

### Fix 3 - turret runaway and stale-encoder protection in the match path: DONE

**Requirement:** in the turret loop used by V2TeleOp, power applied with no angle change
(stale / unplugged encoder) or motion against the command sends power 0 and a status latches
until re-homed or the OpMode restarts; with NaN thresholds the turret refuses to move.

**Design:**
- `Utils/TurretTuning.StallDetector` (new, next to `RunawayDetector`, which has no
  "power but no motion" check): while |power sent last loop| >= `minPower` with the same sign,
  the angle must move `minMoveDeg` within `stallSec`, else it trips and latches. Smaller power,
  a sign change or an unknown angle restart the window, so the slow final approach to a target
  can't trip it. NaN thresholds never trip; `thresholdsValid()`.
- `Utils/TurretControl`: new `GuardConfig` (5 thresholds, `UNSET` = all NaN) and `GuardStatus`
  (`OK`, `THRESHOLDS_UNSET`, `RUNAWAY_OPPOSITE_MOTION`, `RUNAWAY_ERROR_GROWING`,
  `STALE_NO_MOTION`, `STALE_ENCODER_INVALID`).
- **The guard is inside `TurretLoop.update()`**: after `tracker.update`, if the config is not
  valid -> power 0 (`THRESHOLDS_UNSET`). While homed and not tripped: an invalid (NaN) reading
  latches `STALE_ENCODER_INVALID` (this is review R2's "ignores `lastReadingValid()`"); then the
  existing `RunawayDetector` (reused, not copied; fed the target clamped into the limits) and
  the new `StallDetector`, both with the power sent on the previous loop. A trip sends 0 and
  latches. **Cleared by a successful `home()` or `restore()`** (a failed home keeps it), or a new
  loop (OpMode restart). Not homed = no checks (the controller already gives 0).
- The old 4-argument `TurretLoop` constructor now means `GuardConfig.UNSET` (never moves). The new
  5-argument one takes the thresholds.
- `robot/TurretHardware.TurretServos`: new constants `RUNAWAY_OPPOSITE_DEG`,
  `RUNAWAY_ERROR_GROWTH_DEG`, `STALL_SEC`, `STALL_MIN_MOVE_DEG`, `STALL_MIN_POWER`, all **NaN,
  UNVERIFIED**; `init()` passes them; new `getGuardStatus()`.
- `teleop/V2TeleOp`: telemetry `TURRET GUARD UNSET (...): power 0`, `TURRET <trip>: power 0 until
  re-homed ...`, or `Turret guard OK`. Homing still only happens in init (hold Cross), so in a
  match a trip lasts until the OpMode is restarted.
- `tuning/V2TurretTuning` was **not** changed (it keeps its own `RunawayDetector` and has no
  stall check). It does not print paste lines for the new constants; `tuning/README.md` step 12
  gives the order to set them by hand.

**Tests:**
- New `TurretGuardTest` (16 tests), with a fake turret (power -> physical angle -> geared encoder):
  normal move to target **identical** (every power, loop by loop) to a loop whose thresholds
  never trip, both directions; frozen encoder -> `STALE_NO_MOTION` within `stallSec` and stays at
  0 after the encoder comes back; NaN reading while homed -> `STALE_ENCODER_INVALID` latched;
  NaN before homing doesn't trip; reversed servo -> `RUNAWAY_OPPOSITE_MOTION` after a few degrees;
  `RUNAWAY_ERROR_GROWING` when that threshold is the smaller; re-home clears and moves again;
  failed home keeps the trip; restore clears; every single NaN / invalid threshold, null config
  and the 4-argument constructor refuse to move; the production `TurretServos` constants are
  invalid; `StallDetector` alone (timing, motion restarts, small power / sign change / NaN angle
  ignored, NaN thresholds, `thresholdsValid` bounds).
- **Fixture change, no assertion changed:** `TurretLoopTest.newLoop()` now passes
  `GuardConfig(1e6, 1e6, 1e6, 1.0, 1.0)` (TEST values that never trip). Without it the new
  "NaN thresholds = refuse to move" rule makes every test that expects power fail. I checked
  that no `TurretLoopTest` test calls `update()` with a NaN reading while homed, so the new
  invalid-reading latch doesn't change any of them.
- **Mutation checks (tests can fail):** with the guard call removed from `update()`, 7 of the 16
  `TurretGuardTest` tests failed; with Fix 2's `Math.max` changed to `Math.min`, 4 of the 21
  `FlywheelTwoEncoderTest` tests failed. Both files were restored from copies and the full suite
  re-run afterwards.

**Results:** compile `BUILD SUCCESSFUL`; **535 tests in 39 classes, 0 failures, 0 errors,
0 skipped** (519 + 16). All passed on the first run.

**Docs:** `Utils/README.md` (TurretLoop guard, StallDetector, class table), `robot/README.md`
(TurretServos constants, methods, why it can't move, open assumptions), `teleop/README.md`
(turret guard telemetry), `tuning/README.md` (step 12: how and in which order to set them).

**Not verified / unsure:**
- Nothing ran on a robot. The thresholds are NaN, so **the V2TeleOp turret now cannot move until
  five more constants are set** (on top of limits and gains). That is the requirement, but it is
  one more thing on build day.
- `ERROR_GROWING` restarts whenever the target changes (exact equality, as in the tuning OpMode).
  In TeleOp the aim target changes every loop while driving, so that check mostly acts while
  parked / stationary. Opposite motion and the stall check don't depend on the target.
- `STALE_ENCODER_INVALID` latches on a **single** NaN reading while homed. The analog encoder
  only returns NaN for a bad `getMaxVoltage()` or voltage, so this should be rare; if it happens,
  the turn count may really be wrong.
- A turret held against something at >= `STALL_MIN_POWER` (e.g. pushing at a limit stop placed
  inside the software limits) also trips `STALE_NO_MOTION`. That is intended (servo stall, R502).
- R12 (singleton fields not nulled before `init()` can throw) is still open: if `TurretServos.init()`
  throws part-way, the old loop object remains. V2TeleOp's `turretOk` flag hides it today.

### Doc sync: DONE
- `Utils/README.md` and `tuning/README.md`: the Fix 1 note that had been appended at the end of
  each file was **merged** into its section and the end-of-file copy removed. `Utils/README.md`
  "Drift-logger statistics" now describes `lagSigma` (raw), `windowAverageBias`,
  `lagSigmaCorrected`, `randomWalkSigma` (corrected) and `randomWalkSigmaRaw`; the old "Known
  bias ... reads a little low ... 0.75x to 1.1x" text (the uncorrected method) was removed. The
  class table lists the new methods. `tuning/README.md`: the Q row says the paste line is
  corrected and the raw value is shown; the "Q method reads a little low" caveat was replaced by
  the correction's assumptions. I checked `V2DriftLogger` really shows corrected per-lag values,
  pastes the corrected value and shows the raw one.
- `BUILD_DAY_CHECKLIST.md`: header fixed (Stage I + Stage J tools + review run + Fixes 1-3);
  C.1 has the five turret guard thresholds, the order to set them and an unplug check; C.3 has
  `MISMATCH_TPS` as **required** (NaN = never READY), the new `FLYWHEEL_MAX_TPS` row (NaN =
  refuses to run) and the order (hand-spin → Mechanism Test step 2 → `MISMATCH_TPS` → `maxTps`
  → band / ready → tables); C.6 Q row mentions the correction.
- Root `README.md`: turret guard, two-encoder flywheel safety, drift Q correction.

### Resume run: final state
- Compile `BUILD SUCCESSFUL`. Tests **535 in 39 classes, 0 failures, 0 errors, 0 skipped**
  (baseline 497 in 37; +22 Fix 2, +16 Fix 3).
- **Run on a robot: nothing.** Everything above is compiled and unit-tested on a PC only.
- Nothing committed, pushed, branched, reset or cleaned. `git diff` shows **no change** to
  `robot/Pinpoint.java`, `Vision/Limelight.java`, `robot/Drivetrain.java`, `robot/Intake.java`,
  `robot/Turret.java`, `Utils/ShooterTables.java`, `CLAUDE.md` or any Gradle file. The old DECODE
  repo has no changes.
- No existing test assertion was changed. Fixture-only changes: `FlywheelControllerTest.cfg()`,
  `FlywheelFallbackTest.cfg()`, `ShooterCycleTest.build()` (Fix 2: `maxTps`, `mismatchTps`),
  `TurretLoopTest.newLoop()` (Fix 3: never-tripping guard).
- New files: `test/.../Utils/FlywheelTwoEncoderTest.java`, `test/.../Utils/TurretGuardTest.java`
  (plus Fix 1's `DriftSigmaBiasTest.java` from before).

### What is left (not done in this run)
- Review items still open: **R3** (`chooseReachable` NaN), **R4** (stale ball-counter timers),
  **R5** (ball-count holes, G407), **R6** (intake auto-run note), **R12** (singleton fields not
  nulled in `TransferMotor.init` / `TurretServos.init`), **R13** (ball-sensor tuning ignores
  `GAIN`), **R14** (early EMPTIED), and the missing tests from Stream 0 (match-rule source test,
  extra `cycleStep` / IntakeLogic cases).
- New values that must be found on the robot before anything powered works as intended:
  `FLYWHEEL_MAX_TPS`, `MISMATCH_TPS`, the five turret guard constants.
- Decisions for you: whether `ENCODER_MISMATCH` should latch until SHOOT is left (today it is
  re-checked every loop); whether **Tune: V2 Turret** should print paste lines for the guard
  constants (today they are set by hand).
- Stage K+ (vision, ThriftyCam, turret travel) is still at the plan stage, waiting for answers.

---

## Run 3 - hardening (2026-11-20, on top of `b889418`, uncommitted)

Pre-check: `git log` shows `b889418 feat: flywheel overspeed guard, turret runaway/stale guard,
drift sigma correction, doc sync`, and the Resume run section marks Fix 2, Fix 3 and the doc sync
DONE, so the run went ahead. Working tree was clean at the start.
Baseline before any change: compile `BUILD SUCCESSFUL`; **535 tests in 39 classes, 0 failures**.
Nothing here has run on a robot: every result is "compiled" or "unit-tested on a PC".

### Item 5 - R12: singleton fields nulled at the top of init(): DONE (done first, see below)
- `robot/IntakeHardware.TransferMotor.init()`: `motor = null; lastPower = 0` before the lookup.
- `robot/TurretHardware.TurretServos.init()`: `servos = null; loop = null; lastNanos = 0` first.
- Failing test first: new `test/.../robot/SingletonInitResetTest` (2 tests). A good init with fake
  devices (`java.lang.reflect.Proxy`), then an init that throws (device missing), then
  `setDir` / `periodic` / `stop`: no call may reach the old devices, and `getGuardStatus()` is null.
  Before the fix: both failed (`[oldTransfer.setPower, oldTransfer.setPower]`; old encoder read and
  6 `setPower` calls on the old turret servos). After: both pass.
- Test note: the SDK's real `HardwareMap.get()` can't run on a PC (`Device.<clinit>` fails:
  Android device info), so the test overrides `get()` in a `HardwareMap` subclass with the same
  contract (device of that name and type, else `IllegalArgumentException`).
- Done before item 1 only because its test was written first; it touches no file the other
  items use.

### Item 1 - R4: stale BallPassCounter debounce timers: DONE
- New `BallPassCounter.clearTimers()`: forgets `presentSince` / `absentSince`, keeps count and
  armed state. `IntakeTransferController` calls it on every loop that skips `counter.update()`:
  INTAKE with the counter / threshold unset or the entry reading invalid, and every SHOOT loop
  (manual reverse already reset the counter; item 3 changes that branch and keeps the rule).
- Failing tests first (red run: `543 tests completed, 4 failed`, exactly these four, with an
  empty `clearTimers()` stub): `BallPassCounterTest.clearTimersRestartsThePresentDebounce`,
  `clearTimersRestartsTheAbsentDebounce`; `IntakeTransferControllerTest.staleTimerAfterShootGapDoesNotCountABlip`,
  `staleTimerAfterInvalidReadingsDoesNotCountABlip`. Also new and green from the start:
  `clearTimersKeepsCountAndArmedState`, `ballHeldThroughAGapStillCountsAfterTheDebounce`.
- No existing test changed.
- Results (items 5 + 1): compile `BUILD SUCCESSFUL`; **543 tests in 40 classes, 0 failures,
  0 errors, 0 skipped** (535 + 2 + 6).

### Item 2 - R14: empty timer arms only after a ball was seen at the top: DONE
- `IntakeTransferController`: new `topBallSeen` (getter `isTopBallSeen()`), set on any SHOOT loop
  where the top pair's reading is valid and <= `sensor2ThresholdIn`, **including** loops spent
  waiting for the gate / READY, under the fire override, or with a reverse held. Cleared on every
  mode change and on `EMPTIED`. Until it is set, the empty timer stays cleared, so SHOOT never
  auto-switches; status stays `WAITING_FOR_EMPTY` (or `GATE_UNCONFIGURED`) and the transfer keeps
  running. The driver can still leave SHOOT with Right bumper (tested). An invalid (NaN) reading
  is not a ball seen. No new status, so the telemetry text is unchanged.
- Failing tests first (red run: `550 tests completed, 5 failed`, exactly the five new ones that
  test the new rule, with an `isTopBallSeen()` stub returning false):
  `neverEmptiesUntilATopBallWasSeen`, `topBallSeenIsForgottenOnShootReentry`,
  `topBallSeenIsForgottenAfterEmptied`, `invalidTopReadingIsNotABallSeen`,
  `topBallSeenDuringFireOverrideCounts`. Also new, green from the start (behavior that already
  held): `driverCanStillSwitchToIntakeWithoutATopBall`, `topBallSeenIsFalseInIntake`.
- **Existing tests whose setup encoded the old behavior (fixture changed, assertions NOT
  changed):** each entered SHOOT with the top sensor empty from the very first loop and expected
  `EMPTIED` after the debounce. That is exactly the case R14 now refuses (no ball was ever seen).
  Each now gets **one loop with a ball at the top** at the start of the SHOOT session, which is
  the realistic case; every assertion and timing is as before:
  - `IntakeTransferControllerTest.emptyMustHoldForDebounceThenSwitchesToIntakeAndResetsCount`
    (one extra SHOOT loop with a ball before `start`).
  - `IntakeTransferControllerTest.emptyTimerDoesNotRunWhileWaitingForGate` (the first loop,
    during the gate delay, reads a ball; this now also covers "seen while waiting for the gate").
  - `FireOverrideTest.noAutoSwitchWhileHeldThenNormalAfterRelease` (the t = 0 override loop reads
    a ball).
  These three still passed on the OLD code after the fixture change (checked in the red run), so
  the change did not weaken them.
- `ShooterCycleTest.fullCycleInV2TeleOpOrder` needed nothing (its top sensor reads a ball first).
- Results: compile `BUILD SUCCESSFUL`; **550 tests in 40 classes, 0 failures, 0 errors,
  0 skipped** (543 + 7).
- Behavior note: entering SHOOT with **zero** balls (or with the top sensor misaimed) now never
  auto-returns to INTAKE; the driver must press Right bumper. Docs: see item 10 / the README
  rows listed there.

### Item 3 - R5: reverse counts down instead of resetting; reset warning: DONE
- `BallPassCounter.updateReverse(present, nowSec)`: same debounces and the same armed state as
  `update()`, but a counted pass is -1 (floor 0). `update()` and `updateReverse()` share one
  private `step(present, now, delta)`, so `update()`'s behavior is unchanged.
- `IntakeTransferController`, reverse branch (still first, still only while held):
  - **intake reverse** (alone or with transfer reverse), either mode: if the counter and entry
    threshold are set and the entry reading is valid, the entry sample goes to `updateReverse`;
    otherwise the timers are cleared (R4) and the count is unchanged;
  - **transfer reverse alone**: count unchanged, timers cleared;
  - no `counter.reset()` any more.
- **Triangle still resets** (`resetCount()`), and now sets `isCountResetWarning()` until the next
  `EMPTIED`. Reverse doesn't set it. `COUNT_RESET_WARNING = "count reset: balls may still be held,
  G407"`; `V2TeleOp.addIntakeTelemetry()` adds that line while the warning is set (the only
  V2TeleOp change outside item 7; item 3 asked for this telemetry).
- Failing tests first (red run: `564 tests completed, 12 failed`, all for the expected reason):
  `BallPassCounterTest.reversePassCountsDownOnceWithFloorZero`, `reverseNanTimeThrows`;
  `IntakeTransferControllerTest.intakeReversePassesCountDownToZero`,
  `intakeReverseBlipShorterThanDebounceDoesNotCountDown`,
  `transferReverseNeverChangesCountEvenWithPasses`, `bothReversesCountDownOnPasses`,
  `intakeReverseInShootCountsDown`, `intakeReverseWithInvalidEntryReadingKeepsCount`,
  `ballCountedThenSpatOutAtOnceIsNotCountedDown`, `manualResetWarnsUntilEmptied`, plus the two
  changed tests below. Green from the start: `reverseBlipDoesNotCountDown`,
  `reverseUnconfiguredNeverCountsDown`, `reverseDoesNotSetTheResetWarning`,
  `resetWarningTextIsTheAgreedOne`.
- **Two existing assertions encoded the old rule, so they were changed (and the tests renamed,
  since the old names stated the old rule):**
  - `IntakeTransferControllerTest.intakeReverseOnlyWhileHeldAndResetsCount` ->
    `intakeReverseOnlyWhileHeldAndKeepsCountWithoutAPass`: `assertEquals(0, o.count)` ->
    `assertEquals(2, o.count)` (2 balls, no ball passed the entry sensor during the reverse loop).
    The output assertions (MANUAL_REVERSE, -1, 0, CLOSED; then INTAKING) are unchanged.
  - `IntakeTransferControllerTest.transferReverseOnlyWhileHeldAndResetsCount` ->
    `transferReverseOnlyWhileHeldAndNeverChangesCount`: `assertEquals(0, o.count)` ->
    `assertEquals(4, o.count)`, and the next loop from `INTAKING, 1, 1` to `FULL, 0, 0`: with 4
    balls still counted the intake must stay stopped (G407). This is the case R5 called unsafe
    (a transfer-reverse tap with 4 balls held reset the count to 0 and restarted the intake).
  - Not changed: `FireOverrideTest.manualReverseWins`, `reverseOverridesInShootAndKeepsGateFollowingMode`,
    `reverseOverridesUnsetSensors`, `bothReversesTogether` (no count assertion).
- Known limit (tested, documented): a ball counted in and still at the entry sensor when reverse
  starts is not counted down (the counter is disarmed). The count stays **high** (intake stops
  early), never low. Manual intake in SHOOT is still not counted (R5 remainder, not asked).
- Docs: `Utils/README.md` (BallPassCounter `updateReverse` / `clearTimers`; controller
  `isCountResetWarning`, `isTopBallSeen`; status table `MANUAL_REVERSE`, `WAITING_FOR_EMPTY`,
  `EMPTIED`; rules for R14 and R4), `teleop/README.md` (Left trigger / Circle / Triangle rows,
  R14 paragraph, telemetry line), `BUILD_DAY_CHECKLIST.md` (Appendix B ball count row; C.4
  intake timing row for R14). These also cover items 1 and 2.
- Results: compile `BUILD SUCCESSFUL`; **564 tests in 40 classes, 0 failures, 0 errors,
  0 skipped** (550 + 14).

### Item 4 - R3 and travel range in TurretAim.chooseReachable: DONE
- Every equivalent `desired + k*360` is considered (closed form: the k range from ceil / floor
  with one rounding-correction step each, no loop over turns). Inside the limits: nearest to
  `currentDeg`; ties and a non-finite `currentDeg` go to the smallest |k|, then k > 0, which is
  the old candidate order (desired, +360, -360). None inside: the nearest limit to any
  equivalent, same tie rule.
- **Non-finite `desiredDeg`, `minDeg` or `maxDeg` -> `Choice(NaN, false)`** (R3). The non-finite
  limits case is an addition I made: with every k considered, an infinite limit has no finite
  answer, and a NaN limit used to return a real-looking angle too. `TurretTargetSelector` checks
  all of these before calling, so V2TeleOp behavior is unchanged. `minDeg > maxDeg` still throws.
- Failing tests first (red run: `575 tests completed, 9 failed`): `nonFiniteDesiredIsNoChoice`,
  `nonFiniteLimitIsNoChoice`, `windowAwayFromZeroUsesTwoTurnsUp` (the brief's example: limits
  [400, 700], desired -170 -> 550), `windowBelowZeroUsesTwoTurnsDown`,
  `wideRangePicksTheEquivalentNearestCurrentAmongAll` (old: 370, new: 730),
  `desiredOutsideTheUsualRangeIsAlsoReduced`, `unreachableFarWindowReturnsTheNearestLimitOfAnyEquivalent`,
  `nonFiniteCurrentPicksTheSmallestTurn`, `limitsExactlyOnEquivalentsAreReachable`.
  Green on both old and new code: `tieKeepsTheOldOrderDesiredFirst` and
  `matchesTheOldThreeCandidateRuleOnNormalLimits` (the old method copied verbatim into the test,
  compared on a grid: 6 limit pairs inside (-540, 540) x 52 desired x 28 current angles).
- No existing test changed; the 4 existing `chooseReachable` tests pass unchanged.
- Docs: `Utils/README.md` (TurretAim key methods).
- Results: compile `BUILD SUCCESSFUL`; **575 tests in 40 classes, 0 failures, 0 errors,
  0 skipped** (564 + 11).
- Item 5 docs (added after item 4): `robot/README.md` TransferMotor `init` and TurretServos
  "before init()" notes.

### Item 6 - R13: Tune: V2 Ball Sensors applies BallSensors.GAIN: DONE
- `tuning/V2BallSensorTuning.runOpMode()`: right after getting the sensors (before the loop),
  `if (!Float.isNaN(BallSensors.GAIN))` every found sensor gets `setGain(BallSensors.GAIN)`, the
  same rule as `BallSensors.init()`. The gain buttons then work from there. `GAIN` is NaN today,
  so nothing changes until it is set. `setGain` is sensor configuration, not an actuator command
  (no G403 issue); it runs in init as before for the sensor lookups.
- Failing test first: new `test/.../tuning/BallSensorTuningGainTest` (2 tests, source text, like
  `FlywheelEncoderCheckSignTest`): `setGain(BallSensors.GAIN)` guarded by
  `!Float.isNaN(BallSensors.GAIN)`, placed before the main loop. Red run: `577 tests completed,
  2 failed` (both); green after.
- Limit: a source-text test proves the call is there, not that the sensor accepts the gain.
- Docs: `tuning/README.md` (the gain paragraph).
- Results: compile `BUILD SUCCESSFUL`; **577 tests in 41 classes, 0 failures, 0 errors,
  0 skipped** (575 + 2).

### Item 7 - requireShooterReady extracted into a pure helper: DONE
- New `Utils/ShooterLogic.requireShooterReady(require, flywheelConfigured, feedWithoutShooter)`
  = `require && (flywheelConfigured || !feedWithoutShooter)`, the same expression.
- `teleop/V2TeleOp.init()`: the one line now calls it with `REQUIRE_SHOOTER_READY`,
  `flywheelConfigured`, `FEED_WITHOUT_SHOOTER`. `git diff` of V2TeleOp for the whole run is this
  line plus item 3's telemetry line, nothing else.
- Failing test first: `ShooterCycleTest.requireShooterReadyTruthTable` (the 4 rows with
  REQUIRE = true, plus the 4 REQUIRE = false rows, all false). Red with a stub returning false
  (`578 tests completed, 1 failed`); green after.
- Docs: `Utils/README.md` (new "requireShooterReady" section, Config table row),
  `teleop/README.md` (shooter note).
- Results: compile `BUILD SUCCESSFUL`; **578 tests in 41 classes, 0 failures, 0 errors,
  0 skipped** (577 + 1).

### Item 8 - missing cycleStep and IntakeLogic override tests: DONE (tests only, no code change)
These test **current** behavior (no behavior change, so no red run is expected); all passed on
their first run. Each asserts concrete outputs, so a behavior change would fail it.
- `ShooterCycleTest` (through `ShooterLogic.cycleStep`, V2TeleOp's order):
  - `readyDropMidFeedPausesTransferAndGateStaysOpen`: error 60 > dropTol: READY drops, transfer
    0 (`WAITING_FOR_GATE`), gate stays OPEN, bang-bang power 1; back at speed the transfer
    resumes on the READY loop (start delay not repeated).
  - `speedReadingLostMidShootStopsFlywheelAndPausesFeed`: both readings NaN -> `SPINNING_UP`,
    power 0, transfer paused, gate open; one NaN -> `ENCODER_MISMATCH`, power 0.
  - `driverSwitchToIntakeMidFeedStopsEverythingAndKeepsCount`: SHOOT -> INTAKE mid-feed:
    `NOT_SHOOT_MODE`, power 0, gate CLOSED, `INTAKING`, count 2 kept, hood sends nothing.
  - `fallbackSpeedPathFeedsWithoutADistance`: distance NaN with `fallbackTps` 900 (TEST value):
    target 900, `usingFallback`, hood `NO_TARGET_DISTANCE`; READY and feeding at 900.
  - `secondShootEntryAfterEmptiedStartsFresh`: after `EMPTIED`, the next SHOOT entry needs the
    READY hold, the gate and the transfer start delay again, and (R14) `EMPTIED` again after a
    ball was seen and the top stays empty for the debounce.
- `FireOverrideTest.overrideWithGateUnconfiguredStillRunsTransfer`: `FIRE_OVERRIDE`, transfer
  +1, output gate OPEN (the Gate wrapper sends nothing when unconfigured); on release the
  transfer waits for shooterReady.
- `IntakeTransferControllerTest`:
  - `reverseDuringFullRunOnStopsTransferAndRestartsTheRunOn`: reverse during the FULL run-on:
    transfer 0, count 4 (R5); on release the run-on **runs `runOnSec` again** (the reverse
    clears `fullSince`). Current behavior, not obviously wrong; see decisions.
  - `reverseInShootDoesNotRestartTheTransferStartDelay`: the start delay keeps counting from the
    gate opening while a reverse is held; `reverseHeldPastTheStartDelayFeedsAtOnceOnRelease`.
  - `manualIntakeInShootIsNotCounted`: documents the R5 remainder: Right trigger in SHOOT takes
    balls past the entry sensor uncounted; a manual switch back keeps the low count (G407).
  - The R4 stale-timer case was added in item 1.
- Results: compile `BUILD SUCCESSFUL`; **588 tests in 41 classes, 0 failures, 0 errors,
  0 skipped** (578 + 10).

### Item 9 - match-rule source-text test: DONE
- New `test/.../MatchRuleSourceTest` (5 tests, package `org.firstinspires.ftc.teamcode`):
  - `teleopHasNoDashboardCode`: no `com.acmerobotics.` in any `teleop/*.java` code line (imports
    **and** fully qualified names; comments ignored).
  - `utilsHasNoHardwareOrAndroidCode`: no `com.qualcomm.` or `android.` in any `Utils/*.java` code
    line, same rules.
  - `noExceptionsAreListed` (the `EXCEPTIONS` set is empty, so any future exception has to be
    added there on purpose), plus 2 self-tests of the checker (finds imports, static imports and
    qualified names; ignores comments and lookalikes such as `notandroid`).
- **Exceptions: none.** `teleop/` has only `V2TeleOp.java` (no Dashboard). Every import in
  `Utils/*.java` is `org.firstinspires.ftc.teamcode.*` or `java.*`. This includes the legacy
  `ShooterTables` / `Interpolator`.
- Mutation check: a temporary `teleop/ZzMutationCheck.java` with
  `import com.acmerobotics.dashboard.FtcDashboard;` made `teleopHasNoDashboardCode` fail with the
  file and line; the file was deleted right after (checked with `ls` and `git status`).
- Limits: it reads `teleop/` and `Utils/` only (not `robot/`: `Drivetrain` / `Pinpoint` carry
  `@Config` by design, checklist §1.2). It is a text check, not a check of what runs.
- Results: compile `BUILD SUCCESSFUL`; **593 tests in 42 classes, 0 failures, 0 errors,
  0 skipped** (588 + 5).

### Item 10 - docs (R6, R8) and stale comments: DONE
- **R6 (intake auto-runs once tuned):** `teleop/README.md` (new callout under the V2TeleOp
  intro: once `SENSOR1_THRESHOLD_IN` and the two counter debounces are set, INTAKE runs the intake
  at `POWER_ON` = 1.0 and the transfer with no button held from the first loop after Start; first
  run on blocks, hand on STOP) and `BUILD_DAY_CHECKLIST.md` A.0 (the "nothing moves" box now
  lists the two by-design exceptions, plus a box for the first Start after tuning on blocks).
- **R8 (CRServo creep at power 0):** same callout and a new A.0 box: the turret servos get
  power 0 every loop from the first loop; watch for creep; trim the neutral (Tune: V2 Turret
  safety rule 10). Checked in `TurretTuning.RunawayDetector` / `StallDetector` before writing it:
  **the turret guard cannot catch creep** (checks only while homed; runaway needs a nonzero power
  sent, stall needs >= `STALL_MIN_POWER`).
- **Stale comments fixed** (comment-only changes): "Not used by any OpMode yet" removed from
  `robot/IntakeHardware.TransferMotor`, `IntakeHardware.Gate` and `robot/TurretHardware.TurretServos`
  ("Used by teleop/V2TeleOp"); `IntakeHardware.BallSensors` now names
  `Utils/IntakeLogic.IntakeTransferController`.
- **Not fixed (protected file):** `robot/Pinpoint.java:77` still says heading `[0, 360)`; the SDK
  returns -180..180 (`robot/README.md` and the V2TeleOp telemetry label already say so). Needs
  the Pinpoint owner's OK.
- Already fixed in the resume run: the checklist header ("Stage I").
- Root `README.md`: tests paragraph (source-text tests incl. `MatchRuleSourceTest`, the
  fake-device `SingletonInitResetTest`) and a "Review Run 3" status bullet.
- Results: compile `BUILD SUCCESSFUL`; **593 tests in 42 classes, 0 failures, 0 errors,
  0 skipped** (docs and comments only).

### Item 11 - report only (no code change)

#### (a) Does the flywheel cut power on ENCODER_MISMATCH, or only block READY?
**It cuts power.** `FlywheelController.update` returns `off(ENCODER_MISMATCH, ...)` (power 0,
`ready = false`, READY hold reset) both when exactly one reading is NaN and when
`|tps1 - tps2| > mismatchTps` (`Utils/ShooterLogic.java`, the two `ENCODER_MISMATCH` returns).
Not latched: re-checked every loop. With `mismatchTps` NaN there is no mismatch check at all
(runs on the faster reading, never READY).

Facts that matter for the comparison (checked in `robot/ShooterHardware.Flywheel.update()`):
- A reading is NaN **only** when the flywheel is not configured, and then both are. A configured
  motor with an **unplugged / dead encoder reads 0**, not NaN. So in practice the "one NaN"
  branch never fires from the hardware; the dead-encoder case is the difference branch.
- Bang-bang runs on the **faster** reading and `OVERSPEED` checks **both** readings against
  `maxTps`.

Argument:
- **Overspeed protection comes from "control on the faster reading" + `OVERSPEED`, not from the
  mismatch cut.** The real wheel can only exceed the target if *both* readings under-read. A
  single dead (0) or stuck-low encoder is the slower one and is ignored; a stuck-high or
  higher-scaled encoder is the faster one and makes the wheel run *slow* (safe). So if mismatch
  only blocked READY, a dead encoder would give a wheel held correctly at target, never READY,
  no feeding without the override: also safe against overspeed.
- **What the cut adds:** a fail-safe stop for failure modes nobody listed, and an obvious symptom
  (flywheel won't run) instead of a quiet "never READY".
- **What it costs (performance, not safety):** (1) **spin-up transients**: at full-power
  acceleration the two readings can differ by acceleration x read skew (and by load / backlash);
  a loop above `mismatchTps` gives power 0 for that loop, so spin-up chatters and READY comes
  later. (2) With one dead encoder it limit-cycles: power 1 until the good reading passes
  `mismatchTps`, then 0, coast, repeat (low speed, safe, noisy, wastes battery).
- **Neither design catches both encoders dead.** Both read 0: no mismatch, faster = 0, bang-bang
  holds **power 1 indefinitely**, and `OVERSPEED` never sees a high reading. That is the one
  real overspeed hole left. A "spin-up timeout" (power on for T s and the faster reading still
  below X) would close it; it needs two new UNVERIFIED NaN settings.
- **My view:** keep the cut (current behavior). Its downside is performance only, and it is the
  conservative default while nothing has run on the robot. Pick `MISMATCH_TPS` from the
  **spin-up** data (checklist C.3 already says so). If spin-up chatter is a problem on the robot,
  the safe relaxation is "block READY only while the faster reading is below the target", not
  dropping the cut altogether. Separately, decide on the spin-up timeout (decision below).

#### (b) Turret guard: does the stall check ignore small power and the settled-at-target case?
- **Small power: yes.** `TurretTuning.StallDetector.update` only counts while
  `|power sent last loop| >= minPower` with the same sign. Smaller power, a sign change or an
  invalid angle restart the window.
- **Settled at target: only implicitly.** There is no explicit "error within X deg" exemption.
  It relies on the PD output at the settled error being below `STALL_MIN_POWER`
  (`power = kP * error - kD * rate`, so 0 rate gives `kP * error`). The controller zeroes power
  only *at or beyond* a software limit.
- **False-trip risks (each latches `STALE_NO_MOTION` until an OpMode restart + re-home, which
  in a match means no turret for the rest of the match):**
  1. **Parked short of the target in the servo deadband / stiction:** if `kP * |residual error|
     >= STALL_MIN_POWER` and the CRServos don't move at that power, it trips after `STALL_SEC`
     while the turret is "settled". The likeliest false trip with P-heavy gains.
  2. **Load changes:** low battery late in the match, cable drag, or the robot on a slope lower
     the torque, so a power that moved the turret in the pit may not move it in a match.
  3. **External contact inside the soft limits** (a game element, another robot, a hand):
     trips by design (R502 stall), but is match-ending.
  4. **Slow tracking:** if the target creeps (driving slowly) and the turret follows with
     power >= `STALL_MIN_POWER` but moves less than `STALL_MIN_MOVE_DEG` per `STALL_SEC`. Low
     risk if `STALL_MIN_POWER` really is a power at which the turret moves briskly (checklist C.1).
  - No false trip from encoder noise (noise looks like motion, which makes the check less
    sensitive) or from oscillation (sign changes restart the window).
- Options (not done): an explicit "|error| <= X deg = no stall check" setting (NaN placeholder);
  a re-home path during the match (today homing only happens in init); a non-latching first
  stage (power 0 for a moment, then retry once).

### Extra (remaining budget): line-by-line review of the 29 inventoried test classes (report only, no edits)
All 29 were read in full this run: 6 while working on the items (`BallPassCounterTest`,
`IntakeTransferControllerTest`, `TransferStartDelayTest`, `TurretAimTest`, `robot/GateTest`,
`robot/TransferMotorTest`), and the other 23 afterwards (`AnalogTurretEncoderTest`, `WedgeTest`,
`BringUpLogicTest`, `DistanceTableTest`, `FlywheelControllerTest`, `FlywheelFallbackTest`,
`GateLogicTest`, `HiveTargetsTest`, `HoodSelectorTest`, `SensorPairCombinerTest`,
`SharedDistanceTest`, `ShotLogTest`, `ThresholdCaptureTest`, `TurretControllerTest`,
`TurretDirectionTestTest`, `TurretEncoderTrackerTest`, `TurretJogRampTest`, `TurretLimitGuardTest`,
`TurretLoopTest`, `TurretRunawayDetectorTest`, `TurretTargetSelectorTest`, `TurretTuningMiscTest`,
`WedgeLogicTest`). No wrong assertion was found (none asserts behavior the code doesn't have).
Weak spots, most important first:

**Worth acting on**
1. `TurretTuningMiscTest.pasteLinesContent` asserts that `pasteLines` prints
   `public static final double KD = Double.NaN;`. `TurretController` **throws** on a NaN gain
   (`TurretControllerTest.nanGainThrows`; checked in `TurretControl.java:259`), so that pasted line
   would make `TurretServos.init()` throw and V2TeleOp would show `TURRET: not configured`. The
   test locks in a paste line that can't work. It only happens if someone sets `kD` to NaN on the
   Dashboard, but `pasteLines` should print a warning (or nothing) for a NaN gain instead.
2. **No test anywhere for an encoder step > 180 encoder degrees between two reads** (more than
   28.8 turret degrees per loop, review R11): `TurretEncoderTracker` then unwraps the wrong way.
   Every unwrap test uses steps of 100 deg or less. A test documenting the limit is missing.
3. `TurretEncoderTrackerTest.limitationWholeEncoderTurnIsUndetectable` doesn't simulate the
   turn: it is the same as `restoreSucceedsWhenUnchanged` (restore at the same raw value), and the
   "true angle would be 57.6" is only a comment. It documents the limit, but can't fail for it.
4. `TurretRunawayDetectorTest` has no test for a target that changes by a tiny amount every loop.
   `ERROR_GROWING` restarts on any target change (exact equality), so in TeleOp while driving
   that check never runs (noted in the resume run). The behavior is real, but no test shows it.
5. **Singleton state across test classes:** `WedgeTest.notConfiguredBeforeInit`,
   `setPositionsWithoutServosDoesNothing` and `FlywheelEncoderCheckSignTest.signedReadingsAreNaNBeforeInit`
   assume `Wedge.INSTANCE` / `Flywheel.INSTANCE` were never initialized in the same JVM. True
   today (Gradle runs every class in one JVM, and only the new `SingletonInitResetTest`
   initializes singletons: `TransferMotor` and `TurretServos`, which it leaves in the failed-init
   state, i.e. uninitialized). A future test that inits Wedge or Flywheel would break them,
   depending on the order the classes run in.
6. `WedgeTest.setPositionsWithoutServosDoesNothing` ends with `Wedge.INSTANCE.command(null)` and
   no assertion and no expected exception, so it only proves "doesn't throw".
7. `BringUpLogicTest.forwardSignsMatchDriveFormula` restates the `Drivetrain.drive()` formula in
   a comment instead of reading `Drivetrain.java` (already in the Stream 0 drift table).

**Minor (tautological, sign-only, or one case of several)**
- Tautological: `SensorPairCombinerTest.singleSensorBehavesExactlyAsBefore` `assertEquals(400,
  steps)` (the loop always runs 400 times; the real comparison in the loop is fine);
  `SharedDistanceTest.v2TargetsStartUnset` compares the up CELL with the class's own constants;
  `DistanceTableTest.shotTablesAreEmptyUntilCollected` `assertFalse(!Double.isNaN(...))` (double
  negative, repeats `isEmpty`).
- Sign-only where an exact value is known: `TurretControllerTest.neverPushesFurtherPastMax` /
  `...PastMin` (`p <= 0` / `p >= 0`; the code gives exactly 0.0), `pastLimitStillAllowedToComeBack`,
  `noWrapAroundChasing`.
- NaN tested, infinity not: `TurretControllerTest` (target / current), `HoodSelectorTest`
  (distance), `FlywheelFallbackTest` (distance with a fallback set), `AnalogTurretEncoderTest`
  (volts), `GateLogicTest` (delay), `TurretTargetSelectorTest` (heading / robotY NaN not tested,
  only robotX).
- One invalid case of several: `HiveTargetsTest.badInitialIndexThrows` (blue = 2 only),
  `badCellIndexThrows` (-1 only); `TurretEncoderTrackerTest.badSignThrows` (0 only);
  `TurretLoopTest.nullArgumentThrows` (null source only); `TurretRunawayDetectorTest.thresholdsValid`
  (no negative / infinite); `IntakeTransferControllerTest.sensor1DebounceUnsetOrReadingNaNIsUnconfigured`
  (present debounce NaN only, not absent); `ThresholdCaptureTest` (negative readings untested).
- `GateLogicTest.delayHoldsThenOpens` / `firstEverCallInShootStartsTheDelay` /
  `reenteringShootRestartsDelay` assert exactly at the delay boundary (1.5 - 1.0). They pass
  because those differences are exact in binary; other tests deliberately stay off boundaries.

---

## Run 3: final state

### Results (real numbers)
- Compile: `./gradlew :TeamCode:compileDebugJavaWithJavac` -> `BUILD SUCCESSFUL` (only the existing
  "source/target value 8 is obsolete" and deprecation notes).
- Tests: `./gradlew :TeamCode:testDebugUnitTest` -> `BUILD SUCCESSFUL`, **593 tests in 42 classes,
  0 failures, 0 errors, 0 skipped** (counted from the JUnit XML reports). Baseline 535 in 39:
  +58 tests (item 5: 2, item 1: 6, item 2: 7, item 3: 14, item 4: 11, item 6: 2, item 7: 1,
  item 8: 10, item 9: 5), +3 classes (`SingletonInitResetTest`, `BallSensorTuningGainTest`,
  `MatchRuleSourceTest`).
- Every behavior change had a red run first (items 1-7, counts given per item). Items 8 and 9 add
  tests of current behavior (green on first run; item 9 also mutation-checked).
- **Run on a robot: nothing.** Everything is compiled and unit-tested on a PC only.

### Item status
| Item | Status |
|---|---|
| 1 R4 stale counter timers | DONE |
| 2 R14 empty timer needs a ball seen first | DONE |
| 3 R5 reverse counts down, transfer reverse keeps count, reset warning | DONE |
| 4 R3 + any travel range in `chooseReachable` | DONE |
| 5 R12 singletons nulled in `init()` | DONE |
| 6 R13 ball-sensor tuning applies `GAIN` | DONE |
| 7 `requireShooterReady` helper + test | DONE |
| 8 missing cycleStep / override tests | DONE |
| 9 match-rule source test | DONE (no exceptions) |
| 10 docs R6 / R8, stale comments | DONE, except `Pinpoint.java:77` (protected) |
| 11 report: (a) flywheel mismatch, (b) stall false trips | DONE (report only) |
| Extra: line-by-line test review | DONE (report only) |

Nothing was reverted, and no item failed repeatedly.

### Existing tests changed (all named and explained in items 2 and 3)
- Assertions changed (they encoded the old "reverse resets the count" rule; renamed because the
  old names stated that rule): `intakeReverseOnlyWhileHeldAndResetsCount` ->
  `...AndKeepsCountWithoutAPass`, `transferReverseOnlyWhileHeldAndResetsCount` ->
  `...AndNeverChangesCount`.
- Fixture only (one loop with a ball at the top added, assertions unchanged, still green on the
  old code): `emptyMustHoldForDebounceThenSwitchesToIntakeAndResetsCount`,
  `emptyTimerDoesNotRunWhileWaitingForGate`, `FireOverrideTest.noAutoSwitchWhileHeldThenNormalAfterRelease`.
- No test deleted, none weakened.

### Hard limits checked
- `git diff` is empty for `robot/Pinpoint.java`, `Vision/Limelight.java`, `robot/Drivetrain.java`,
  `robot/Intake.java`, `robot/Turret.java`, `Utils/ShooterTables.java`, `CLAUDE.md` and every
  Gradle file. V2TeleOp: only the item 7 line and the item 3 telemetry line.
- Old DECODE repo: not opened for writing. `git status` there could not run ("detected dubious
  ownership": the folder is owned by Administrators). I did **not** add a `safe.directory`
  exception to your global git config.
- No commit, push, branch, reset or clean. No refactor, rename or move of code (two **test
  methods** were renamed, see above). No new robot values: the only new constant is the warning
  text that item 3 asked for.

### git status at the end (nothing committed)
```
 M BUILD_DAY_CHECKLIST.md
 M README.md
 M REVIEW_REPORT.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/IntakeLogic.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/ShooterLogic.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/TurretAiming.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/IntakeHardware.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/TurretHardware.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/V2TeleOp.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/V2BallSensorTuning.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/BallPassCounterTest.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/FireOverrideTest.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/IntakeTransferControllerTest.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/ShooterCycleTest.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/TurretAimTest.java
?? TeamCode/src/test/java/org/firstinspires/ftc/teamcode/MatchRuleSourceTest.java
?? TeamCode/src/test/java/org/firstinspires/ftc/teamcode/robot/SingletonInitResetTest.java
?? TeamCode/src/test/java/org/firstinspires/ftc/teamcode/tuning/BallSensorTuningGainTest.java
```
`git diff --stat`: 19 files changed, 1369 insertions, 72 deletions (before this final section);
line endings unchanged (same stat with `--ignore-cr-at-eol`).

### Decisions you need to make
1. **R14 trade-off:** entering SHOOT with no balls (or a misaimed top sensor) now never
   auto-returns to INTAKE; the driver presses Right bumper. Fine, or do you want telemetry for
   it (e.g. "no ball seen at top yet")? I didn't add one, to keep V2TeleOp changes to the two
   allowed lines.
2. **R5 remainder:** manual intake in SHOOT is still uncounted (count can be low, G407). Count it
   in SHOOT too, or keep it as a driver rule?
3. **Run-on after a reverse** (item 8 test): releasing a reverse during FULL restarts the
   transfer run-on (`runOnSec` again). Keep or change?
4. **Flywheel, both encoders dead** (item 11a): bang-bang holds power 1 forever and nothing
   detects it. Add a spin-up timeout (two new NaN settings)? Keep the mismatch power cut
   (my recommendation) or relax it to "block READY" during spin-up?
5. **Turret stall false trips** (item 11b): add an explicit "settled within X deg = no stall
   check" setting, and/or a way to re-home or clear a trip during a match?
6. `Pinpoint.java:77` comment (`[0, 360)` -> -180..180): OK to edit the protected file for a
   comment only?
7. `pasteLines` printing `KD = Double.NaN` (test review, item 1): change `pasteLines` to warn
   instead?
8. The `chooseReachable` non-finite **limits** case now returns NaN (I added it alongside R3);
   confirm.

---

## Run 4 (2026-11-21, on top of `1324ce9`, uncommitted)

Pre-check: `git log --oneline -5` starts with `1324ce9 feat: hardening run 3 (ball count, debounce,
travel range, tests, docs)`; working tree clean at the start. Baseline before any change: compile
`BUILD SUCCESSFUL`; **593 tests in 42 classes, 0 failures** (same as the end of Run 3).
Nothing here has run on a robot: every result is "compiled" or "unit-tested on a PC".

### Item 1 - flywheel spin-up timeout (both encoders dead): DONE
- `Utils/ShooterLogic.FlywheelController`: new `Config.minSpinupTps` and `Config.spinupTimeoutSec`
  (both NaN), new status `ENCODER_DEAD`, getter `isEncoderDeadLatched()`.
  - Rule: on a loop where bang-bang commands power 1 and the **faster** reading is `<= minSpinupTps`,
    a timer runs; after `spinupTimeoutSec` (`>=`) power 0 and `ENCODER_DEAD`, **latched**. Any loop
    with power 0 (bang-bang 0 or any `off` status) or a reading above `minSpinupTps` restarts the timer.
  - Latch: checked right after `NOT_SHOOT_MODE` (so it wins over everything else in SHOOT, target
    NaN). Cleared only by a loop with the mode not SHOOT.
  - **Either setting NaN = the flywheel refuses to run** (power 0, `CONFIG_UNSET`, same line as
    `bangBandTps` / `maxTps`). The brief says "Both settings NaN = refuses"; I read it as "each one
    NaN = refuses", the fail-closed reading (a timeout without a speed, or the reverse, can't work).
  - Validation as the other speeds: NaN or finite > 0, else `IllegalArgumentException`.
- One encoder dead: the healthy one is the faster reading and rises above `minSpinupTps`, so this
  check never fires; the mismatch check (item 2) owns that case.
- Hardware: `robot/ShooterHardware.Flywheel.MIN_SPINUP_TPS`, `SPINUP_TIMEOUT_SEC` (NaN, UNVERIFIED),
  next to `MISMATCH_TPS`. Passed to the controller by `teleop/V2TeleOp` and
  `tuning/V2ShooterDataCollection`; both show `SPIN-UP CHECK UNSET ...: flywheel off` while either is
  NaN, and V2TeleOp shows `FLYWHEEL ENCODERS DEAD: power 0 until you leave SHOOT` on the status.
  In Shooter Data, RB off (mode INTAKE) clears the latch.
- **Behavior change for the robot:** today both are NaN, so the flywheel is off in V2TeleOp and in
  Tune: V2 Shooter Data until they are set (it was already off: `FLYWHEEL_MAX_TPS` is NaN).
- Failing tests first: new `test/.../Utils/FlywheelSpinupTimeoutTest` (17 tests). Red run with a
  compile-only stub (enum value + the two fields, no logic): **610 tests, 12 failed**, exactly the
  12 that need the new rule (`bothEncodersZeroCutsPowerAfterTheTimeout`,
  `encoderDeadIsLatchedWhileInShoot`, `bothEncodersZeroInTheFakeFlywheelTrips`, `tooSlowSpinUpTrips`,
  `readingAtExactlyMinIsNotAbove`, `timerRestartsWhenPowerIsCutOrTheReadingIsAboveMin`,
  `nanSpinupSettingsRefuseToRun`, three validation tests, `latchClearedOnLeavingShoot`,
  `cycleStepWithBothEncodersDeadGivesPowerZero`). Green from the start (behavior that already held):
  `oneEncoderDeadDoesNotTripTheSpinupCheck`, `slowButValidSpinUpDoesNotTrip` (passes 100 tps at
  0.42 s with a 0.5 s limit, then reaches the target), `powerZeroIsNotCommandedSoNoTrip`,
  `defaultConfigHasSpinupSettingsUnset`, `healthyRunAfterClearingReachesReady`.
- **Existing tests: fixture only, no assertion changed.** Because NaN now means "refuses to run",
  every existing flywheel fixture had to set the two new settings. They got **inert** TEST values
  (`minSpinupTps = 1`, `spinupTimeoutSec = 1000`), so no existing test can reach the timeout:
  `FlywheelControllerTest.cfg()`, `FlywheelFallbackTest.cfg()`, `FlywheelTwoEncoderTest.cfg()`,
  `ShooterCycleTest` (setup and `fallbackSpeedPathFeedsWithoutADistance`). All of them passed in the
  red run with the fixture change (the stub ignored the fields), and pass after.
  `FlywheelControllerTest.defaultConfigIsAllUnsetAndOff` (default Config = `CONFIG_UNSET`, power 0)
  is unchanged and still green.
- Results: compile `BUILD SUCCESSFUL`; **610 tests in 43 classes, 0 failures, 0 errors, 0 skipped**
  (593 + 17).

### Item 2 - mismatch cut only after MISMATCH_HOLD_SEC, never latched: DONE
- `FlywheelController.Config.mismatchHoldSec` (NaN; NaN or finite >= 0, else
  `IllegalArgumentException`). Rule, on loops with two valid readings:
  - `|tps1 - tps2| > mismatchTps` starts a timer (cleared as soon as they agree within
    `mismatchTps`, and on every loop without two valid readings or out of SHOOT);
  - timer `>= mismatchHoldSec`: power 0, `ENCODER_MISMATCH`, every loop while it lasts (not a
    one-loop pulse); **not latched**: the first loop the readings agree, bang-bang runs again;
  - shorter, or hold **NaN**: status `ENCODER_MISMATCH`, **bang-bang power keeps running on the
    faster reading**, not READY (READY hold reset), so a brief spin-up mismatch never cuts power.
  - `mismatchHoldSec = 0` = cut on the first mismatch loop, i.e. exactly the pre-Run-4 rule.
- Not changed, on purpose: **one NaN reading still cuts at once** (it can only happen with the
  flywheel unconfigured, see Run 3 item 11a); `OVERSPEED` is still checked first and cuts at once.
  The mismatch timer keeps running through an `OVERSPEED` loop (readings were valid).
- The spin-up check (item 1) runs on the "status only" mismatch loops too. With one dead encoder the
  healthy reading is the faster one, so neither it nor the cut can overspeed the wheel
  (`nanHoldWithOneDeadEncoderNeverOverspeeds`).
- Hardware: `Flywheel.MISMATCH_HOLD_SEC` (NaN, UNVERIFIED), passed by V2TeleOp and Shooter Data. The
  mismatch telemetry line no longer says "power 0" unconditionally: with the hold NaN it says
  `never READY (MISMATCH_HOLD_SEC unset: no power cut)`, else `power 0 if it lasts MISMATCH_HOLD_SEC`.
- **Behavior change on the robot side:** with `MISMATCH_HOLD_SEC` NaN (today) a mismatch no longer
  cuts power, it only blocks READY. That is what the brief asks ("NaN = never cut, status only"). It
  is safe against overspeed for a single bad encoder (control on the faster reading + `OVERSPEED`,
  Run 3 item 11a), but a dead encoder now gives a wheel held at target that never becomes READY
  instead of a wheel that won't spin. See decisions.
- Failing tests first: new `test/.../Utils/FlywheelMismatchHoldTest` (15 tests). Red run with a
  field-only stub: **625 tests, 8 failed**, exactly the ones needing the hold:
  `briefSpinUpMismatchDoesNotCut`, `mismatchShorterThanHoldTwiceDoesNotAddUp`,
  `sustainedMismatchCutsAfterTheHold`, `recoveryAfterTheCutIsImmediateAndNotLatched`,
  `leavingShootClearsTheHoldTimer`, `nanHoldNeverCutsButShowsTheStatusAndIsNeverReady`,
  `negativeHoldRejected`, `infiniteHoldRejected`. Green from the start (rules that stay):
  `zeroHoldCutsOnTheFirstMismatchLoop`, `mismatchDuringTheHoldBlocksReady`,
  `nanHoldWithOneDeadEncoderNeverOverspeeds`, `nanHoldWithoutMismatchCanBeReady`,
  `oneNaNReadingStillCutsAtOnce`, `overspeedStillCutsAtOnceDuringAMismatch`, `defaultHoldIsUnset`.
  One expectation in my own new test was wrong before the first run (power 1 instead of 0 in
  `mismatchDuringTheHoldBlocksReady`: the wheel sat inside the band from a power-0 start); fixed
  before the red run, with a comment.
- **Existing tests: fixture only, no assertion changed.** The same five fixtures as item 1 got
  `mismatchHoldSec = 0` (the old immediate cut), so `FlywheelTwoEncoderTest.mismatchBeyondLimitIsOff`,
  `cycleStepWithDeadEncoderGivesPowerZeroAndNotReady`, the fake-flywheel tests and the ShooterCycleTest
  mismatch case still test the exact behavior they tested before. They passed in the red run and after.
- Results: compile `BUILD SUCCESSFUL`; **625 tests in 44 classes, 0 failures, 0 errors, 0 skipped**
  (610 + 15).

### Item 3 - turret stall settle exemption (SETTLED_DEADBAND_DEG): DONE
- `Utils/TurretControl.GuardConfig`: new field `settledDeadbandDeg` and a 6-argument constructor.
  The existing 5-argument constructor is kept and means NaN (no exemption), so every existing caller
  and test is unchanged. `isValid()`: NaN is valid (optional); a set value must be finite > 0, else
  `THRESHOLDS_UNSET` (power 0, fail-closed like the other thresholds).
- `TurretLoop.checkGuard`: after the runaway checks, if `|angle - clamped target| <= settledDeadbandDeg`
  the stall check is skipped **and its window restarts** (`stall.reset()`, which only clears the
  window: a trip would already have latched). So pushing time from before the deadband never counts
  after leaving it. The target is the clamped one, the same the controller and the runaway check use.
  Runaway checks (opposite motion, error growing) still run inside the deadband.
- Hardware: `robot/TurretHardware.TurretServos.SETTLED_DEADBAND_DEG` (NaN, UNVERIFIED, optional),
  passed to the `GuardConfig` in `init()`. NaN keeps today's behavior: the turret still moves once
  the five Fix 3 thresholds are set; this one is not required.
- Failing tests first: new `test/.../Utils/TurretSettleExemptionTest` (9 tests; fake turret with a
  physical stop, kP 0.2 so 1 deg of error still pushes with 0.2 >= `STALL_MIN_POWER` 0.1). Red run
  with a field-only stub: **634 tests, 3 failed**: `stoppedJustShortOfTheTargetWhilePushedDoesNotTrip`
  (stuck 1 deg short of 45 with power 0.2 for 6 s: OK with a 2 deg deadband),
  `leavingTheDeadbandStartsAFreshStallWindow` (0.2 s of stale pushing, 1 s inside the deadband, then
  outside: needs a full `STALL_SEC` again), `nanDeadbandIsValidAndInvalidValuesRefuseToMove` (0, -1,
  infinity). Green from the start: `sameCaseWithoutTheExemptionTripsAsBefore` (NaN and the
  5-argument constructor still trip), `stuckOutsideTheDeadbandStillTrips` (5 deg short),
  `staleEncoderFarFromTheTargetStillTrips`, `normalMoveIsIdenticalWithAndWithoutTheExemption`,
  `fiveArgumentConstructorHasNoExemption`, `productionDeadbandIsUnset`.
- No existing test changed (`TurretGuardTest`, `TurretLoopTest` use the 5-argument constructor).
- **Trade-off this adds (new risk, by design of the request):** an encoder that freezes while its
  reading is inside the deadband is no longer caught by the stall check. If `kP * |error|` there is
  `>= STALL_MIN_POWER`, the turret can keep turning slowly with nobody noticing, until a hard stop
  (R502 stall). Without the exemption (NaN) that case trips `STALE_NO_MOTION` after `STALL_SEC`.
  Mitigation: keep the deadband small, so that `kP * SETTLED_DEADBAND_DEG` is close to
  `STALL_MIN_POWER` (then the exemption only covers pushes the stall check would barely see). See
  decisions.
- Results: compile `BUILD SUCCESSFUL`; **634 tests in 45 classes, 0 failures, 0 errors, 0 skipped**
  (625 + 9).

### Item 4 - ball count in SHOOT; keep across manual switches; reset only by EMPTIED / Triangle: DONE
- `Utils/IntakeLogic.IntakeTransferController.update`, SHOOT branch: the one line
  `counter.clearTimers()` became "if the counter, entry threshold and entry reading are set and
  valid: `counter.update(entry present, now)`, else `clearTimers()` (R4)". Same `BallPassCounter`,
  so the same debounces, armed state and `MAX_BALLS` cap. It runs at the top of SHOOT, so it also
  counts during the fire override, while waiting for the gate / READY, and with the top sensor unset.
- Not while a reverse is held: the reverse branch returns before this (unchanged): intake reverse
  still counts **down** (Run 3 R5), transfer reverse alone keeps the count.
- Keep / reset rules: **no code change was needed.** A mode change never touched the counter
  (`mode != lastMode` only resets the full / empty / start-delay timers and `topBallSeen`), and the
  only `counter.reset()` calls are in `resetCount()` (Triangle) and `EMPTIED`. The new tests pin both.
- Failing tests first: new `test/.../Utils/BallCountInShootTest` (15 tests). Red run: **649 tests,
  8 failed**: 7 new (`entryPassesCountInShoot`, `entryPassesCountInShootWithoutManualIntakeToo`,
  `shootUsesTheSameDebounce`, `shootCountIsCappedAtMaxBalls`, `fireOverrideLoopsCountToo`,
  `manualShootToIntakeSwitchKeepsTheCount`, `triangleResetsInShoot`) plus the changed test below.
  Green from the start (rules that already held): `transferReverseInShootDoesNotCountUp`,
  `intakeReverseInShootStillCountsDown`, `unsetOrInvalidEntryReadingInShootNeverCounts`,
  `invalidGapInShootClearsTheTimers`, `ballAtTheSensorAcrossAModeSwitchCountsOnce`,
  `enteringShootKeepsTheCount`, `emptiedResetsTheCountGatheredInShoot`, `nothingElseResetsTheCount`.
- **One existing assertion changed (it encoded the old rule; renamed because the old name stated it):**
  `IntakeTransferControllerTest.manualIntakeInShootIsNotCounted` -> `manualIntakeInShootIsCounted`:
  `assertEquals(1, c.getCount())` -> `assertEquals(4, ...)` and the following
  `assertEquals(1, step(c, in(I)).count)` -> `assertEquals(4, ...)`. Same inputs (1 ball in INTAKE,
  then 3 entry passes in SHOOT with Right trigger): Run 3 wrote it to document exactly the
  "uncounted in SHOOT" remainder that this item removes. The `intakePower == 1` assertions in its
  loop are unchanged (manual intake in SHOOT still runs; see decisions).
- Note on a Run 3 test: `staleTimerAfterShootGapDoesNotCountABlip` still passes unchanged, but now
  because the SHOOT loops sample "absent" (they read `NO_BALL`), not because SHOOT skipped the
  sample. The R4 gap case in SHOOT (an invalid reading) is now covered by
  `invalidGapInShootClearsTheTimers`.
- Known limits (documented, not changed):
  - The count in SHOOT counts balls **in** only; balls shot out are not counted down until `EMPTIED`
    resets to 0. So the count can be **high** in SHOOT (safe for G407: the intake stops early), never low.
  - Manual intake in SHOOT is **not stopped** at 4 (only INTAKE ignores Right trigger at `FULL`). The
    count is right now, but nothing acts on it in SHOOT. See decisions.
  - If a ball is counted at the entry while the top sensor stays empty for `EMPTY_DEBOUNCE_SEC`
    (ball stuck between the two sensors), `EMPTIED` resets the count to 0 with that ball inside.
- Results: compile `BUILD SUCCESSFUL`; **649 tests in 46 classes, 0 failures, 0 errors, 0 skipped**
  (634 + 15).

### Item 5 - turret paste lines never print a NaN gain: DONE
- `Utils/TurretTuning.pasteLines`: `KP`, `KD` and `MAX_POWER` go through a new private
  `gainLine(name, v)`: a finite value prints the paste line as before; a non-finite one (NaN or
  infinite) prints `// KD: not tuned, leave the current value` (same for KP / MAX_POWER) instead of
  `public static final double KD = Double.NaN;`. `MIN_DEG`, `MAX_DEG` and `HOME_ANGLE_DEG` still print
  `Double.NaN` (NaN = unset is their safe meaning). `javaNumber` is unchanged (still used for the
  telemetry line in V2TurretTuning). 0.0 is a real value and still prints (`KD = 0.0`).
- **The one existing assertion changed, as the brief asked:** `TurretTuningMiscTest.pasteLinesContent`
  `assertTrue(l.contains("public static final double KD = Double.NaN;"))` ->
  `assertTrue(l.contains("// KD: not tuned, leave the current value"))` plus
  `assertFalse(l.toString().contains("KD = Double.NaN"))`. **Why:** `TurretController` throws on a
  NaN gain (`TurretControllerTest.nanGainThrows`), so pasting that line makes `TurretServos.init()`
  throw and V2TeleOp shows `TURRET: not configured` (Run 3 test review, item 1). The test locked in a
  paste line that can't work. All its other assertions are unchanged.
- New tests (same class): `untunedGainsPrintACommentNeverNaN` (NaN, +infinity, NaN: three comments, no
  gain line has NaN or is a declaration), `tunedGainsStillPrintPasteLines`,
  `unsetLimitsAndHomeStillPrintNaN`. Red run: **652 tests, 2 failed** (`pasteLinesContent` with the
  changed assertion, `untunedGainsPrintACommentNeverNaN`); the other two were green from the start.
- Results: compile `BUILD SUCCESSFUL`; **652 tests in 46 classes, 0 failures, 0 errors, 0 skipped**
  (649 + 3).

### Item 6 - docs for the new settings and their order: DONE
- `BUILD_DAY_CHECKLIST.md`: header (Run 4); **C.3 order** now: A.4 hand-spin PASS -> Mechanism Test
  step 2 -> `MISMATCH_TPS` -> `MISMATCH_HOLD_SEC` (or leave NaN) -> `MIN_SPINUP_TPS` +
  `SPINUP_TIMEOUT_SEC` (required: NaN = flywheel off in V2 TeleOp **and** Shooter Data) -> `maxTps` /
  `FLYWHEEL_MAX_TPS` -> band and ready -> tables; three new C.3 rows; the `MISMATCH_TPS` row wording
  (cut after the hold); two new C.3 check boxes (both encoders unplugged -> `ENCODER_DEAD`; healthy
  full-power spin-up never trips). **C.1**: new optional `SETTLED_DEADBAND_DEG` row, last in the
  guard order (NaN doesn't block the turret), guard check box note. Section 1.4 G407 and Appendix B
  ball count row: counting in SHOOT, keep / reset rules, SHOOT not capped at 4.
- `robot/README.md`: Flywheel rows `MISMATCH_TPS` (reworded), `MISMATCH_HOLD_SEC`,
  `MIN_SPINUP_TPS`, `SPINUP_TIMEOUT_SEC`; TurretServos row `SETTLED_DEADBAND_DEG`; open assumptions.
- `Utils/README.md`: FlywheelController config table (3 new rows), status table (`ENCODER_DEAD`
  twice, the mismatch rows split into "cut" and "status only", `CONFIG_UNSET`), latch note and test
  names; BallPassCounter / controller counting rules; TurretLoop guard (settle exemption); `pasteLines`.
- `teleop/README.md`: Right trigger row, INTAKE/SHOOT summary, telemetry lines, placeholder table.
- `tuning/README.md`: Shooter Data (spin-up settings required, latch cleared by RB, mismatch hold),
  Tune: V2 Turret paste-line note and guard step 12.5 (`SETTLED_DEADBAND_DEG`, optional, last).
- Root `README.md`: two-encoder safety bullet and a "Review Run 4" status bullet.
- No README needed in `pedro/`; no new class or OpMode, so no new folder-map entries.
- Results (docs only): compile `BUILD SUCCESSFUL`; **652 tests in 46 classes, 0 failures**.

---

## Run 4: final state

### Results (real numbers)
- Compile: `./gradlew :TeamCode:compileDebugJavaWithJavac` -> `BUILD SUCCESSFUL` (only the existing
  "source/target value 8 is obsolete" and deprecation notes).
- Tests: `./gradlew :TeamCode:testDebugUnitTest` -> `BUILD SUCCESSFUL`, **652 tests in 46 classes,
  0 failures, 0 errors, 0 skipped** (counted from the JUnit XML reports). Baseline 593 in 42:
  +59 tests (item 1: 17, item 2: 15, item 3: 9, item 4: 15, item 5: 3), +4 classes
  (`FlywheelSpinupTimeoutTest`, `FlywheelMismatchHoldTest`, `TurretSettleExemptionTest`,
  `BallCountInShootTest`).
- Every behavior change had a red run first: item 1 (12 of 610 failed), item 2 (8 of 625),
  item 3 (3 of 634), item 4 (8 of 649), item 5 (2 of 652).
- **Run on a robot: nothing.** Everything is compiled and unit-tested on a PC only.

### Item status
| Item | Status |
|---|---|
| 1 Flywheel spin-up timeout (`ENCODER_DEAD`, latched) | DONE |
| 2 Mismatch cut after `MISMATCH_HOLD_SEC`, not latched | DONE |
| 3 Turret stall settle exemption (`SETTLED_DEADBAND_DEG`) | DONE |
| 4 Ball count in SHOOT, keep / reset rules | DONE (keep / reset already held; tests added) |
| 5 Paste lines: no NaN gains | DONE |
| 6 Docs and checklist order | DONE |

### Existing tests changed
- **Assertions changed (2 tests, both named and explained in their items):**
  - `TurretTuningMiscTest.pasteLinesContent` (item 5, as the brief asked): the `KD = Double.NaN`
    line -> the "not tuned" comment, plus a check that no `KD = Double.NaN` line is printed.
  - `IntakeTransferControllerTest.manualIntakeInShootIsNotCounted` -> renamed
    `manualIntakeInShootIsCounted` (item 4): count `1` -> `4` (two assertions). It was written in
    Run 3 to document the exact behavior item 4 removes.
- **Fixture only, no assertion changed:** `FlywheelControllerTest.cfg()`, `FlywheelFallbackTest.cfg()`,
  `FlywheelTwoEncoderTest.cfg()`, `ShooterCycleTest` (2 configs): `minSpinupTps = 1`,
  `spinupTimeoutSec = 1000` (inert, item 1) and `mismatchHoldSec = 0` (= the old immediate cut,
  item 2). Needed because NaN now means "refuses to run". They passed in each red run (the stubs
  ignored the fields) and after.
- No test deleted, none weakened.

### Hard limits checked
- `git diff` is empty for `robot/Pinpoint.java`, `Vision/Limelight.java`, `robot/Drivetrain.java`,
  `robot/Intake.java`, `robot/Turret.java`, `Utils/ShooterTables.java`, `CLAUDE.md` and every Gradle
  file. Old DECODE repo: not opened.
- V2TeleOp diff: 3 config lines and the flywheel telemetry lines (mismatch text, spin-up unset,
  encoders dead), nothing else. V2ShooterDataCollection: the same 3 config lines and 2 telemetry
  changes.
- No commit, push, branch, reset or clean. No refactor, rename or move of code (one **test method**
  renamed, above). The existing `GuardConfig` 5-argument constructor and `off()` kept their meaning;
  `GuardConfig` got an added 6-argument constructor and `FlywheelController` a private `cut()`.
- New robot settings, all NaN / UNVERIFIED: `Flywheel.MIN_SPINUP_TPS`, `SPINUP_TIMEOUT_SEC`,
  `MISMATCH_HOLD_SEC`, `TurretServos.SETTLED_DEADBAND_DEG`. No value invented.
- Line endings: `git diff --stat` and `git diff --stat --ignore-cr-at-eol` agree (21 files, 593+, 73-
  before this final section).

### git status at the end (nothing committed)
```
 M BUILD_DAY_CHECKLIST.md
 M README.md
 M REVIEW_REPORT.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/IntakeLogic.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/ShooterLogic.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/TurretControl.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/TurretTuning.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/ShooterHardware.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/TurretHardware.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/V2TeleOp.java
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/README.md
 M TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/V2ShooterDataCollection.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/FlywheelControllerTest.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/FlywheelFallbackTest.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/FlywheelTwoEncoderTest.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/IntakeTransferControllerTest.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/ShooterCycleTest.java
 M TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/TurretTuningMiscTest.java
?? TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/BallCountInShootTest.java
?? TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/FlywheelMismatchHoldTest.java
?? TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/FlywheelSpinupTimeoutTest.java
?? TeamCode/src/test/java/org/firstinspires/ftc/teamcode/Utils/TurretSettleExemptionTest.java
```

### Decisions you need to make
1. **"Both settings NaN" (item 1):** I made **either** `MIN_SPINUP_TPS` or `SPINUP_TIMEOUT_SEC` NaN
   refuse to run (fail-closed). If you meant "only when both are NaN", say so; one NaN would then
   need its own meaning.
2. **Mismatch default (item 2):** with `MISMATCH_HOLD_SEC` NaN (today) a mismatch **never cuts
   power** any more; it only blocks READY. Before Run 4 it cut at once. That follows the brief, but
   it means the conservative "cut at once" behavior is now opt-in (`MISMATCH_HOLD_SEC = 0`). Keep
   NaN = never cut, or make NaN = cut at once?
3. **Settle exemption trade-off (item 3):** an encoder that freezes inside the deadband is not
   caught by the stall check, and the turret can keep turning slowly at `kP * error`. Acceptable
   with a small deadband, or do you want an extra limit (e.g. a maximum time inside the deadband with
   power applied)?
4. **Manual intake in SHOOT at 4 balls (item 4):** it is now counted but still not stopped. Stop it
   at `FULL` in SHOOT too (like INTAKE), or keep it a driver rule?
5. **Count in SHOOT only goes up** until `EMPTIED`, so after shooting some balls and taking more
   the count can read high (intake stops early in INTAKE). OK, or should shots count down (needs a
   sensor at the flywheel, or the top pair)?
6. **`ENCODER_DEAD` latch until SHOOT is left:** the driver clears it with Right bumper (to
   INTAKE) and back. Fine for a match, or should it latch until the OpMode restarts?
7. Still open from Run 3: decisions 1, 3, 6 and 8 there (R14 telemetry, run-on after reverse,
   `Pinpoint.java:77` comment, `chooseReachable` non-finite limits). Run 3 decisions 2, 4, 5 and 7
   are covered by this run's items 4, 1-2, 3 and 5.
