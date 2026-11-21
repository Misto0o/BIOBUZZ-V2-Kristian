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
