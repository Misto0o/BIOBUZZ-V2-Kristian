> **OLD REFERENCE, written before the 12/2026 cleanup. Where it disagrees with [README.md](README.md) or the code, they win.**
> Moved: `IntakeLogic` -> `Utils/Automation`; `TransferMotor` -> `robot/Transfer`; `Gate` -> `robot/Gate`; `Wedge` -> `robot/FlowerWedge`;
> `BallSensors` -> `Utils/DistanceSensor` + `Utils/BrushlandColorSensor`; `TurretSystem` -> `robot/V2Turret` (`TurretTuning` -> `tuning/TurretTools`); `robot/Leds` -> `Utils/Leds`;
> `Interpolator` -> `Utils/ShooterTables`. Deleted: `MovingShot`, the drift filter, `ThresholdCapture`, Full Robot Test, Mechanism Test,
> Lower Mechanisms, Wedge tuning. Deleted code is in git history (commit 849095c).

# Utils/ — technical details

> **New here? Read [README.md](README.md) first.** It explains this folder in plain English.
> This file is the full engineering reference: every constant, status, rule and open assumption.

Pure-logic helpers that belong to no single mechanism (no `com.qualcomm` or `android` code;
`MatchRuleSourceTest.utilsHasNoHardwareOrAndroidCode` checks this folder).

## File layout (Run 2: one file per mechanism)

The mechanism logic that used to live here moved, **unchanged and with the same class names**, into
one file per mechanism (Run 2 consolidation, 12/2026). In each mechanism file it sits in the
`SECTION: PURE LOGIC, NO HARDWARE` part, which `MatchRuleSourceTest.pureLogicSectionsHaveNoHardwareTypes`
checks for SDK hardware types (so it stays unit-testable on a PC).

| Was | Now | Documented in |
|---|---|---|
| `Utils/IntakeLogic.java` | `robot/Intake.java`, nested `Intake.IntakeLogic` | `robot/DETAILS.md` |
| `Utils/TurretLogic.java` | `robot/TurretSystem.java`, nested `TurretSystem.TurretLogic` | `robot/DETAILS.md` |
| `Utils/ShooterLogic.java` (the V2 classes) | `robot/Shooter.java`, nested `Shooter.ShooterLogicV2` (**renamed**, see `ShooterLogic.java` below) | `robot/DETAILS.md` |
| `Utils/RobotLogic.java` (`LedStatus` only) | `robot/Leds.java`, nested `Leds.LedStatus` | `robot/DETAILS.md` |
| `Utils/FloorVision.java` | `Vision/Vision.java`, nested `Vision.FloorVision` | `Vision/DETAILS.md` |

What stays in Utils/ (5 files):

| File | Nested classes |
|---|---|
| `DriveLogic.java` | `DriftFilter`, `MovingShot`, `FieldCentricMath`. |
| `RobotLogic.java` | `RobotMode`, `BringUpLogic`. (`LedStatus` moved to `robot/Leds.java`.) |
| `ShooterLogic.java` | Legacy DECODE `Interpolator` only. It must keep this name and folder: the legacy `robot/Turret.java` (not edited, because `Vision/Limelight.java` imports it) imports `Utils.ShooterLogic.Interpolator`. That is why the V2 shooter logic is now called `ShooterLogicV2`. |
| `ShooterTables.java` | Legacy DECODE `ShooterTables` (empty tables that fill the `Interpolator`). Used only by the legacy `robot/Turret.java`. Own file because V2 distance/speed points will be added to it. |
| `Aliance.java` | Unchanged. Own file because `Vision/Limelight.java` and `robot/Turret.java` import `Utils.Aliance`. |

Code imports the nested class and then uses the short name, e.g.
`import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;` then
`BringUpLogic.flipDirection(...)`. `DriveLogic` imports from the mechanism files
(`TurretSystem.TurretLogic.TurretAiming`, `Shooter.ShooterLogicV2.DistanceTable`); those are pure-logic classes.

| Class | What it is | Status |
|---|---|---|

| `Aliance` | Which alliance we're on: `BLUE` or `RED`. | Ready to use. |
| `ShooterLogic.Interpolator` | A lookup table that estimates a value at any (x, y) field position. | Ready to use. |
| `ShooterTables` | Fills Turret's lookup tables (own file `ShooterTables.java`). | **Empty old-robot scaffolding.** |
| `RobotLogic.RobotMode` | `INTAKE` or `SHOOT`. Shared by `teleop/V2TeleOp` and `TurretTargetSelector`. | Ready to use. |
| `RobotLogic.BringUpLogic` | Bring-up tool logic (Stage J): `ProtectedNames`, `DriveCheck`, `PushTest`, `encoderPair`, `speedAllowed`, `CoastTimer`, `Tally`, helpers. | Logic only, unit-tested. **NOT verified on the robot.** Used by the 4 bring-up OpModes in `tuning/`. |
| `DriveLogic.MovingShot` | V2 shoot-on-the-move aiming (review run, Stream 1): `compute` (virtual aim point, effective distance, status), `Config` / `V2Config` (all NaN / off), `VelocityEstimator`, turret-rate feasibility. | Logic only, unit-tested. **NOT verified on the robot. Not wired into any OpMode.** |
| `DriveLogic.DriftFilter` | Pinpoint drift filter (review run, Stream 2): `AxisFilter`, `PoseFilter`, `Config` / `V2Config` (all NaN), and the drift-logger statistics (`WindowAverager`, `randomWalkSigma` (corrected for window averaging, Fix 1), `randomWalkSigmaRaw`, `lagSigma`, `lagSigmaCorrected`, `windowAverageBias`, `RunningStats`). | Logic only, unit-tested. **NOT verified on the robot. Not wired into anything.** Statistics used by `tuning/V2DriftLogger`. |
| `DriveLogic.FieldCentricMath` | Field-centric stick math for the **tuning** test only: `rotate` (by −heading, gm0 formula), `fieldCentricCommand` / `robotCentricCommand` (scaled `{y, x, rx}` for `Drivetrain.drive`), `zeroedHeadingRad` (offset zero, wrapped), `wrapRad`, `validScale`. NaN heading / stick / invalid scale = zero motion. | Logic only, unit-tested (`FieldCentricMathTest`: 0, 90, 180, −90 degrees, NaN). **NOT verified on the robot.** Used only by `tuning/V2FieldCentricTest`; the match drivetrain stays robot-centric. |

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
   (it feeds `ShooterLogicV2.cycleStep`, so the flywheel and hood follow).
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
