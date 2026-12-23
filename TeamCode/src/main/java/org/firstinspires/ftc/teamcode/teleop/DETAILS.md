> **OLD REFERENCE, written before the 12/2026 cleanup. Where it disagrees with [README.md](README.md) or the code, they win.**
> Moved: `IntakeLogic` -> `Utils/Automation`; `TransferMotor` -> `robot/Transfer`; `Gate` -> `robot/Gate`; `Wedge` -> `robot/FlowerWedge`;
> `BallSensors` -> `Utils/DistanceSensor` + `Utils/BrushlandColorSensor`; `TurretSystem` -> `robot/V2Turret` (`TurretTuning` -> `tuning/TurretTools`); `robot/Leds` -> `Utils/Leds`;
> `Interpolator` -> `Utils/ShooterTables`. Deleted: `MovingShot`, the drift filter, `ThresholdCapture`, Full Robot Test, Mechanism Test,
> Lower Mechanisms, Wedge tuning. Deleted code is in git history (commit 849095c).

# teleop/ — technical details

> **New here? Read [README.md](README.md) first.** It explains this folder in plain English.
> This file is the full engineering reference: every constant, status, rule and open assumption.

Driver-controlled OpModes.

| OpMode (Driver Station name) | Class | Status |
|---|---|---|
| **V2 TeleOp** (group `V2`) | `V2TeleOp` | Drive, odometry, V2 turret, intake / transfer / gate, shooter, flower wedge and optional status LEDs (Prism) wiring. Compiles; logic unit-tested; **not yet tested on the robot.** |
| **V2 Drive Only** (group `V2`) | `V2DriveOnly` | Drivetrain only, for the first drive test. Compiles; source-text test (`V2DriveOnlySourceTest`); **not run on the robot.** |

---

## V2DriveOnly

The first drive test on the V2 robot. It starts **only** `robot/Drivetrain`:
no Pinpoint, turret, intake, transfer, gate, shooter, wedge or sensors, so a
problem elsewhere can't get in the way.

**Uses:** `robot/Drivetrain` (`getInstance()`, `init(hardwareMap)`, `drive(y, x, rx)`).
**Hardware-map names used:** `fl`, `bl`, `fr`, `br` (inside `Drivetrain`).

| When | Control | Action |
|---|---|---|
| Running | Left stick | Drive forward/back and strafe |
| Running | Right stick X | Turn |

Same mapping as `V2TeleOp`: `drive(-left_stick_y, left_stick_x, right_stick_x)`,
but every input is multiplied by **`FIRST_TEST_SCALE`** first. **The code currently has `FIRST_TEST_SCALE = 1` (full speed, set in commit 271ebc2)**; this README used to say 0.3. Lower it before the first drive test.

> `FIRST_TEST_SCALE` is a **UI choice to keep the first tests slow, not a
> measured robot value**. Raise it (up to 1.0) once the B.1 checks in
> `BUILD_DAY_CHECKLIST.md` pass.

- **Init:** `Drivetrain.init()` only (gets the 4 motors, sets BRAKE and
  directions, **no power**, G403). Init loop shows telemetry only.
- **Init error:** if `Drivetrain.init()` throws (e.g. a motor name missing from
  the configuration), telemetry shows `DRIVETRAIN NOT CONFIGURED: <message>` and
  the OpMode idles: no `drive()` call is made at all.
- **Stop:** `drive(0, 0, 0)` (only if init succeeded).
- **Telemetry:** status, scale, and the three stick inputs (before scaling).
  Plain Driver Station telemetry; no FTC Dashboard.
- **Note:** `V2DriveOnly` has no Dashboard code, but `robot/Drivetrain.java`
  (protected) itself has `@Config` from `com.acmerobotics`, so the Dashboard
  library still loads with it, as it does for `V2TeleOp`.
- `V2DriveOnlySourceTest` checks the source text: no `com.acmerobotics`, no
  `Pinpoint`, `Turret` or `Intake` in the code.

---

## V2TeleOp

A robot-centric TeleOp for the V2 robot. It drives, tracks position with
Pinpoint, has an INTAKE/SHOOT mode switch, runs the V2 turret
(`TurretSystem.TurretHardware.TurretServos`), runs the intake, transfer and gate
(Stage E), and the shooter flywheel and hood (Stage F). **With today's
placeholders the turret, transfer, gate, flywheel and hood cannot move; the
intake runs only while a trigger is held.** Telemetry shows the
reasons as statuses (see "Turret" and "Intake, transfer and gate" below).

> **First tests on blocks: two things move without a button (review R6, R8).**
> - **The intake will run by itself once the ball sensors are tuned.** As soon
>   as `entryBeam` is configured and `BallSensors.ENTRY_DEBOUNCE_SEC` and
>   `ENTRY_MIN_CLEAR_SEC` are set, INTAKE mode means
>   intake = 1 (`Intake` `POWER_ON` = 1.0, full power) and transfer = +1 **with
>   no button held, from the first loop after Start**, until 4 balls are counted.
>   That is the design (`INTAKING`), but it surprises people. Do the first run
>   after setting them **on blocks, hand on STOP**, with nothing near the intake.
> - **The 3 turret CRServos get power 0 on every loop from the first loop after
>   Start**, homed or not (`TurretServos.periodic()` → `TurretLoop`). A CRServo
>   whose neutral (center) point is off **creeps at power 0**, so the turret can
>   move although nothing commanded it. Watch the turret at the first Start; if it
>   creeps, trim the servo neutral (`tuning/DETAILS.md`, Tune: V2 Turret safety
>   rule 10) before anything else. The turret guard does **not** catch creep: it
>   only checks while homed, its runaway checks need a nonzero power sent, and its
>   stall check needs at least `STALL_MIN_POWER`.

**Uses:** `robot/Drivetrain`, `robot/Pinpoint`, `TurretSystem.TurretHardware.TurretServos`,
`Utils/Aliance`, `Utils/RobotLogic.RobotMode`, `TurretSystem.TurretLogic.TurretAiming.HiveTargets`,
`TurretSystem.TurretLogic.TurretAiming.TurretTargetSelector`, `TurretSystem.TurretLogic.TurretControl.TurretEncoderTracker` (for `HOME_ANGLE_DEG`),
`robot/Intake`, `Intake.IntakeHardware.TransferMotor`, `Intake.IntakeHardware.Gate`, `Intake.IntakeHardware.BallSensors`,
`Intake.IntakeLogic.IntakeTransferController`, `Intake.IntakeLogic.BallCounter`,
`Shooter.ShooterHardware.Flywheel` / `Hood`, `Shooter.ShooterLogicV2` (`DistanceTable`,
`ShotTables`, `FlywheelController`, `HoodSelector`), `TurretSystem.TurretLogic.TurretAiming.TurretAim` (distance),
`Intake.Wedge`, `Intake.IntakeLogic.WedgeLogic` (flower wedge, Stage H).
It does **not** start the old `robot/Turret` or `Vision/Limelight`, because
their code is from the old robot and doesn't match V2 hardware.

**Hardware-map names used:** `fl`, `bl`, `fr`, `br` (drive motors), `pinpoint`,
and the turret's **UNVERIFIED placeholders** `turretServoA`, `turretServoB`
(2 Axon servos in CR mode; `turretServoC` removed 12/2026), `turretAbsEncoder`, and the intake path's **UNVERIFIED
placeholders** `intake`, `transfer`, `gate`, `entryBeam`, `exitSensor1` …
`exitSensor4` (digital; fit 1 to 4), and the shooter's
**UNVERIFIED placeholders** `shoot1`, `shoot2`, `hood`, and the wedge's `wedgeLeft`, `wedgeRight` (see `robot/DETAILS.md`). If any of these are missing
from the configuration, that part shows "not configured" and the OpMode still
runs and drives.

### Controls (gamepad 1)

| When | Control | Action |
|---|---|---|
| Init (before Start) | Dpad up | Alliance = BLUE (also the default) |
| Init (before Start) | Dpad down | Alliance = RED |
| Init (before Start) | **Hold Cross** (A on Xbox/Logitech) | Home the turret: tells the code the turret is at `HOME_ANGLE_DEG` (270° = facing forward, toward the intake, UNVERIFIED) **right now**. Reads the encoder only; **moves nothing**. Re-homes every loop while held; the last one counts. |
| Running | Left stick | Drive forward/back and strafe |
| Running | Right stick X | Turn |
| Running | Right bumper | Toggle mode INTAKE ↔ SHOOT (once per press). SHOOT also spins the flywheel; one rumble when it is READY. |
| Running | Left bumper | Toggle which HIVE CELL is up for **our** alliance (once per press) |
| Running | Dpad up | Reset pose to the alliance corner (once per press, see below) |
| Running | **Right trigger** (hold) | Manual intake. In SHOOT it runs the intake, and (review Run 4) balls passing the entry sensor **are counted** there too (same debounces); it is **not** stopped at 4 in SHOOT. In INTAKE it only matters while the count is unavailable (entry beam missing or its times unset) (then the intake runs only while held). |
| Running | **Left trigger** (hold) | Intake reverse, only while held. **Does not reset the count** (review Run 3, R5): each ball pushed back out past the entry sensor counts down by 1 (floor 0). |
| Running | **Circle** (hold) | Transfer reverse, only while held. **Never changes the count** (review Run 3, R5). |
| Running | **Square** (hold) | **Fire** (manual path: no exit sensor found or `EMPTY_DEBOUNCE_SEC` unset, which is today): with the flywheel READY (when required) and the gate delay passed, the gate opens **and** the transfer goes FULL in the same loop, intake full. Release: gate closes, transfer back to LOW, same loop. |
| Running | **Triangle** | Reset the ball count to 0 (once per press). Telemetry then shows `count reset: balls may still be held, G407` until the magazine is next confirmed empty (`EMPTIED`). |
| Running | **Dpad right** | Toggle the flower wedge (once per press, INTAKE and SHOOT). The first press goes to `Wedge.FIRST_PRESS_STATE` (DOWN = deployed). The drivers chose this button: to change it, edit `WEDGE_BUTTON_LABEL` and `wedgeButton()`. |
| Running | **Cross** (hold) | **Fire override** (Stage F5), SHOOT only: gate opens and transfer goes FULL (intake full) regardless of flywheel READY, the exit sensors and the delays, still through the gate interlock (no `OPEN_POS` = gate stays closed, transfer LOW only). Release = gate closes and transfer back to LOW in the same loop (it no longer stays latched open, 12/2026). Telemetry shows `OVERRIDE`. Ignored in INTAKE. |

### Corner reset (Dpad up)
Use this to fix drifted odometry during a match or practice:
1. Back the robot's **intake** into your **alliance corner**, facing **0° (Blue)**
   or **180° (Red)**.
2. Press **Dpad up**. Pinpoint is set to:
   - Blue: X 135.5 in, Y 9 in, heading 0°
   - Red: X 8.5 in, Y 9 in, heading 180°

These values are the constants `BLUE_CORNER` / `RED_CORNER` at the top of
`V2TeleOp`. They were **proven on the RI5W/DECODE robot**. On the **BIOBUZZ
field they still need one confirmation**: check that the corner is clear of the
GARDEN/POLLEN, and that the pose reads correctly on telemetry after the press.

- It uses the alliance chosen during init.
- If Dpad up is still held from selecting Blue in init, pressing Start won't
  trigger a reset. Release it and press again.
- After a Red reset, heading may show **-180** instead of 180. Both are the
  same direction (Pinpoint reports -180° to 180°).

### Turret
**Status: compiles; selection logic unit-tested (`TurretTargetSelectorTest`);
NOT verified on the robot.**

To home: before pressing Init, turn the turret by hand to face forward, toward
the intake (`HOME_ANGLE_DEG = 270`, UNVERIFIED). After Init, **hold Cross**. This
is the only way to home; nothing homes automatically. Until it succeeds the screen
shows `TURRET NOT HOMED — HOLD CROSS`. Every Init starts unhomed.

The encoder repeats every 57.6° of turret, so a wrong hand position at homing
**cannot be detected** and shifts both limits.

Each running loop, `TurretTargetSelector` picks the target from the pose, the
alliance, the up CELL and the placeholders below, then `TurretServos.periodic()`
runs. It **tracks in intake and shoot mode alike**, with the flywheels on or off,
starting at Start. Circle (kill) removes the target until the next mode button.
If the turret step throws, the servos are sent 0.

Telemetry `Turret status` (checked in this order, first match wins):

| Status | Meaning | Target |
|---|---|---|
| `NOT_HOMED` | You didn't hold Cross during init. | none (NaN) |
| `LIMITS_UNSET` | `TurretServos.MIN_DEG` / `MAX_DEG` are NaN (today). | none |
| `PIVOT_UNSET` | `PIVOT_FORWARD_IN` / `PIVOT_LEFT_IN` are NaN (today). | none |
| `NO_TARGET` | The up CELL's point isn't set in `HiveTargets` (today), or the pose is bad. | none |
| `UNREACHABLE` | The aim angle is outside the limits. The turret waits at the nearest limit. | nearest limit |
| `OK` | Aiming at the up CELL. | aim angle |

"none" means the turret gets **0 power**. The turret also gets 0 power when not
homed, when the limits are NaN, or while the gains are 0 (all true today), so
it doesn't move yet. CRServos at 0 power don't hold position.

**Runaway / stale guard (review Fix 3).** Inside `TurretServos`' loop: while
homed, power goes to **0 and latches** if the angle moves against the power
(`RUNAWAY_OPPOSITE_MOTION`), the error grows toward a fixed target
(`RUNAWAY_ERROR_GROWING`), the turret is pushed without moving
(`STALE_NO_MOTION`, e.g. an unplugged analog encoder reading a constant voltage)
or the encoder reading is invalid (`STALE_ENCODER_INVALID`). Telemetry shows
`TURRET <status>: power 0 until re-homed ...`. Homing only happens in init, so
**a trip lasts until the OpMode is restarted and the turret re-homed** (hold
Cross in init). While any of `TurretServos.RUNAWAY_*` / `STALL_*` is NaN (today)
the turret never moves and telemetry shows `TURRET GUARD UNSET (...): power 0`;
otherwise `Turret guard OK`. Thresholds: `robot/DETAILS.md`, how to find them:
`tuning/DETAILS.md`.

**Placeholders, all UNVERIFIED** (top of `V2TeleOp` unless noted):

| Placeholder | Value | Meaning |
|---|---|---|
| `TurretServos.PIVOT_FORWARD_IN`, `PIVOT_LEFT_IN` | NaN | Turret pivot offset from the Pinpoint point, inches. In `TurretServos` since Stage F5 (shared with the tuning OpMode). |
| `TurretServos.MIN_DEG` / `MAX_DEG` | NaN | Turret limits. Kept in `TurretServos` only (one source). |
| `HiveTargets.V2_INITIAL_UP_CELL_BLUE` / `_RED` | 0, 0 | Which CELL is up at the start. |
| HIVE CELL coordinates (4) | unset | No `setTarget` calls; they go in `HiveTargets.createV2()` (`TurretSystem.TurretLogic.TurretAiming`), shared with the tuning OpMode (Stage F5). |

**Turret not configured:** if `TurretServos.init()` throws (e.g. a name is
missing from the configuration), telemetry shows `TURRET: not configured (...)`
with the error, every turret call is skipped, and driving still works.

### Intake, transfer and gate
**Status: compiles; logic unit-tested (`Intake.IntakeLogic.IntakeTransferController` and
friends); NOT verified on the robot.** The rules, every status and the hardware are in
[`robot/DETAILS.md`](../robot/DETAILS.md) ("Intake logic" and "V2 intake, transfer, sensors and gate").

In short (12/2026 sequence; the gate can't hold 4 balls against two motors, so
the transfer is limited until the shot): in **INTAKE** the intake runs full and the
transfer runs at the LOW power `TransferMotor.INTAKE_TRANSFER_POWER` (NaN = stopped)
until the entry beam has counted 4 balls (`FULL`, rule G407), and the gate is
closed. Press Right bumper for **SHOOT**: before the fire condition the gate stays
closed, the transfer is stopped (as before) and the intake runs only on Right
trigger. **When the fire condition is true** (Square + flywheel READY + gate delay,
or Cross override; on the automatic path READY + delay alone) the gate opens
**and** the transfer goes FULL (`TransferMotor.POWER`) **in the same loop**, with the
intake full. When it ends the gate closes and the transfer drops to LOW in the
same loop. The transfer is never above LOW unless the gate is commanded open in
that loop (one interlock, in `IntakeTransferController`; see `robot/DETAILS.md`).
**While `Gate.OPEN_POS` is NaN the gate never opens: firing is blocked until the
open position is set.** On the automatic path the transfer runs until the exit
sensors read empty for its debounce time (`EMPTIED`), then the mode switches back to INTAKE by itself
and the count resets. A manual switch back to INTAKE keeps the count. Since
review Run 4 the entry sensor also **counts in SHOOT** (not while a reverse is
held); the count is reset only by `EMPTIED` and Triangle.
**The empty check only starts once an exit sensor has seen a ball in this SHOOT
session** (review Run 3, R14), so balls still on their way up aren't cut off.
Enter SHOOT with no balls (or with the exit sensors misaimed) and it stays in
SHOOT until you press Right bumper.

**Ball sensors (ball-count rework):** the four REV Color Sensor V3 are removed.
Counting is `Intake.IntakeLogic.BallCounter`, fed every loop from
`BallSensors.fill()` (digital reads only, no I2C; guarded with try/catch):
- **Entry beam** `entryBeam` (Pololu 5 cm, **pin low = detected**): +1 per ball;
  while the intake reverses (Left trigger), a ball out through the beam is −1.
- **Exit sensors** `exitSensor1..4` (Brushland, Pin 0): −1 per ball that leaves,
  **only in SHOOT while the gate is commanded open** (12/2026: no longer when the
  gate is unconfigured or under the override with the gate closed), so a ball leaving
  backwards through the intake is not a shot; two sensors seeing one ball = one.
- Clamped 0..4 (G407). Drift fix: count 0 while an exit sensor holds a ball → 1.
- Entry beam missing or its times NaN: the count is **UNAVAILABLE** (not zero):
  `SENSOR_UNCONFIGURED`, manual intake only. Entry beam blocked longer than
  `ENTRY_STUCK_SEC`: `ENTRY BEAM STUCK BLOCKED` line, entry counting stops, and
  the LEDs show **FAULT**.
- "Transfer stops in INTAKE when full" (after `RUN_ON_SEC` at LOW) is unchanged. The LEDs
  keep using the count (0 while unavailable; a missing ball sensor shows as
  NOT_CONFIGURED).

Telemetry: `Loop (ms)`, `Intake status`, `Balls n / 4` (or `UNAVAILABLE ...`),
the line `count reset: balls may still be held, G407` after a Triangle reset
(review Run 3, R5), `Fire condition / gate / transfer` (level and power after
the interlock), intake power, `Transfer power sent` (with `POWER unset` /
`INTAKE_TRANSFER_POWER unset` notes), gate (`closed only: OPEN_POS unset, firing
blocked` while it is NaN), `Entry beam` (BLOCKED /
clear / missing) and `Exit sensors` (`1:BALL 2:no 3:- 4:-`, `-` = not fitted).
A missing part shows `INTAKE / TRANSFER / GATE / BALL SENSORS: not configured (...)`.

**Placeholders, all UNVERIFIED** (top of `V2TeleOp` unless noted):

| Placeholder | Value | Meaning |
|---|---|---|
| `BallSensors.ENTRY_DEBOUNCE_SEC`, `ENTRY_MIN_CLEAR_SEC`, `ENTRY_STUCK_SEC`, `EXIT_DEBOUNCE_SEC`, `EXIT_MERGE_WINDOW_SEC`, `DRIFT_FIX_SEC` | NaN | Ball-count times (in `Intake.IntakeHardware.BallSensors`). Pick with **Tune: V2 Ball Sensors** |
| `EMPTY_DEBOUNCE_SEC` | NaN | The exit sensors must read empty this long. **Must cover the last ball's travel from the exit sensors through the gate into the flywheel** (see the note below) |
| `RUN_ON_SEC` | 0.0 | Transfer run-on after the intake auto-stops |
| `GATE_OPEN_DELAY_SEC` | 0.0 | Gate delay after entering SHOOT |
| `TRANSFER_START_DELAY_SEC` | 0.0 | Delay from the gate opening to the transfer going FULL. **Keep 0** for the 12/2026 same-loop sequence (the transfer waits at its idle level meanwhile). |
| `REQUIRE_SHOOTER_READY` | **true** | Gate and transfer wait for flywheel READY. See "Shooter" below. |
| `FEED_WITHOUT_SHOOTER` | **true** | Stage F5. Shooter motors missing from the config: true = SHOOT feeds without waiting (no-shooter behavior); **false = fail-closed** (never feeds; the fire override still works). Flip to false once the robot is wired. |
| `TRANSFER_WAITS_FOR_GATE` | true | Only switches the start delay on/off; the interlock never lets the transfer go FULL with the gate closed either way. |
| `BallSensors.EXIT_ACTIVE_LOW`, `EXIT_PIN0_CHANNEL` | false, UNVERIFIED | Brushland Pin 0 polarity and channel. Check with **Tune: V2 Ball Sensors** |
| Exit sensor Pin 0 distance (mm) | written to each sensor | Set once with **Tune: V2 Exit Sensor Setup** (not a code constant) |
| `TransferMotor.POWER` | NaN | FULL transfer power (firing, reverse). 0 until set |
| `TransferMotor.INTAKE_TRANSFER_POWER` | NaN | LOW transfer power with the gate closed (INTAKE, SHOOT after a shot). NaN = stopped (old behavior). Tune **after** `OPEN_POS` |
| `Gate.CLOSED_POS` | **0.0** | Team value (servos zeroed 12/16): the gate is **sent closed on the first loop after Start** |
| `Gate.OPEN_POS` | NaN | Gate never opens: **firing blocked** until set |

**With today's placeholders:** the status is `SENSOR_UNCONFIGURED` in both
modes. **The intake motor really runs (+/-1.0) while Right / Left trigger is
held**, which makes it the first V2 mechanism that can move. The transfer gets 0,
and the gate (if present) is **sent to CLOSED (0.0) on the first loop after
Start** (new: `CLOSED_POS` is set) and never opens.

### Shooter: flywheel and hood (Stage F Part 4)
**Status: compiles; logic unit-tested (`Shooter.ShooterLogicV2`, `Shooter.ShooterHardware`
helpers); NOT verified on the robot.** Rules and statuses are in
[`robot/DETAILS.md`](../robot/DETAILS.md) ("Shooter logic"); the hardware there too.

- **The flywheel runs only in SHOOT.** It spins up as soon as SHOOT is entered
  (Right bumper) and gets power 0 in INTAKE, including on the same loop the
  intake controller switches back to INTAKE (`EMPTIED`). No new button.
- **Distance:** turret pivot → our up CELL (`TurretAim.distanceToTargetIn` with
  the Pinpoint pose, `TurretServos.PIVOT_FORWARD_IN` / `PIVOT_LEFT_IN` and
  `HiveTargets.createV2()`, through `TurretAim.distanceToUpCellIn`, the same
  helper the shooter tuning OpMode uses).
  NaN while the CELL point or the pivot offset is unset; then the flywheel uses
  `FLYWHEEL_FALLBACK_TPS` (NaN = off, `NO_TARGET_DISTANCE`).
- **Speed and hood** come from `ShotTables` (empty until collected with
  **Tune: V2 Shooter Data**). The hood is sent only in `loop()` (first command
  after Start), only in SHOOT with a known distance, a non-empty table and
  `Hood.MIN_POS` / `MAX_POS` set; otherwise nothing is sent and it holds.
- **READY feedback:** one rumble blip when the flywheel becomes READY (as on the
  old robot).

> **SHOOT now waits for READY.** With `REQUIRE_SHOOTER_READY = true`, the gate
> opens and the transfer runs **only once the flywheel is READY** (the transfer
> also pauses whenever READY drops). Without the flywheel motors in the config,
> `FEED_WITHOUT_SHOOTER` decides: true (today) = the gate doesn't wait, false =
> fail-closed, never feeds (the rule is `Shooter.ShooterLogicV2.requireShooterReady`,
> unit-tested since review Run 3). Telemetry shows `SHOOTER NOT CONFIGURED` with which
> one applies. **Cross (hold) = fire override** fires anyway (SHOOT only). **With today's empty tables and NaN settings the flywheel never
> becomes READY, so in SHOOT the gate never opens and nothing is fed.** That is
> intended: no feeding into a flywheel that isn't at speed. (And with `OPEN_POS`
> NaN even the override can't open the gate.) READY dropping mid-shot ends the
> fire condition: the gate **closes** and the transfer drops to LOW (12/2026; the
> gate used to stay latched open).

Telemetry: `Flywheel status` (with `(fallback)` when the fallback speed is
used), target / faster reading (review Fix 2) in ticks/s, motor 1 / motor 2,
`FLYWHEEL ENCODER MISMATCH` warning (review Run 4: `never READY (MISMATCH_HOLD_SEC unset: no power cut)`
or `power 0 if it lasts MISMATCH_HOLD_SEC`), `FLYWHEEL_MAX_TPS UNSET: flywheel off`,
`MISMATCH_TPS UNSET: never READY` and `SPIN-UP CHECK UNSET (MIN_SPINUP_TPS / SPINUP_TIMEOUT_SEC): flywheel off`
while those are NaN, `FLYWHEEL ENCODERS DEAD: power 0 until you leave SHOOT` on `ENCODER_DEAD`
(spin-up timeout, latched until Right bumper switches to INTAKE), RPM (NaN while `TICKS_PER_REV` is unset),
power, `Shooter ready (to gate)`, shot distance (or `NaN (no target / pivot
unset)`), and the hood status and sent position (or `limits unset: nothing
sent`). A missing motor or servo shows `FLYWHEEL / HOOD: not configured (...)`;
any other shooter setup error shows `SHOOTER: error (...)`. Driving and the
other parts keep working either way. Stage F5 adds `*** OVERRIDE: firing ... ***`
while the fire override is active and `SHOOTER NOT CONFIGURED: feeding without
shooter` / `feed blocked`.

**One shared step:** the loop calls `Shooter.ShooterLogicV2.cycleStep` (flywheel →
intake / transfer / gate → flywheel power → hood), the same method the cycle test
(`ShooterCycleTest`) drives, so the tested order is the real order.

> **Empty hold time:** on the `EMPTIED` loop the gate closes and the flywheel gets
> power 0 on the same loop as the switch to INTAKE. So `EMPTY_DEBOUNCE_SEC` must
> cover the last ball's travel from the exit sensors through the gate into the flywheel,
> or the last ball meets a closing gate / stopping flywheel.

**Shooter placeholders, all UNVERIFIED** (top of `V2TeleOp` unless noted):

| Placeholder | Value | Meaning |
|---|---|---|
| `FLYWHEEL_BANG_BAND_TPS` | NaN | Bang-bang half band. NaN = flywheel off (`CONFIG_UNSET`) |
| `FLYWHEEL_READY_TOL_TPS`, `FLYWHEEL_DROP_TOL_TPS`, `FLYWHEEL_READY_HOLD_SEC` | NaN | Ready detector. NaN = never READY |
| `FLYWHEEL_FALLBACK_TPS` | NaN | Speed for an unknown distance. NaN = off |
| `FLYWHEEL_MAX_TPS` | NaN | Hard overspeed cutoff on **either** encoder (review Fix 2): power 0 above it (`OVERSPEED`); a target above it = `TARGET_ABOVE_MAX`. **NaN = the flywheel refuses to run** (`CONFIG_UNSET`). Must be above every table / fallback speed |
| `ShotTables.loadSpeed` / `loadHood` | empty | `TABLE_EMPTY`: flywheel off, hood gets nothing |
| `Flywheel` names, directions, `TICKS_PER_REV`, `MISMATCH_TPS` | see `robot/DETAILS.md` | `MISMATCH_TPS` NaN = runs, **never READY** (review Fix 2) |
| `Flywheel.MIN_SPINUP_TPS`, `SPINUP_TIMEOUT_SEC` | NaN | Review Run 4 spin-up check (both encoders dead → `ENCODER_DEAD`, latched until you leave SHOOT). **NaN = the flywheel refuses to run** (`CONFIG_UNSET`) |
| `Flywheel.MISMATCH_HOLD_SEC` | NaN | Review Run 4: a mismatch must last this long before power is cut. **NaN = never cut** (only `ENCODER_MISMATCH`, never READY) |
| `Hood.MIN_POS`, `MAX_POS` | NaN | Hood sends nothing until set (inside the gear-contact range) |

### What happens when
- **Init:** gets the drive motors (BRAKE and directions only, no power), resets
  Pinpoint to 0, 0, 0, gets the turret servos and encoder (directions only,
  no power), gets the intake and transfer motors (**power 0** only), the gate
  servo (**no position command**), the digital ball sensors (INPUT mode, reads only), the flywheel motors
  (FLOAT, **power 0** only) and the hood servo (**no position command**), and
  loads the shot tables. **Keep the robot
  still while pressing Init.** Nothing moves during init (match rule G403).
- **Init loop:** reads dpad for the alliance, then for the turret: first
  `observe()` (reads the encoder and keeps turn counting, **no power**), then
  homes while Cross is held. Shows alliance, pose and turret on telemetry. The
  turret control loop (`periodic()`, which sends power) does **not** run during
  init. Because tracking runs every init loop, moving the turret by hand after
  homing is still counted, as long as it moves less than about 28.8° of turret
  (180 encoder degrees) between two loops. It also reads the ball sensors
  (digital reads only) and the flywheel speeds (reads only), and shows them.
  No intake, transfer, gate, flywheel or hood commands are sent during init.
- **Running:** updates Pinpoint, drives, handles the mode, CELL and count-reset
  buttons, computes the shot distance and the flywheel decision (READY),
  runs the intake / transfer / gate controller with that READY (it may switch
  SHOOT back to INTAKE), sends the first gate command on the first loop after
  Start, sends flywheel power (0 unless still SHOOT) and the hood command,
  then runs the turret with the updated mode. Shows alliance, mode, X/Y
  (inches), heading (degrees), turret, shooter and intake telemetry.
- **Stop:** sets drive, turret, intake, transfer and flywheel power to 0. The
  gate and hood get no command.

### Flower wedge (Stage H)

Dpad right toggles the wedge in **both** modes. It doesn't interact with the
intake, shooter or turret. It is `UNKNOWN` at Start, and **nothing is sent until
the first press**, which goes to `Wedge.FIRST_PRESS_STATE` (DOWN = deployed;
UNVERIFIED, assumes it starts raised for R102). After that, each press flips
UP ↔ DOWN. Nothing is sent in init (G403) or on stop. With today's placeholders
the positions are NaN, so telemetry shows **`WEDGE POSITIONS UNSET`** and nothing
moves. A missing servo shows `WEDGE: not configured (...)`, and driving still works.

**Telemetry:** the state (`UNKNOWN`, or the assumed UP / DOWN with its status),
and the positions sent to the left / right servos (NaN until sent).

**No feedback:** servos report no position, so the wedge state is **assumed
from the last command**. TeleOp starts `UNKNOWN` and sends nothing until the
first press. An **Autonomous that deploys the wedge** must hand its state to
TeleOp later (Autonomous stage); until then TeleOp still starts `UNKNOWN`.

### Status LEDs (Prism, optional)

`Leds.PrismLeds` + `Leds.LedStatus`. In init, `leds.init(hardwareMap)` in a
try/catch (it never throws anyway). In **init_loop and loop**, `updateLeds()`
builds `LedStatus.Inputs` from values **already in the loop** (mode, ball count,
`flyOut.ready`, `FIRE_OVERRIDE` status, turret guard and flywheel status,
alliance, the `...Ok` flags and `Flywheel.isConfigured()`): **no new sensor or I2C
reads**. The Prism gets an I2C write only when the shown state changes. In stop, `off()`
(black). LEDs may update during init: they are not an actuator.

**Prism missing:** `updateLeds()` only adds the telemetry line and returns, so the
robot behaves exactly as before. Any LED exception is caught and never stops the loop.

**Telemetry:** `LEDs: <status>`, e.g. `not configured (prism)` or
`READY, INTAKE 2/4 (INTAKE, 50%, STEADY), device LEDs 24`.

What each colour means: see `robot/DETAILS.md` (LedStatus and PrismLeds).

### Gotchas / TODO
- **Start pose is 0, 0, 0.** TODO: set the real V2 start pose.
- **The turret can't move** until the limits, pivot offset, CELL coordinates
  and gains are measured/tuned. Nothing about it has run on the robot.
- Before trusting the turret, check the servo directions (+ power must increase
  the angle) with low gains and a hand on the stop button. See `robot/DETAILS.md`.
- If Left bumper, Triangle or Dpad right is held through Start, it won't act. Release and press again.
- **Mode affects the turret, intake, transfer, gate, flywheel and hood.**
- **SHOOT can't feed until the flywheel is READY** (when the flywheel is
  configured). With today's placeholders it never is: collect the tables and
  set the flywheel constants first.
- The gate does **not** wait for the turret to be on target yet (possible later step).
- The intake path's hardware names, directions and all values are unverified.
  Test the intake with the robot on blocks first.
- Drive motor directions and Pinpoint offsets come from the old robot and are
  unverified on V2. Check them first if driving or pose looks wrong.
- Heading is shown as **-180° to 180°**.
- Telemetry is the plain Driver Station kind. This OpMode doesn't use FTC Dashboard.
- **Shoot on the move is NOT wired in.** The logic exists (`Utils/DriveLogic.MovingShot`,
  default off, all settings NaN). Where it would be called is described in
  `Utils/DETAILS.md` ("V2 shoot on the move"); wiring it needs its own stage.
