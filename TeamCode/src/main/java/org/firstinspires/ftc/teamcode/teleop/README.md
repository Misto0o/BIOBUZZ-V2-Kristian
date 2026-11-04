# teleop/

Driver-controlled OpModes.

| OpMode (Driver Station name) | Class | Status |
|---|---|---|
| **V2 TeleOp** (group `V2`) | `V2TeleOp` | Drive, odometry, V2 turret, and intake / transfer / gate wiring. Compiles; logic unit-tested; **not yet tested on the robot.** |

---

## V2TeleOp

A robot-centric TeleOp for the V2 robot. It drives, tracks position with
Pinpoint, has an INTAKE/SHOOT mode switch, runs the V2 turret
(`robot/TurretHardware.TurretServos`), and runs the intake, transfer and gate
(Stage E). **With today's placeholders the turret, transfer and gate cannot
move; the intake runs only while a trigger is held.** Telemetry shows the
reasons as statuses (see "Turret" and "Intake, transfer and gate" below).

**Uses:** `robot/Drivetrain`, `robot/Pinpoint`, `robot/TurretHardware.TurretServos`,
`Utils/Aliance`, `Utils/RobotMode`, `Utils/TurretAiming.HiveTargets`,
`Utils/TurretAiming.TurretTargetSelector`, `Utils/TurretControl.TurretEncoderTracker` (for `HOME_ANGLE_DEG`),
`robot/Intake`, `robot/IntakeHardware.TransferMotor`, `robot/IntakeHardware.Gate`, `robot/IntakeHardware.BallSensors`,
`Utils/IntakeLogic.IntakeTransferController`, `Utils/IntakeLogic.SensorPairCombiner`.
It does **not** start the old `robot/Turret` or `Vision/Limelight`, because
their code is from the old robot and doesn't match V2 hardware.

**Hardware-map names used:** `fl`, `bl`, `fr`, `br` (drive motors), `pinpoint`,
and the turret's **UNVERIFIED placeholders** `turretServoA`, `turretServoB`,
`turretServoC`, `turretAbsEncoder`, and the intake path's **UNVERIFIED
placeholders** `intake`, `transfer`, `gate`, `intakeColorSensor`,
`intakeColorSensor2`, `magazineColorSensor`, `magazineColorSensor2` (see `robot/README.md`). If any of these are missing
from the configuration, that part shows "not configured" and the OpMode still
runs and drives.

### Controls (gamepad 1)

| When | Control | Action |
|---|---|---|
| Init (before Start) | Dpad up | Alliance = BLUE (also the default) |
| Init (before Start) | Dpad down | Alliance = RED |
| Init (before Start) | **Hold Cross** (A on Xbox/Logitech) | Home the turret: tells the code the turret is at `HOME_ANGLE_DEG` (0° = facing robot-forward, UNVERIFIED) **right now**. Reads the encoder only; **moves nothing**. Re-homes every loop while held; the last one counts. |
| Running | Left stick | Drive forward/back and strafe |
| Running | Right stick X | Turn |
| Running | Right bumper | Toggle mode INTAKE ↔ SHOOT (once per press) |
| Running | Left bumper | Toggle which HIVE CELL is up for **our** alliance (once per press) |
| Running | Dpad up | Reset pose to the alliance corner (once per press, see below) |
| Running | **Right trigger** (hold) | Manual intake. In SHOOT it runs the intake. In INTAKE it only matters while sensor 1 is unset (then the intake runs only while held). |
| Running | **Left trigger** (hold) | Intake reverse, only while held. **Resets the ball count to 0.** |
| Running | **Circle** (hold) | Transfer reverse, only while held. **Resets the ball count to 0.** |
| Running | **Square** (hold) | Feed: runs the transfer in SHOOT when sensor 2 is unset |
| Running | **Triangle** | Reset the ball count to 0 (once per press) |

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

To home: before pressing Init, turn the turret by hand to face robot-forward
(the intake side, `HOME_ANGLE_DEG = 0`, UNVERIFIED). After Init, **hold Cross**
until telemetry shows `Turret homed: true`. Every Init starts unhomed.

Each running loop, `Utils/TurretAiming.TurretTargetSelector` picks the target from the mode,
the pose, the alliance, the up CELL and the placeholders below. That target goes
to `TurretServos.setTargetDeg`, then `TurretServos.periodic()` runs. The target
is fed in **both** modes: INTAKE parks the turret at the home angle.

Telemetry `Turret status` (checked in this order, first match wins):

| Status | Meaning | Target |
|---|---|---|
| `PARKED` | INTAKE mode. Shown even when not homed; check `Turret homed`. | `HOME_ANGLE_DEG` |
| `NOT_HOMED` | SHOOT mode, but you didn't hold Cross during init. | none (NaN) |
| `LIMITS_UNSET` | `TurretServos.MIN_DEG` / `MAX_DEG` are NaN (today). | none |
| `PIVOT_UNSET` | `PIVOT_FORWARD_IN` / `PIVOT_LEFT_IN` are NaN (today). | none |
| `NO_TARGET` | The up CELL's point isn't set in `HiveTargets` (today), or the pose is bad. | none |
| `UNREACHABLE` | The aim angle is outside the limits. The turret waits at the nearest limit. | nearest limit |
| `OK` | Aiming at the up CELL. | aim angle |

"none" means the turret gets **0 power**. The turret also gets 0 power when not
homed, when the limits are NaN, or while the gains are 0 (all true today), so
even `PARKED` doesn't move it yet. CRServos at 0 power don't hold position.

**Placeholders, all UNVERIFIED** (top of `V2TeleOp` unless noted):

| Placeholder | Value | Meaning |
|---|---|---|
| `PIVOT_FORWARD_IN`, `PIVOT_LEFT_IN` | NaN | Turret pivot offset from the Pinpoint point, inches. |
| `TurretServos.MIN_DEG` / `MAX_DEG` | NaN | Turret limits. Kept in `TurretServos` only (one source). |
| `INITIAL_UP_CELL_BLUE`, `INITIAL_UP_CELL_RED` | 0, 0 | Which CELL is up at the start. |
| HIVE CELL coordinates (4) | unset | No `setTarget` calls; a comment in `V2TeleOp` shows where they go. |

**Turret not configured:** if `TurretServos.init()` throws (e.g. a name is
missing from the configuration), telemetry shows `TURRET: not configured (...)`
with the error, every turret call is skipped, and driving still works.

### Intake, transfer and gate
**Status: compiles; logic unit-tested (`Utils/IntakeLogic.IntakeTransferController` and
friends); NOT verified on the robot.** The rules and every status are in
[`Utils/README.md`](../Utils/README.md); the hardware in
[`robot/README.md`](../robot/README.md).

In short: in **INTAKE** the intake and transfer run until sensor 1 has counted
4 balls (`FULL`), and the gate is closed. Press Right bumper for **SHOOT**: the
gate opens (after its delay), the transfer runs until sensor 2 reads empty for
its debounce time (`EMPTIED`), then the mode switches back to INTAKE by itself
and the count resets. A manual switch back to INTAKE keeps the count.

**Ball sensors (Stage E1):** 4 sensors, two per position. Each position's pair
is combined into one distance (`BallSensors.getEntry()` / `getTop()`,
`COMBINE_MODE` ANY by default) and fed to the controller as sensor 1 / sensor 2.
A missing sensor falls back to the other one at its position.

Telemetry: `Loop (ms)`, `Intake status`, `Balls n / 4`, intake power,
transfer power, gate, all 4 sensor distances (`Entry A`, `Entry B`, `Top A`,
`Top B`), and per position the combined distance, combiner status and
present flag. A missing part shows `INTAKE / TRANSFER / GATE / BALL SENSORS:
not configured (...)`; a missing color sensor shows `missing`. **Check the
loop time on the robot with all 4 sensors** (each is one I2C read per loop;
each needs its own I2C bus, see `robot/README.md`).

**Placeholders, all UNVERIFIED** (top of `V2TeleOp` unless noted):

| Placeholder | Value | Meaning |
|---|---|---|
| `PRESENT_DEBOUNCE_SEC`, `ABSENT_DEBOUNCE_SEC` | NaN | Ball counter debounces |
| `EMPTY_DEBOUNCE_SEC` | NaN | Sensor 2 must read empty this long |
| `RUN_ON_SEC` | 0.0 | Transfer run-on after the intake auto-stops |
| `GATE_OPEN_DELAY_SEC` | 0.0 | Gate delay after entering SHOOT |
| `REQUIRE_SHOOTER_READY` | false | No shooter yet; `shooterReady` is always false |
| `TRANSFER_WAITS_FOR_GATE` | true | |
| `BallSensors.SENSOR1/2_THRESHOLD_IN`, `GAIN` | NaN | Pick with **Tune: V2 Ball Sensors** |
| `BallSensors.COMBINE_MODE`, `IGNORE_INVALID` | ANY, true | How each sensor pair is combined |
| `TransferMotor.POWER` | NaN | Transfer always gets 0 until set |
| `Gate.OPEN_POS`, `CLOSED_POS` | NaN | Gate sends nothing until set |

**With today's placeholders:** the status is `SENSOR_UNCONFIGURED` in both
modes. **The intake motor really runs (+/-1.0) while Right / Left trigger is
held**, which makes it the first V2 mechanism that can move. The transfer gets 0,
and the gate gets no command.

### What happens when
- **Init:** gets the drive motors (BRAKE and directions only, no power), resets
  Pinpoint to 0, 0, 0, gets the turret servos and encoder (directions only,
  no power), gets the intake and transfer motors (**power 0** only), the gate
  servo (**no position command**) and the color sensors. **Keep the robot
  still while pressing Init.** Nothing moves during init (match rule G403).
- **Init loop:** reads dpad for the alliance, then for the turret: first
  `observe()` (reads the encoder and keeps turn counting, **no power**), then
  homes while Cross is held. Shows alliance, pose and turret on telemetry. The
  turret control loop (`periodic()`, which sends power) does **not** run during
  init. Because tracking runs every init loop, moving the turret by hand after
  homing is still counted, as long as it moves less than about 28.8° of turret
  (180 encoder degrees) between two loops. It also reads the ball sensors
  (reads only, all 4) and shows their distances. No intake, transfer or gate
  commands are sent during init.
- **Running:** updates Pinpoint, drives, handles the mode, CELL and count-reset
  buttons, runs the intake / transfer / gate controller (which may switch SHOOT
  back to INTAKE), sends the first gate command on the first loop after Start,
  then runs the turret with the updated mode. Shows alliance, mode, X/Y
  (inches), heading (degrees), turret, and intake telemetry.
- **Stop:** sets drive, turret, intake and transfer power to 0. The gate gets
  no command.

### Gotchas / TODO
- **Start pose is 0, 0, 0.** TODO: set the real V2 start pose.
- **The turret can't move** until the limits, pivot offset, CELL coordinates
  and gains are measured/tuned. Nothing about it has run on the robot.
- Before trusting the turret, check the servo directions (+ power must increase
  the angle) with low gains and a hand on the stop button. See `robot/README.md`.
- If Left bumper or Triangle is held through Start, it won't act. Release and press again.
- **Mode affects the turret, intake, transfer and gate.** The shooter doesn't exist yet.
- The intake path's hardware names, directions and all values are unverified.
  Test the intake with the robot on blocks first.
- Drive motor directions and Pinpoint offsets come from the old robot and are
  unverified on V2. Check them first if driving or pose looks wrong.
- Heading is shown as **-180° to 180°**.
- Telemetry is the plain Driver Station kind. This OpMode doesn't use FTC Dashboard.
