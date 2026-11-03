# teleop/

Driver-controlled OpModes.

| OpMode (Driver Station name) | Class | Status |
|---|---|---|
| **V2 TeleOp** (group `V2`) | `V2TeleOp` | Drive, odometry, and V2 turret wiring. Compiles; turret logic unit-tested; **not yet tested on the robot.** |

---

## V2TeleOp

A robot-centric TeleOp for the V2 robot. It drives, tracks position with
Pinpoint, has an INTAKE/SHOOT mode switch, and runs the V2 turret
(`robot/TurretServos`). **With today's placeholders the turret cannot move**;
telemetry shows the reason as a status (see "Turret" below).

**Uses:** `robot/Drivetrain`, `robot/Pinpoint`, `robot/TurretServos`,
`Utils/Aliance`, `Utils/RobotMode`, `Utils/HiveTargets`,
`Utils/TurretTargetSelector`, `Utils/TurretEncoderTracker` (for `HOME_ANGLE_DEG`).
It does **not** start the old `robot/Turret` or `Vision/Limelight`, because
their code is from the old robot and doesn't match V2 hardware.

**Hardware-map names used:** `fl`, `bl`, `fr`, `br` (drive motors), `pinpoint`,
and the turret's **UNVERIFIED placeholders** `turretServoA`, `turretServoB`,
`turretServoC`, `turretAbsEncoder` (see `robot/README.md`). If the turret names
are missing from the configuration, the OpMode still runs and drives.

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

Each running loop, `Utils/TurretTargetSelector` picks the target from the mode,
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

### What happens when
- **Init:** gets the drive motors (BRAKE and directions only, no power), resets
  Pinpoint to 0, 0, 0, and gets the turret servos and encoder (directions only,
  no power). **Keep the robot still while pressing Init.** Nothing moves during
  init (match rule G403).
- **Init loop:** reads dpad for the alliance, homes the turret while Cross is
  held, and shows alliance, pose and turret on telemetry. The turret control
  loop does **not** run during init, so the turret angle only updates while
  Cross is held.
- **Running:** updates Pinpoint, drives, handles the mode and CELL toggles,
  runs the turret, and shows alliance, mode, X/Y (inches), heading (degrees),
  and turret homed / angle / target / status / up CELL / power.
- **Stop:** sets drive power to 0 and turret power to 0.

### Gotchas / TODO
- **Start pose is 0, 0, 0.** TODO: set the real V2 start pose.
- **The turret can't move** until the limits, pivot offset, CELL coordinates
  and gains are measured/tuned. Nothing about it has run on the robot.
- Before trusting the turret, check the servo directions (+ power must increase
  the angle) with low gains and a hand on the stop button. See `robot/README.md`.
- If Left bumper is held through Start, it won't toggle. Release and press again.
- **Mode only affects the turret.** Intake and shooter mechanisms don't exist yet.
- Drive motor directions and Pinpoint offsets come from the old robot and are
  unverified on V2. Check them first if driving or pose looks wrong.
- Heading is shown as **-180° to 180°**.
- Telemetry is the plain Driver Station kind. This OpMode doesn't use FTC Dashboard.
