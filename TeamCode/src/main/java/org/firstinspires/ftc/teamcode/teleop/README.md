# teleop/

Driver-controlled OpModes.

| OpMode (Driver Station name) | Class | Status |
|---|---|---|
| **V2 TeleOp** (group `V2`) | `V2TeleOp` | Skeleton: drive and odometry only. Compiles; **not yet tested on the robot.** |

---

## V2TeleOp

A minimal robot-centric TeleOp for the V2 robot. It drives, tracks position with
Pinpoint, and has an INTAKE/SHOOT mode switch that isn't connected to any
mechanism yet.

**Uses:** `robot/Drivetrain`, `robot/Pinpoint`, `Utils/Aliance`.
It does **not** start `robot/Turret` or `Vision/Limelight`, because their code
is from the old robot and doesn't match V2 hardware.

**Hardware-map names used:** `fl`, `bl`, `fr`, `br` (drive motors), `pinpoint`.

### Controls (gamepad 1)

| When | Control | Action |
|---|---|---|
| Init (before Start) | Dpad up | Alliance = BLUE (also the default) |
| Init (before Start) | Dpad down | Alliance = RED |
| Running | Left stick | Drive forward/back and strafe |
| Running | Right stick X | Turn |
| Running | Right bumper | Toggle mode INTAKE ↔ SHOOT (once per press) |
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

### What happens when
- **Init:** gets the drive motors (BRAKE and directions only, no power) and
  resets Pinpoint to 0, 0, 0. **Keep the robot still while pressing Init.**
  Nothing moves during init (match rule G403).
- **Init loop:** reads dpad for the alliance and shows alliance and pose on telemetry.
- **Running:** updates Pinpoint, drives, handles the mode toggle, and shows
  alliance, mode, X/Y (inches), and heading (degrees).
- **Stop:** sets drive power to 0.

### Gotchas / TODO
- **Start pose is 0, 0, 0.** TODO: set the real V2 start pose.
- **Mode does nothing yet.** It's only shown on telemetry until intake and
  shooter mechanisms exist.
- Drive motor directions and Pinpoint offsets come from the old robot and are
  unverified on V2. Check them first if driving or pose looks wrong.
- Heading is shown as **-180° to 180°**.
- Telemetry is the plain Driver Station kind. This OpMode doesn't use FTC Dashboard.
