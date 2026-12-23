# robot/: one file per part

**Not verified on the robot**, except the measured wedge positions and values marked "measured".

| File | Part | Config names |
|---|---|---|
| `Drivetrain.java` | 4 drive motors, robot-centric. **Protected.** | `fl` `bl` `fr` `br` |
| `Pinpoint.java` | Position on the field. Resets at Init: keep the robot still. **Protected.** | `pinpoint` |
| `Intake.java` | Intake motor (old robot's code). **Protected.** | `intake` |
| `Transfer.java` | Motor that pushes balls to the gate | `transfer` |
| `Gate.java` | Servo that holds the balls | `gate` |
| `FlowerWedge.java` | Two mirrored servos, UP (stowed) / DOWN (deployed) | `wedgeLeft` `wedgeRight` |
| `Shooter.java` | Flywheel (bang-bang) and hood | `shoot1` `shoot2` `hood` |
| `V2Turret.java` | Turret: aiming math, angle tracking, control, safety stops, servos | `turretServoA` `turretServoB` `turretAbsEncoder` |
| `Turret.java` | OLD robot's turret. Not used by V2; `Vision/Limelight.java` needs it to compile. | none (do not create its names) |

`FlowerWedge.java`, `Shooter.java` and `V2Turret.java` have a `PURE LOGIC, NO HARDWARE` section (tested on a PC) and a
`HARDWARE` section. The pit-only turret logic is in [`tuning/TurretTools.java`](../tuning/README.md). Ball sensors and LEDs are in [`Utils/`](../Utils/README.md).

## Values

| Constant | Value | Status |
|---|---|---|
| `Gate.CLOSED_POS` | 0.0 | From the team, servos zeroed 12/16 |
| `Gate.OPEN_POS` | NaN | Unset: **firing is blocked**. Find with Tune: V2 Lower Body |
| `FlowerWedge.LEFT_UP` / `LEFT_DOWN` | 0.200 / 0.700 | Measured on the robot 12/20 |
| `FlowerWedge.RIGHT_UP` / `RIGHT_DOWN` | 0.400 / 0.900 | Measured 12/20 as raw 0.600 / 0.100; the servo is REVERSE, so the code holds 1 - raw |
| `Transfer.POWER` | NaN | Unset: transfer sends 0 while firing |
| `Transfer.INTAKE_TRANSFER_POWER` | NaN | Unset: transfer sends 0 while the gate is closed |
| `Transfer.MANUAL_CAP` | 0.2 | UNVERIFIED. Limit for hand tests unless the gate is open |
| Flywheel, hood, turret numbers | NaN or 0 | Unset: those parts do not move |

A servo or horn change means measuring again. NaN always means "not measured, do not move".

## Rules in the code

- `init` moves nothing (G403). Servos get their first position after Start.
- A missing part throws in its own `init`; OpModes catch it, show it, and keep driving.
- In V2 TeleOp, `Transfer` and `Gate` are commanded only with `apply(controller output)`.
  `manual(...)` is for Tune: V2 Lower Body only.
- Turret angles: 270 = forward (toward the intake), counter-clockwise from above is positive.
- The turret servos are continuous rotation: at power 0 they do not hold position and may creep.
- Never drive the hood or gate into a hard stop.
