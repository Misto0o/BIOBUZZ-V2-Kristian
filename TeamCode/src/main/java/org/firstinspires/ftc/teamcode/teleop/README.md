# teleop/: driving the robot

**Compiles and unit-tested; not run on the robot.** No Dashboard code in this folder.

| Driver Station name | File | Use |
|---|---|---|
| **V2 TeleOp** | `V2TeleOp.java` | The match program |
| **V2 Drive Only** | `V2DriveOnly.java` | Wheels only. `FIRST_TEST_SCALE` is 1 = **full speed**; lower it for a first test |

## V2 TeleOp buttons (gamepad 1, also on the screen)

| Button | Does |
|---|---|
| Left stick / right stick X | Drive and strafe / turn, full speed, always |
| Triangle | INTAKE on, stays on (leaves shoot mode) |
| Circle | **KILL**: intake, transfer and flywheel 0, gate closed, turret power 0. Driving still works |
| Square | Shoot mode: spin up, wait for READY, then **hold Square to fire** |
| Dpad up / Dpad down | Wedge DOWN (deployed) / UP (stowed) |
| Right bumper | Shoot mode on / off |
| Left bumper | Switch which CELL is up |
| Cross (hold) | Fire override, shoot mode only |
| Left trigger (hold) | **UNJAM**: intake reverses (full power), transfer reverses at 0.2, gate closed, nothing fires. Release = back to what was running |
| Options | Set the position to our corner |
| Share | Ball count to 0 |

During Init: Dpad up / down = BLUE / RED, hold Cross = home the turret (facing forward, toward the intake = 270).
Nothing moves. The turret tracks our up CELL in intake and shoot mode, once homed and its values are set.

- Without flywheels in the config, READY comes from a **fake** 2.0 s spin-up (`FAKE_REV_SECONDS`). With
  flywheels it is the real speed check.
- Releasing Square closes the gate. A Square held since the spin-up does not fire: press it again.
- **UNJAM** works in every state, also after Circle, and wins over Square and Cross. Shoot mode and the flywheel
  keep going. If Square (once READY) or Cross is still held when you release it, firing starts again.
- Circle also stops an unjam: release Left trigger and hold it again to restart. One held through Start does not count.
- The 0.2 is `UNJAM_TRANSFER_POWER` in `Utils/Automation.java`. It works while `Transfer.POWER` is still unset.
- `EMPTY_DEBOUNCE_SEC` must stay NaN: a number would fire without Square.
- Screen messages in capitals say what is unset, for example `FIRING BLOCKED: set gate open position`.

## V2 Drive Only buttons

Left stick = drive / strafe, right stick X = turn. Nothing else.

## Before the first run

Robot on blocks, hand on STOP. After Start the gate goes to closed (0.0) by itself.
