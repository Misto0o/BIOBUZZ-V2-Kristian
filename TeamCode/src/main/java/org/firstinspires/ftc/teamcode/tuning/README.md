# tuning/: pit tools, not match programs

**All compile; none has been run on the robot in this version.** Nothing moves in Init. Every screen shows its
buttons. Robot on blocks for the first try, hand on STOP. Dashboard is for the pit only (R704).

| Driver Station name | File | Use |
|---|---|---|
| **Tune: V2 Config Check** | `V2ConfigCheck` | Run first. What is in the config and what really answers |
| **Tune: V2 Lower Body** | `V2LowerBodyTest` | Drive + move each lower mechanism by hand. Finds the gate open position |
| **Tune: V2 Servo Zero** | `V2ServoZero` | Drive + step any servo and read the value to paste |
| **Tune: V2 Ball Sensors** | `V2BallSensorTuning` | Ball counting times (Dashboard) |
| **Tune: V2 Color Sensor** | `V2ColorSensorTuning` | One-time I2C setup of each exit sensor |
| **Tune: V2 Turret Test** | `V2TurretTest` | Drive + turret limits, directions, gains (Dashboard) |
| **Tune: V2 Shooter Data** | `V2ShooterDataCollection` | Drive + turret aim + speed / hood table (Dashboard) |
| **Tune: V2 LEDs** | `V2LedTuning` | LED colors |
| **Tune: V2 Camera** | `V2CameraTuning` | ThriftyCam (Dashboard) |

`TurretTools.java` is not an OpMode: it holds the turret logic only pit tools use (limit guard, jog ramp, direction
test, step response, paste lines). Turret Test uses it; Drive Test uses its jog ramp.

`throwaway/` (delete when no longer needed): **Drive Test**, **Pinpoint Check**, **Drift Logger**, **Field Centric**.

## Buttons (sticks always drive, unless the tool moves nothing)

**Lower Body:** hold RB / LB intake forward / reverse. Hold right / left trigger transfer forward / reverse. Dpad left / right
transfer power. Triangle gate open, Cross gate closed, Dpad up / down gate open position (shown to paste).
Options "I can see the gate is open". Square left wedge servo, Circle right wedge servo.
The transfer is limited to 0.2 (UNVERIFIED) both ways until the gate is open **and** that position is known:
`Gate.OPEN_POS`, or confirmed by eye with Options. Moving or closing the gate cancels the confirmation.
If one part joins both wedge servos, do not leave them in different positions.

**Servo Zero:** Dpad left / right pick servo, Dpad up / down value, Circle step size, **Square sends it (first move)**. A servo
jumps to its first value, so set the number near where it is. The hood starts at 0.5, a guess. Turret servos are
continuous: hold RB / LB to spin only, they cannot be zeroed.

**Turret Test:** Options next mode, right stick button = power 0. HAND: hold Cross home, Dpad left / right record limits, Share clear.
JOG: hold left / right trigger. DIR TEST: Triangle both, Square one, Dpad select, Circle abort. GAINS: Dpad target,
Triangle / Cross kP, Circle / Square kD, RB / LB max power. No power until the direction test passes.

**Shooter Data:** Init: hold Cross = home turret. RB flywheel on / off: on = the turret aims at our up CELL, off = it parks forward
(V2 TeleOp tracks all the time; power 0 until homed and its values are set). Circle kill, LB up CELL, hold Square feed (READY only), hold right trigger intake.
After each shot: **Cross = it went in, Dpad left = it missed**, Triangle undo. Only made shots become table lines; misses are
listed on the screen. Init: Dpad up / down BLUE / RED. Every shot, with the robot position, is also saved in `/sdcard/FIRST/v2_shot_points.txt`.

**Ball Sensors** (moves nothing): Triangle reset count, hold RB exit counting on, hold left trigger reversing, Options clear events.
**Color Sensor** (moves nothing): Dpad left / right select, Cross write the distance (refused while NaN).
**LEDs:** Dpad left / right state, Dpad up / down brightness, Square 1-minute loop test.
**Camera:** Init only. Cross rebuild, Square add sample, Triangle fit, Share clear.
**Config Check:** no buttons, moves nothing.
**Drive Test:** Options next mode. SINGLE: hold Dpad for one wheel, then Triangle forward / Cross backward. COMPOSITE: hold Dpad up / right or RB, then
Triangle pass / Cross fail. **Pinpoint Check:** Dpad up, Dpad left, Triangle start the push tests. **Drift Logger:** Cross restart.
**Field Centric:** Triangle zero heading, Cross field / robot.

## Reading Config Check

| Text | Meaning |
|---|---|
| `responding`, `RESPONDING`, `CONNECTED`, `PLUGGED IN` | Really checked: hub, Pinpoint / Prism, Limelight, webcam |
| `found in config, cannot verify` | Motor, servo, digital or analog: the hub cannot tell if it is plugged in. Test it with Lower Body |
| `MISSING` | A wired part has no config entry |
| `not in the config (fine ...)` | Not wired yet, or a spare exit sensor |
| `WRONG TYPE`, `starting it FAILED` | The entry has another type, or the device did not start |

When the shooter, Pinpoint or cameras are wired, change their `Need.LATER` to `Need.WIRED` in `V2ConfigCheck.ENTRIES`.
