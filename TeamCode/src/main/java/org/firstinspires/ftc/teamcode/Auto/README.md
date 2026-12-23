# Auto

Autonomous OpModes. **They do not move the robot yet:** `pedro/Constants.create()` returns `null`, so each one shows
`PEDRO NOT CONFIGURED` and sits still. Compiles only; never run on the robot.

| File | Name on the Driver Station | What it does (once Pedro is set up) |
|---|---|---|
| `redSimpleAuto` | Shoot and Path Auto | Waits 2.5 s, then drives one straight line from (56, 8) to (5.7, 105.3). |
| `redSoloAuto` | redSoloAuto | 8 straight paths with waits between them. |

- Neither runs the intake, transfer, gate or shooter. The "shoot" steps are waits.
- Poses are inches and degrees, UNVERIFIED on the field.
