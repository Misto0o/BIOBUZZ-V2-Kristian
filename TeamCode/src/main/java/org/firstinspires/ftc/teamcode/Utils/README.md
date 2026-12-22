# Utils/: automation, sensors, LEDs and small helpers

**Not verified on the robot** unless a line says so. Unit tests run on a PC.

| File | What it does |
|---|---|
| `Automation.java` | The automated behavior: `ShootSequence` (Triangle / Circle / Square states), `BallCounter` and `BallPassCounter` (ball counting), `GateLogic`, `IntakeTransferController` (gate and transfer), `UnjamHold` (the unjam button), `cycleStep` (one loop of intake + shooter). Pure logic, no hardware. |
| `DistanceSensor.java` | Pololu 5 cm entry beam, config name `entryBeam`. Pin LOW = ball. |
| `BrushlandColorSensor.java` | Exit sensors, config names `exitSensor1` to `exitSensor4` (fit 1 to 4). Digital in use; `Setup` is the one-time I2C setup. |
| `Leds.java` | `LedStatus` picks the color, `PrismLeds` sends it (config name `prism`, optional). |
| `ShooterTables.java` | The OLD robot's tables and `Interpolator`. Kept only because `robot/Turret.java` needs them, and `Vision/Limelight.java` needs `Turret`. V2 uses `ShotTables` in `robot/Shooter.java`. |
| `Aliance.java` | `BLUE` / `RED`. Spelled with one "l". |

## The safety rule (one place only)

`Automation.IntakeTransferController`: the transfer runs at FULL only in a loop where the gate is
commanded OPEN. Otherwise it is held to the LOW power. `Transfer.manual` (used by Tune: V2 Lower Body)
calls the same function with a 0.2 limit.

Unjam (`Inputs.unjam`, status `UNJAM`) wins over every other input: gate CLOSED, no firing, intake reversed, transfer
reversed at `UNJAM_TRANSFER_POWER` (0.2, from the team, UNVERIFIED). A ball pushed back out past the entry beam counts -1.

## Numbers still unset (NaN) in `Automation.java`

`ENTRY_DEBOUNCE_SEC`, `ENTRY_MIN_CLEAR_SEC`, `ENTRY_STUCK_SEC`, `EXIT_DEBOUNCE_SEC`, `EXIT_MERGE_WINDOW_SEC`,
`DRIFT_FIX_SEC`. Find them with **Tune: V2 Ball Sensors**. While the entry times are unset there is no ball
count, so the intake does not stop at 4 by itself (G407: the drivers must watch).

`Automation`, `ShooterTables` and `Aliance` must stay free of hardware code (`MatchRuleSourceTest`).
