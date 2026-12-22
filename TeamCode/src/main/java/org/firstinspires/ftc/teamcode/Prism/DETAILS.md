> **OLD REFERENCE, written before the 12/2026 cleanup. Where it disagrees with [README.md](README.md) or the code, they win.**
> Moved: `IntakeLogic` -> `Utils/Automation`; `TransferMotor` -> `robot/Transfer`; `Gate` -> `robot/Gate`; `Wedge` -> `robot/FlowerWedge`;
> `BallSensors` -> `Utils/DistanceSensor` + `Utils/BrushlandColorSensor`; `TurretSystem` -> `robot/V2Turret` (`TurretTuning` -> `tuning/TurretTools`); `robot/Leds` -> `Utils/Leds`;
> `Interpolator` -> `Utils/ShooterTables`. Deleted: `MovingShot`, the drift filter, `ThresholdCapture`, Full Robot Test, Mechanism Test,
> Lower Mechanisms, Wedge tuning. Deleted code is in git history (commit 849095c).

# Prism/ — technical details

> **New here? Read [README.md](README.md) first.** It explains this folder in plain English.
> This file is the full engineering reference: every constant, status, rule and open assumption.

**Vendor code, copied unchanged. Don't edit these files** (update them by copying
a newer vendor version, and re-run the unit tests).

| Class | What it is |
|---|---|
| `GoBildaPrismDriver` | I2C driver for the goBILDA Prism RGB LED Driver (address `0x38`). An `@I2cDeviceType` with `xmlTag = "goBILDAPrism"`, so it shows up as a device type in the Robot Controller configuration. |
| `PrismAnimations` | Animations the device plays itself: `Solid`, `Blink`, `Pulse`, `SineWave`, `DroidScan`, `Rainbow`, `Snakes`, `RainbowSnakes`, `Random`, `Sparkle`, `SingleFill`, `PoliceLights` (all extend `AnimationBase`). |
| `Color` | RGB colour plus named constants (`RED`, `GREEN`, `BLUE`, `ORANGE`, `PURPLE`, `CYAN`, `WHITE`, `TRANSPARENT` = off, ...). |
| `Direction` | `Forward` / `Backward` (used by some animations). |

**Source:** `https://github.com/goBILDA-Official/FtcRobotController-Add-Prism`,
branch **`Add-Prism`** (the default `master` branch has no Prism code), commit
`2141fd7ebb1e181c2e6aadb436bf6d2139f6fe10`, folder
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Prism/`. The four files are
**byte-identical** to the vendor's; the package (`org.firstinspires.ftc.teamcode.Prism`)
already matches this folder, so not even the package line was changed. The
vendor's example OpModes (`GoBildaPrismExample`, `GoBildaPrismArtboardExample`,
`GoBildaPrismConfigurator`) were **not** copied.

**License:** each file carries an **MIT License** header, "Copyright (c) [2025]
[Base 10 Assets, LLC]". Keep it. (The vendor repo's top-level `LICENSE` is the FIRST
FTC SDK's BSD-style license, which covers the SDK part of that repo.)

**Who uses it:** only `Leds.PrismLeds` (and through it `teleop/V2TeleOp` and
`tuning/V2LedTuning`). Methods used: `getNumberOfLEDs()`, `clearAllAnimations()`,
`insertAndUpdateAnimation(LayerHeight.LAYER_0, animation)`, and on animations
`setBrightness`, `setStartIndex`, `setStopIndex`; constructors `Solid(Color)` and
`Blink(Color, Color, period ms, primary period ms)`.

**Vendor notes worth knowing:**
- `doInitialize()` casts the I2C client to `LynxI2cDeviceSynch` and sets the bus to
  400 kHz (FAST). Every other device on the same I2C bus then runs at 400 kHz too.
- `setStripLength(int)` and the artboard methods **save to the device**. Our code
  never calls them. The device may play a saved **boot artboard** at power-up,
  before any OpMode runs: check what it shows (R202.J).
- We only use the `Color` constants (no RGB values typed by hand).
