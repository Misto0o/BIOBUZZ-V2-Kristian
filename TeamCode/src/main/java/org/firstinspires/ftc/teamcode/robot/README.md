# robot/

Robot subsystems. Each class is a **singleton**: there is only ever one copy,
which you get through a static field or method instead of `new`.

| Class | Get it with | Status |
|---|---|---|
| `Drivetrain` | `Drivetrain.getInstance()` | From the old robot. Motor directions unverified on V2. |
| `Pinpoint` | `Pinpoint.INSTANCE` | From the old robot. Pod offsets and directions unverified on V2. |
| `Turret` | `Turret.INSTANCE` | **Old-robot scaffolding.** Will be rewritten for V2. |

Singletons keep their state between OpModes for as long as the app is running,
so always call the class's init method at the start of every OpMode.

---

## Drivetrain

Robot-centric mecanum drive with four motors.

**Hardware-map names:** `fl` (front left), `bl` (back left), `fr` (front right),
`br` (back right). All four are `DcMotorEx`.

**Key methods**
- `init(HardwareMap)`: call once in your OpMode's init. Gets the four motors,
  sets them to BRAKE, and sets their directions. It does not move anything.
- `drive(double y, double x, double rx)`: call every loop. `y` = forward,
  `x` = strafe, `rx` = turn, each from -1 to 1. Powers are scaled down so no
  motor goes above 1.
- `setTurnSpeed(double)` / `getTurnSpeed()`: store a turn-speed value (default 1).

**Gotchas**
- Motor directions are fl FORWARD, bl REVERSE, fr FORWARD, br FORWARD, from the
  old robot. **Unverified on V2.** If the robot drives the wrong way, these
  (and the mixing formula below) are the first thing to check.
- The mixing formula is not the textbook one. For example, `fl = x + y + rx` and
  `bl = x - y - rx`, with comments saying "rx negated". It was tuned to the old
  robot's wiring, so don't assume it matches V2.
- `turnSpeed` is stored but `drive()` never uses it. Setting it has no effect.
- The class has `@Config` (FTC Dashboard) but no public static fields, so
  nothing from it appears on Dashboard.

---

## Pinpoint

Robot position tracking (odometry) using the goBILDA Pinpoint odometry computer
with two dead-wheel pods and its built-in IMU.

**Hardware-map name:** `pinpoint` (`GoBildaPinpointDriver`).

**Key methods**
- `init(HardwareMap)`: call once in init. Sets pod offsets, pod type, and
  encoder directions, then calls `resetPosAndIMU()`, which sets the position to
  0, 0, 0 and recalibrates the IMU. **The robot must be still** for about 0.25 s.
  This does not move any motor or servo.
- `periodic()`: **call every loop.** Reads the sensor. If you skip this, the
  position never changes.
- `getPosX()` / `getPosY()`: position in **inches**.
- `getHeading()`: heading in **degrees**.
- `updatePosition(Pose2D)`: set the robot's position, e.g. a known start pose.
- `relocalizePositionFromTag(x, y)`: correct X/Y only (inches), keeping heading.
- `relocalizeFull(x, y, headingDeg)`: correct X, Y, and heading.

**Gotchas**
- Pod offsets are `4.5, -7.125` inches, the pods are set to
  `goBILDA_4_BAR_POD`, and the encoder directions are FORWARD (X) / REVERSED (Y).
  All of these come from the old robot. **Unverified on V2.**
- The code comment says heading is `[0, 360)`, but the SDK 12 driver actually
  returns **-180° to 180°**. Code that needs 0–360 must convert it.
- Before `init()` runs, the getters return 0 instead of crashing, which can
  hide a missing `init()` call.
- `Turret` and `Limelight` both read from `Pinpoint.INSTANCE`.
- Ask before editing `Pinpoint.java` (see `CLAUDE.md`).

---

## Turret

> **Status: old-robot scaffolding.** This is the previous robot's shooter and
> turret code. It is kept so `Vision/Limelight` compiles and will be rewritten
> for V2. The V2 robot's hardware does not match it. Do not initialize it on V2.

What it did on the old robot: a two-motor flywheel shooter (bang-bang speed
control), a rotating turret (PD control on an analog absolute encoder) aimed
at the alliance goal using Pinpoint, and a hood servo.

**Hardware-map names:** `shoot1`, `shoot2` (flywheel, `DcMotorEx`), `turret`
(`DcMotor`), `hood` (`Servo`), `turretEncoder` (`AnalogInput`).

**Key methods**
- `initialize(HardwareMap)`: gets hardware, sets flywheel power to 0, and loads
  the lookup tables from `Utils/ShooterTables`.
- `periodic()`: runs the flywheel, turret, and hood control every loop.
  **This moves hardware**: it sets the hood servo (default target 1.0) and
  powers the turret motor.
- `aimAtGoal(Aliance, int)`: sets the turret target angle toward the goal.
- `setVelocity()`, `isSettled()`, `setHoodPosition()`, `getTurretAngle()`,
  and the calibration helpers.
- `distanceToVelocity(x, y, Aliance)` / `distanceToPosition(x, y, Aliance)`:
  look up shooter speed and hood position for a field position.

**Gotchas**
- **`distanceToVelocity()` and `distanceToPosition()` throw an exception**
  (`Interpolator has no data points`) because `ShooterTables` is currently
  empty.
- Goal coordinates (`BLUE_GOAL_X/Y`, `RED_GOAL_X/Y`), turret limits (80°–350°),
  `turretOffSet`, and PD gains are all old-robot and old-game values.
- `Vision/Limelight.getPositionFromTargetTranslation()` uses this class's goal
  coordinates and `getTurretAngle()`.
