# tuning/ — tools for measuring the robot

> **Plain-English guide.** Every control, Dashboard value, safety rule and step is in
> [DETAILS.md](DETAILS.md). Read that before you tune a part for real.

**These are NOT match programs.** They're pit tools for measuring the numbers the
robot code needs (most of those numbers are "NaN = not measured yet" today).
**Nothing here has run on the real V2 robot yet.**

---

## The basic idea

1. You run a tuning tool on the robot.
2. It shows readings on the screen, or lets you move one part carefully.
3. You find the right number.
4. Many tools **print a line of code** for you. You paste it into the right file in
   `robot/` and redeploy.

Values you change on Dashboard **only last until the robot app restarts**. Only
pasted code is permanent.

**FTC Dashboard** is a web page on a laptop connected to the robot's Wi-Fi. It lets
you change numbers while a tool runs. Some tools use it. **Pit only:** no laptop on
the robot's Wi-Fi during a match (rule R704.C).

---

## Which tool do I use?

| I want to... | Driver Hub name | File |
|---|---|---|
| Check every motor, servo and sensor is plugged in and named right | **Tune: V2 Config Check** | `V2ConfigCheck.java` |
| Check the odometry (Pinpoint) counts the right way | **Tune: V2 Pinpoint Check** | `V2PinpointCheck.java` |
| Check each drive wheel spins the right way | **Tune: V2 Drive Test** | `V2DriveTest.java` |
| Check the intake, transfer, gate, hood and flywheel one by one | **Tune: V2 Mechanism Test** | `V2MechanismTest.java` |
| Quickly hand-test the intake, transfer and wedge | **Tune: V2 Lower Mechanisms** | `V2LowerMechTest.java` (can be deleted later) |
| Set up the exit sensors (once per sensor) | **Tune: V2 Exit Sensor Setup** | `V2ExitSensorSetup.java` |
| Tune the ball counting | **Tune: V2 Ball Sensors** | `V2BallSensorTuning.java` |
| Set up the turret (limits, direction, gains) | **Tune: V2 Turret** | `V2TurretTuning.java` |
| Find the flower wedge's up and down positions | **Tune: V2 Wedge** | `V2WedgeTuning.java` |
| Fill the shooter's speed and hood table | **Tune: V2 Shooter Data** | `V2ShooterDataCollection.java` |
| Check the status LED colours | **Tune: V2 LEDs** | `V2LedTuning.java` |
| Tune the black-and-white floor camera | **Tune: V2 Camera** | `V2CameraTuning.java` |
| Measure how much the odometry drifts | **Tune: V2 Drift Logger** | `V2DriftLogger.java` |
| Try field-centric driving (just to compare) | **Tune: V2 Field Centric** | `V2FieldCentricTest.java` |
| Drive and run intake + transfer + gate + wedge together (no flywheels) | **Tune: V2 Full Robot Test** | `V2FullRobotTest.java` |

**Build day order:** Config Check → Pinpoint Check → Mechanism Test (flywheel hand-spin
check) → Drive Test → Mechanism Test (the rest). The full order, with every value to
fill in, is in `BUILD_DAY_CHECKLIST.md` at the top of the project.

---

## Safety rules that apply to every tool

- **Robot on blocks** for the first test of anything that moves. **Hand on STOP.**
- **Nothing moves during Init** (rule G403).
- Every power limit and threshold starts as **NaN = off**. You have to type a value
  before anything moves.
- Motors only run **while you hold** the button, and stop when you let go.
  Holding two buttons = nothing runs.
- Servos don't move until you type in where they **physically are right now**, so
  they don't jump.
- **Never drive a servo into a hard stop.** It stalls and can burn out (rule R502).

---

## Each tool in one paragraph

**Tune: V2 Config Check.** Lists all 24 hardware names the code expects and shows
**FOUND / MISSING / WRONG TYPE** for each one. Moves nothing. Run this first, every
time the configuration changes. A missing `exitSensorN` is fine if that sensor isn't fitted.

**Tune: V2 Pinpoint Check.** Moves nothing. Push the robot forward (X should go up),
push it left (Y should go up), and rotate it counter-clockwise (heading should go up).
It tells you what to flip if one goes the wrong way.

**Tune: V2 Drive Test.** Robot on blocks. Runs **one wheel at a time** (Dpad picks
the wheel), and you press Triangle if the wheel would roll the robot forward or Cross
if backward. Then it tests forward, strafe and turn all together. It prints which
motor direction to flip in `Drivetrain.java` (protected file: ask first).

**Tune: V2 Mechanism Test.** One part at a time (Options switches part): intake,
transfer, gate, hood, flywheel, and a **SEQUENCE** mode that runs intake + transfer +
gate together the same way TeleOp does. Use it to find the gate's open position, the
hood limits, motor directions and the transfer's low power. For the flywheel you
**spin it by hand first** (no power) to check both encoders.

**Tune: V2 Lower Mechanisms.** A quick hand test: hold bumpers for the intake,
triggers for the transfer, and Dpad up/down to step the wedge. Nothing else.

**Tune: V2 Full Robot Test.** Drive the robot and run the intake, transfer, gate and wedge
together on the field, **without the flywheels**. It uses the real robot classes (the same
intake/transfer/gate controller and interlock as V2 TeleOp), so it never opens the gate or runs
the transfer any other way. No Dashboard. Nothing moves in Init; the gate goes to closed on the
first loop after Start. The flywheels never run: a **fake rev** timer (`FAKE_REV_SECONDS` = 2.0)
stands in for "flywheels at speed", and it feeds the same controller input V2 TeleOp uses, so the
real rule (fire button **and** ready) opens the gate. Screen states: IDLE / INTAKE / REVVING /
READY / FIRING.

| Button (gamepad 1) | What it does |
|---|---|
| Left stick | Drive / strafe (robot-centric, full speed, no limiter). Works at all times after Start |
| Right stick X | Turn (full speed) |
| Triangle | INTAKE **on and stays on** until Circle: intake full, transfer at `INTAKE_TRANSFER_POWER`, gate closed. From a shoot state it leaves SHOOT and goes back to INTAKE |
| Circle | **KILL**: intake 0, transfer 0, gate closed, shoot mode off, fake rev cancelled, IDLE. Driving still works |
| Square (1st press) | SHOOT mode, gate closed, fake rev starts: REVVING for `FAKE_REV_SECONDS`, then READY. Presses while REVVING are ignored |
| Square (press and hold, in READY) | FIRE: gate open **and** transfer full in the same loop, intake full. Release = gate closed, transfer back to LOW, READY again (a Square held since REVVING does not fire: press again) |
| Dpad up | Wedge to **DOWN** (deployed) |
| Dpad down | Wedge to **UP** (stowed / raised for the start) |

No other button does anything. In REVVING and READY the intake keeps running; the transfer is
stopped until the first shot of that SHOOT session and at LOW after it (the controller's rule).

With the gate open position unset (NaN, today) firing stays blocked and the screen says
`FIRING BLOCKED: set gate open position`. The wedge positions were measured on the robot 12/20 (left UP 0.200 / DOWN 0.700,
right UP 0.600 / DOWN 0.100, raw servo values), so `WEDGE POSITIONS NOT SET (use Tune: V2 Wedge)`
no longer shows; it would come back only if a position were set to NaN again. "Full" transfer is
`TransferMotor.POWER`: NaN today, so it sends 0 while firing until that is set (the screen says
`FULL TRANSFER POWER NOT SET`). Run it **after** setting the
gate open position and `INTAKE_TRANSFER_POWER` (Mechanism Test, SEQUENCE).

**Tune: V2 Exit Sensor Setup.** Run it once per exit sensor. The sensor is plugged
into an **I2C port** for this. Hold a ball in front, read the distance, set the
threshold, and press **Cross** to save it into the sensor. Then move the cable to a
**digital port** for normal use.

**Tune: V2 Ball Sensors.** Moves nothing. Shows the entry sensor and each exit
sensor live, plus the ball count. Change the timing numbers on Dashboard and pass
balls by hand until every ball counts exactly once.

**Tune: V2 Turret.** The most careful one. Read its section in DETAILS.md first.
Home it (hold Cross with the turret facing forward), push it by hand to record the left
and right limits, run the **direction test**, then tune the gains. The turret
**won't move under power until the direction test passes.**

**Tune: V2 Wedge.** Type where the servos are now, step them with the Dpad, then press
Triangle to save UP and Cross to save DOWN. Do the first try **with the linkage
disconnected**. The UP / DOWN positions are already set (measured on the robot 12/20); use this again only
after a servo or horn change, which means they must be re-measured. Note: its two servos share one
base with at most ±`MAX_TRIM` (0.05) trim, but the measured left and right logical positions differ
by 0.200, so re-measuring may be easier with **Tune: V2 Lower Mechanisms** (separate start positions).

**Tune: V2 Shooter Data.** Drive to a spot, measure the distance with a tape measure,
spin up (Right bumper), feed a ball (hold Square), and adjust the speed and hood
until it scores. Then press **Cross** to save the point. It prints lines to paste
into `ShotTables` and also saves them on the robot in `/sdcard/FIRST/v2_shot_points.txt`.

**Tune: V2 LEDs.** Dpad left/right steps through every LED colour/state, and Dpad
up/down changes brightness. Square runs a 1-minute loop-speed test.

**Tune: V2 Camera.** For the ThriftyCam floor camera (finds yellow POLLEN by
brightness). Press **Init only** and watch the Camera Stream on the Driver Hub. This
is the **only** program that turns the camera picture on. Don't open the camera
stream in a match.

**Tune: V2 Drift Logger.** Moves nothing. Leave the robot **completely still** where
the Limelight can see a tag, for several minutes. It measures how much the odometry
drifts and how noisy the camera is.

**Tune: V2 Field Centric.** Only for comparing. Our match code stays
**robot-centric**. Cross switches field ↔ robot mode, and Triangle zeroes the heading.

---

## Heads up

- **Old file names on screen:** Mechanism Test, Turret and Wedge still print "paste
  into `robot/IntakeHardware.java`", "`robot/ShooterHardware.java`",
  "`robot/TurretHardware.java`" or "`robot/Wedge.java`". Those files were merged:
  paste into `robot/Intake.java`, `robot/Shooter.java` or `robot/TurretSystem.java`.
  The constant names are the same.
- `V2TurretTuning` copies the turret's wiring from `TurretSystem.java`. If someone
  changes the turret's `init()`, update the tuning tool too.
