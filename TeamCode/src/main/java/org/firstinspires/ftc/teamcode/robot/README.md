# robot/ — the robot's body parts

> **Plain-English guide.** Every constant, status and rule is in
> [DETAILS.md](DETAILS.md). Read this page first.

**Nothing here has run on the real V2 robot yet.** The robot isn't built. The code
compiles and the math is tested on a laptop, but that's all.

---

## What is this folder?

Each file here is **one part of the robot**: the wheels, the intake, the shooter and
so on. The code in these files talks to the motors, servos and sensors.

Most files have **two halves**:

| Half | Search the file for | What it is |
|---|---|---|
| The "brain" | `SECTION: PURE LOGIC, NO HARDWARE` | Math and decisions ("should the gate open now?"). No motors here, so it can be tested on a laptop. |
| The "muscles" | `SECTION: HARDWARE` | The code that actually sends power to motors and reads sensors. |

---

## How a ball moves through the robot

This is the whole idea of the robot in 6 steps:

1. **Intake** spins and pulls a ball in. The **entry sensor** sees it and the count goes up by 1.
2. The **transfer** motor pushes balls up toward the shooter. The **gate** (a servo) blocks
   them at the top, so they wait there.
3. The robot holds **at most 4 balls** (game rule G407). At 4, the intake stops by itself.
4. The driver switches to **SHOOT**. The **flywheel** spins up, the **turret** turns to aim
   at the target (the HIVE CELL), and the **hood** tilts for the distance.
5. When the flywheel is at full speed (**READY**) and the driver presses fire, the gate
   opens and the transfer goes full power. The balls fly out. **Exit sensors** count each
   one leaving (count goes down by 1).
6. When the robot is empty, it switches back to **INTAKE** by itself.

---

## The files

| File | Robot part | In plain words |
|---|---|---|
| `Drivetrain.java` | 4 drive wheels | Drives the robot around. **Protected file: ask before editing.** |
| `Pinpoint.java` | Odometry computer | Knows where the robot is on the field. **Protected file.** |
| `Intake.java` | Intake, transfer, gate, ball sensors, flower wedge | Everything a ball touches before the shooter, plus the wedge. **Partly protected** (see below). |
| `Shooter.java` | Flywheel (2 motors) + hood servo | Throws the balls. |
| `TurretSystem.java` | Turret (2 servos + angle sensor) | Turns the shooter to aim. |
| `Leds.java` | Status LED strip (goBILDA Prism) | Shows the driver what the robot is doing, using colours. |
| `Turret.java` | **OLD robot's turret** | **Don't use it on V2.** It's only kept because `Vision/Limelight.java` needs it to compile. |

---

## Each part, explained

### Drivetrain (`Drivetrain.java`)
- **What it does:** drives the robot. It's **robot-centric**: pushing the stick forward
  always means "go where the robot's front is pointing", not "go up the field".
- **Hardware names:** `fl`, `bl`, `fr`, `br` (front-left, back-left, front-right, back-right motors).
- **How code uses it:** `Drivetrain.getInstance().drive(forward, strafe, turn)` every loop.
- **Not checked yet:** the motor directions come from the old robot. If the robot
  drives the wrong way, use **Tune: V2 Drive Test** to find out which wheel is wrong.

### Pinpoint (`Pinpoint.java`)
- **What it does:** tracks where the robot is using two small "dead wheels" plus a gyro.
  It gives **X and Y in inches** and the **heading in degrees** (−180 to 180).
- **Hardware name:** `pinpoint`.
- **Important:** when an OpMode starts, Pinpoint resets to 0, 0, 0. **Keep the robot
  still when you press Init.**
- **Not checked yet:** the wheel offsets and directions come from the old robot.
  Use **Tune: V2 Pinpoint Check**.

### Intake (`Intake.java`)
This one file holds 5 parts:

| Part | Hardware name | What it does |
|---|---|---|
| Intake motor | `intake` | Spins to pull balls in (or backwards to spit them out). This is the old robot's code, unchanged. **Protected.** |
| Transfer motor (`TransferMotor`) | `transfer` | Pushes balls up to the gate. It has two speeds: **LOW** while the gate is closed (so the gate isn't crushed) and **FULL** while firing. |
| Gate (`Gate`) | `gate` | A servo that holds the balls back until you fire. |
| Ball sensors (`BallSensors`) | `entryBeam`, `exitSensor1` to `exitSensor4` | Count the balls. The entry sensor counts balls coming **in**, and the exit sensors count balls going **out**. You can fit 1 to 4 exit sensors. |
| Flower wedge (`Wedge`) | `wedgeLeft`, `wedgeRight` | Two servos that move together like mirror images. A button flips the wedge **UP** or **DOWN**. |

**Safety rule built into the code (the "interlock"):** the transfer can only go to
FULL power when the gate is being opened in that same moment. That way the
transfer never shoves balls into a closed gate at full power.

**The "brain" part** (`Intake.IntakeLogic`) decides every loop: should the intake
run? How many balls do we have? Should the gate open? The main class is
`IntakeTransferController`, and `BallCounter` does the counting.

### Shooter (`Shooter.java`)
| Part | Hardware name | What it does |
|---|---|---|
| Flywheel (`Flywheel`) | `shoot1`, `shoot2` | Two motors that spin a wheel to throw balls. Both have encoders, so the code can measure the speed. |
| Hood (`Hood`) | `hood` | A servo that tilts to change how high or far the ball goes. |

- **How speed works:** the robot works out how far away the target is. It then looks
  up the right flywheel speed and hood angle in a **table** (`ShotTables`). You fill the
  table by test-shooting with **Tune: V2 Shooter Data**. **The table is empty right now.**
- **READY** means the flywheel is at the right speed and steady. The code won't feed
  balls until it's READY, and the controller rumbles once when it gets there.
- **Safety:** if the two encoders disagree, the wheel spins too fast, or the encoders
  read nothing, the flywheel cuts its power.
- ⚠️ **Never drive the hood into its hard stop.** The code can't feel the stop.
  `MIN_POS` and `MAX_POS` are its only protection.

### Turret (`TurretSystem.java`)
- **What it does:** turns the shooter left and right to aim at the target.
- **Hardware names:** `turretServoA`, `turretServoB` (2 Axon servos in continuous-spin
  mode) and `turretAbsEncoder` (the angle sensor).
- **Angles:** 0° = facing the robot's front. Turning left (counter-clockwise, seen from
  above) makes the angle go **up**.
- **Homing:** the code doesn't know where the turret is until you tell it. Before
  Init, turn the turret by hand to face forward, then **hold Cross during Init**.
- **Safety guard:** if the turret moves the wrong way, keeps getting further from its
  target, or doesn't move when pushed, power goes to 0 and stays off until you restart
  the OpMode and home again.
- ⚠️ Servos at power 0 **don't hold position**. The turret can be pushed by hand.

### Status LEDs (`Leds.java`)
- **Hardware name:** `prism` (goBILDA Prism LED driver, 24 LEDs). It's **optional**:
  if it's missing, the robot works exactly the same.
- **What the colours mean** (the higher a row is, the more it matters):

| Colour | Means |
|---|---|
| 🟠 Orange, slow blink | **FAULT**: the turret guard tripped, or the flywheel has a speed or encoder problem, or the entry sensor is stuck |
| ⚪ White | Fire override button held |
| 🟢 Green | Flywheel READY: you can shoot |
| 🟡 Yellow | SHOOT mode, flywheel still spinning up |
| 🟣 Purple | Full: 4 balls |
| 🔵 Cyan, partly lit | INTAKE mode with 1 to 3 balls (more LEDs lit = more balls) |
| Alliance colour, slow blink | A part is missing from the robot configuration |
| Alliance colour, steady | Idle (no balls, INTAKE mode) |

---

## "Why doesn't anything move?!"

That's on purpose. Every value nobody has measured yet is set to **NaN** ("not a
number", which here means "not measured yet"). The code **refuses to move a part**
until its numbers are filled in. Today:

| Part | Why it won't move yet |
|---|---|
| Turret | Limits, gains and safety-guard numbers aren't set |
| Transfer | Its powers aren't set |
| Gate | It closes on Start, but its open position isn't set, so **firing is blocked** |
| Flywheel | Speed table is empty, and its safety numbers aren't set |
| Hood | Its min and max positions aren't set |
| Intake motor | **This one works**: it runs while you hold a trigger |

**Wedge: positions set.** UP / DOWN were measured on the robot 12/20 (raw servo values, both servos FORWARD):
`wedgeLeft` UP 0.200, DOWN 0.700; `wedgeRight` UP 0.600, DOWN 0.100. UP = stowed (inside the
starting size), DOWN = deployed. `RIGHT_DIRECTION` is REVERSE, so `RIGHT_UP` / `RIGHT_DOWN` hold
1 − raw (0.400 / 0.900); `WedgeTest` checks the servos receive the measured raw values.
**A servo or horn change means they must be re-measured.** Still nothing is sent before Start.

Each tuning OpMode in [`tuning/`](../tuning/README.md) measures some of these numbers.

---

## Words you'll see

| Word | Meaning |
|---|---|
| **UNVERIFIED** | A guess or placeholder. Nobody has checked it on the real robot. |
| **NaN** | "Not measured yet". The code treats it as "do nothing". |
| **INSTANCE / getInstance()** | There's only one of each part, and this is how you get it, for example `Intake.INSTANCE`. |
| **init** | Runs once when you press Init. **Nothing is allowed to move here** (rule G403). |
| **loop** | Runs over and over after you press Start. |
| **tps** | Ticks per second: how fast a motor's encoder is turning. |
| **Homed** | The turret knows where it's pointing. |
| **Interlock** | A safety rule that stops two things happening in a bad combination. |

---

## Heads up

- **Protected files** (ask the team lead before editing): `Drivetrain.java`,
  `Pinpoint.java`, and the original intake-motor code at the top of `Intake.java`.
- **Old file names on tuning screens:** some tuning OpModes still print "Paste into
  `robot/IntakeHardware.java`", "`robot/ShooterHardware.java`", "`robot/TurretHardware.java`"
  or "`robot/Wedge.java`". Those files were merged. Paste into `Intake.java`,
  `Shooter.java` or `TurretSystem.java` instead. The constant names are the same.
- Every part is optional in TeleOp. If one is missing from the configuration, the
  screen says "not configured" and you can still drive.
