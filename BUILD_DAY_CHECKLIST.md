# Build-day checklist (V2 robot)

Generated from the code on branch `v2-teleop-docs` (Stage I, 2026-11-06); updated for the
Stage J bring-up tools, the review run (2026-11-14), the resume run's Fixes 1-3
(2026-11-20) and review Run 4 (2026-11-21: flywheel spin-up check and mismatch hold, turret
settle deadband, ball count in SHOOT; see `REVIEW_REPORT.md`). **Nothing in this repo has run on the V2 robot.** Every value below is a placeholder until it is
checked off on the real robot.

How to read this document:

| Label | Meaning |
|---|---|
| **Repo fact** | Checked against the source code in this repo. |
| **Rule text** | Quoted from the 2026-2027 Competition Manual, **Version TU08** (Section 12), with the page number. |
| **Team interpretation** | The team's reading. **Not an official ruling.** |
| **Open question** | Not settled; ask the event FTA or the official Q&A. |
| **Future wiring** | Not built yet. Needs code in a later stage. |

**Bring-up tools (Stage J, all TUNING ONLY, NOT verified on hardware):** **Tune: V2 Config Check**
(Phase 0), **Tune: V2 Pinpoint Check** (A.1), **Tune: V2 Mechanism Test** (A.4 flywheel
step 1; B.2-B.4, C.2, C.3), **Tune: V2 Drive Test** (B.1). They bypass the robot wrappers;
see `tuning/DETAILS.md`.

Rules for using it:
- Do the phases **in order**: 0 (config) → A (no movement) → B (low-power motion) → C (tuning).
- "No tool yet" means the repo has no OpMode or written procedure for that item. Don't make one up on the day.
- `robot/Drivetrain.java`, `robot/Pinpoint.java`, `robot/Intake.java` and `Vision/Limelight.java` are **protected** (CLAUDE.md): ask before editing them.
- When a value is measured, change it in the file named, update that folder's README, and tick the box here.

---

## Phase 0: Control Hub configuration

### 0.1 Configuration names (exactly as in the code)

**Repo fact:** the code looks up **24 configuration names** (ball-count rework: the 4 REV
Color Sensor V3 names are gone; `entryBeam`, `exitSensor1..4`, `prism` and `Webcam 1` are in;
12/2026: the turret has 2 Axon servos, so `turretServoC` is gone):
8 motors, 6 servos, 2 I2C devices, 5 digital devices, 1 analog input, 1 Limelight and
1 webcam. **Tune: V2 Config Check** lists all 24. The last two columns are for build day. They are
deliberately empty: **no hub, port or bus is assigned in the code, and nothing has been
wired or verified.**

| # | Name | Device type in code | Code location | Hub/port (assign when wired) | Wired and verified |
|---|---|---|---|---|---|
| 1 | `fl` | DcMotorEx | `robot/Drivetrain.java` (string in `init`) | | [ ] |
| 2 | `bl` | DcMotorEx | `robot/Drivetrain.java` | | [ ] |
| 3 | `fr` | DcMotorEx | `robot/Drivetrain.java` | | [ ] |
| 4 | `br` | DcMotorEx | `robot/Drivetrain.java` | | [ ] |
| 5 | `intake` | DcMotor | `robot/Intake.java` (string in `init`) | | [ ] |
| 6 | `transfer` | DcMotor | `robot/Intake.java` `TransferMotor.NAME` | | [ ] |
| 7 | `shoot1` | DcMotorEx | `robot/Shooter.java` `Flywheel.MOTOR1_NAME` | | [ ] |
| 8 | `shoot2` | DcMotorEx | `robot/Shooter.java` `Flywheel.MOTOR2_NAME` | | [ ] |
| 9 | `turretServoA` | CRServo | `robot/TurretSystem.java` `TurretServos.SERVO_NAMES[0]` | | [ ] |
| 10 | `turretServoB` | CRServo | `TurretServos.SERVO_NAMES[1]` | | [ ] |
| 11 | `gate` | Servo | `robot/Intake.java` `Gate.NAME` | | [ ] |
| 12 | `hood` | Servo | `robot/Shooter.java` `Hood.NAME` | | [ ] |
| 13 | `wedgeLeft` | Servo | `robot/Intake.java` `LEFT_NAME` | | [ ] |
| 14 | `wedgeRight` | Servo | `robot/Intake.java` `RIGHT_NAME` | | [ ] |
| 15 | `pinpoint` | GoBildaPinpointDriver (I2C) | `robot/Pinpoint.java` (string in `init`) | | [ ] |
| 16 | `entryBeam` | Digital Device (DigitalChannel) | `robot/Intake.java` `BallSensors.ENTRY_NAME` (Pololu 5 cm, pin low = detected) | | [ ] |
| 17 | `exitSensor1` | Digital Device (DigitalChannel) | `BallSensors.EXIT_NAMES[0]` (Brushland Pin 0 channel) | | [ ] |
| 18 | `exitSensor2` | Digital Device (DigitalChannel) | `BallSensors.EXIT_NAMES[1]` (only if fitted) | | [ ] |
| 19 | `exitSensor3` | Digital Device (DigitalChannel) | `BallSensors.EXIT_NAMES[2]` (only if fitted) | | [ ] |
| 20 | `exitSensor4` | Digital Device (DigitalChannel) | `BallSensors.EXIT_NAMES[3]` (only if fitted) | | [ ] |
| 21 | `turretAbsEncoder` | AnalogInput | `robot/TurretSystem.java` `TurretServos.ENCODER_NAME` | | [ ] |
| 22 | `limelight` | Limelight3A | `Vision/Limelight.java` (string in `initialize`) | | [ ] |
| 23 | `prism` | goBILDA Prism RGB LED Driver (I2C) | `robot/Leds.java` `NAME` (optional) | | [ ] |
| 24 | `Webcam 1` | Webcam (USB) | `Vision/Vision.java` `WEBCAM_NAME` (only if fitted) | | [ ] |

**Counts (repo fact):**
- Motors **8**: `fl`, `bl`, `fr`, `br`, `intake`, `transfer`, `shoot1`, `shoot2`.
- Servos **6**: 2 turret servos (Axon, continuous-rotation mode, configured as CRServo), plus
  `gate`, `hood`, `wedgeLeft` and `wedgeRight`.
- I2C devices **2**: `pinpoint` and `prism`. (The 4 REV color sensors were removed in the
  ball-count rework. During the **one-time** Brushland setup each exit sensor is temporarily
  on an I2C port as "REV Color Sensor V3", address 0x52; see A.2.)
- Digital devices **5**: `entryBeam` and `exitSensor1..4` (1 to 4 exit sensors fitted; a
  missing `exitSensorN` is skipped). Each REV digital port has **two channels**.
- Analog inputs **1**: `turretAbsEncoder`.
- Limelight **1**: `limelight` (a Limelight3A, so not I2C or analog). The repo does not
  document how it connects.

**Capacity note.** The team supplied this note. The repo has no hub inventory, so it can't
be checked here.

| Item | Team note | What the repo shows |
|---|---|---|
| 8 motors | At the R503 limit (§1.3). | Repo fact: 8 motor names. |
| ~~7 servos~~ 6 servos | (Team note, written for 7 servos: "exceeds the Servo Hub's 6 available ports".) | Repo fact since 12/2026: **6 servo names** (turret 2, gate, hood, wedgeLeft, wedgeRight), which matches the 6 ports quoted in the team note. Whether a second servo source is still needed is the team's call; the servo ports on each hub are not in the repo. |
| ~~5 I2C devices~~ | (Team note, written for the 4 REV color sensors.) | **Superseded by the ball-count rework:** the color sensors are gone; only `pinpoint` and `prism` stay on I2C at runtime. The ball sensors now use **digital** ports: up to 5 sensors; the entry beam uses one channel, each Brushland uses one port (its 2 channels = Pin 0 / Pin 1). Count the free digital ports when wiring. |
| 1 analog input | 1 analog port. | Repo fact: 1 analog name. |

**Status LEDs (#23 above):** `prism`, device type
**goBILDA® Prism RGB LED Driver** (I2C, address 0x38), `robot/Leds.java` `NAME`,
**UNVERIFIED**. **Tune: V2 Config Check** lists it (lookup only, nothing sent);
**Tune: V2 LEDs** shows `not configured (prism)` if it is missing. Optional: V2 TeleOp runs
exactly as before without it.

**Wiring (Prism), team instructions + goBILDA product page; not verified:**
- Power: **XT30** from the power distribution board (the driver takes 6-30 V and powers the LEDs itself).
- Control: **I2C only** (4-pin JST PH, I2C cable to a hub I2C port). **Never PWM.** goBILDA
  warns: if PWM is ever used, never connect the driver's power lead to a hub servo port (hub damage).
- **Avoid Control Hub I2C port 0 if the docs confirm it.** Not confirmed: goBILDA's product page,
  the vendor repo and our search didn't say. Check the user guide (goBILDA SKU 3118-2855-0001,
  `https://www.gobilda.com/content/user_manuals/3118-2855-0001_user-guide.pdf`). The vendor
  driver sets **its bus to 400 kHz**, which applies to every device on that bus.
- Strips: 4 × 6 LEDs = 24 (UNVERIFIED), chained.
- **Test on blocks first**, with **Tune: V2 LEDs**.

**ThriftyCam (#24 above):** `Webcam 1` (Webcam, USB),
`Vision/Vision.java` `WEBCAM_NAME`, **UNVERIFIED**. **Tune: V2 Config Check** lists it
(lookup only, no camera stream). Check the picture with **Tune: V2 Camera** (A.6):
`NOT_CONFIGURED` = missing or misspelled. Only needed if the ThriftyCam is on the robot.

**Do NOT create these names.** They belong to the legacy `robot/Turret.java`, which no
OpMode initializes: `turret` (DcMotor) and `turretEncoder` (AnalogInput). It also uses
`shoot1`, `shoot2` and `hood`, the same names as the V2 shooter (see Appendix C).

- [ ] All 24 names created on the Control Hub with the device types above (only the fitted
      `exitSensorN`; `prism` / `Webcam 1` only if fitted).
- [ ] **Tune: V2 Config Check** shows every name FOUND (no MISSING / WRONG TYPE), with no actuator commands.
- [ ] Hub/port column filled in from the real wiring.
- [ ] If the ThriftyCam is fitted: `Webcam 1` created and **Tune: V2 Camera** shows `STREAMING` (A.6).
- [ ] If the Prism is fitted: `prism` (goBILDA Prism RGB LED Driver) created on an I2C port; Tune: V2 LEDs shows `READY` (A.7).
- [ ] Robot Controller named `6183-RC` and Driver Station `6183-DS` (rule text, R705, TU08 p. 141).

---

## 1. Match-rule checks

### 1.1 G403: no powered movement in INIT (see Phase A, A.0)
Source: CLAUDE.md ("No powered movement in TeleOp init or init_loop (G403). Servo commands
start on Start."). The G403 text itself was not quoted here (it isn't in Section 12).

### 1.2 R704: networks, laptops and Dashboard

**Rule text (TU08, Section 12, p. 141), verbatim:**

> **R704** \*Use networks and bandwidth as directed. Teams and ROBOTS must use Wi-Fi
> networks and bandwidth in a way that enables fair play and does not interfere with other
> teams or ARENA operations. Teams must abide by the following guidelines:
>
> C. Ensure all programming laptops and other devices (other than the DRIVER STATION
> device) are disconnected from the ROBOT CONTROLLER Wi-Fi network during MATCH play.
>
> D. Software with access to the ROBOT CONTROLLER Wi-Fi network must limit the amount of
> data being streamed (i.e., continuous transmission of data) over Wi-Fi. Software may only
> stream robot control data, debugging data, and telemetry to and from the ROBOT using the
> FTC Driver Station Application. Additional logging/streaming services, such as those
> hosted by third party plugins and tools such as FTC Dashboard, FTControl Panels, and
> others are prohibited. No continuous video stream is allowed.

(R704.A, B and E are about other wireless communication, network interference and
event-assigned channels.)

**What this means for us:**
- **R704.C:** no programming laptop (so no Dashboard browser) may be on the robot Wi-Fi
  during a match. Only the Driver Station.
- **R704.D:** match data may only go through the FTC Driver Station app. FTC Dashboard is
  named as a prohibited logging/streaming service. No continuous video stream.
- **Open question:** **it is not confirmed whether just having the FTC Dashboard
  library/dependency in the competition code is a violation**, even when no laptop is
  connected and nothing is sent. Also unchecked: whether Dashboard 0.6.0 starts its own
  server when the Robot Controller app starts, whatever OpMode runs. The repo can't show
  that (it is library behavior).
- **Team interpretation (NOT an official ruling):** Dashboard may stay in the code for pit
  tuning, but must not be used during matches. This document does **not** recommend
  removing `@Config` from the competition classes.

**Question for the event FTA / official Q&A** (ask before the first event):

> "Does the presence of the FTC Dashboard library in the competition robot code constitute a
> violation of R704.C or R704.D if no laptop is connected and no Dashboard telemetry,
> packets, or camera streams are transmitted during a match?"

- [ ] Question asked; answer and date recorded here: ______________________

**Camera streams (ThriftyCam, repo fact + SDK finding):** `ThriftyCam.Settings.liveView`
defaults to **false**; only the TUNING ONLY **Tune: V2 Camera** turns it on. In SDK 12.0.0
(EasyOpenCV 1.7.3), every webcam portal registers itself as the **Driver Station Camera
Stream** source whatever `enableLiveView` says (checked in the library bytecode).
`enableLiveView` only controls the Robot Controller screen preview. The DS Camera Stream is
a user-requested preview that works only in INIT. **Team interpretation (not a ruling):**
don't open it during a match (R704.D "No continuous video stream").

#### Dashboard / `@Config` audit (repo fact)

The dependency is in `build.dependencies.gradle` line 22:
`implementation('com.acmerobotics.dashboard:dashboard:0.6.0')`.

Every class that has `@Config` or a Dashboard import:

| Class | Dashboard usage in the class | Used by which OpModes | Classification |
|---|---|---|---|
| `robot/Drivetrain` | Imports `com.acmerobotics.dashboard.config.Config` and is annotated `@Config`. **It has no public static non-final fields, so nothing is exposed to edit.** No telemetry or packets. | `V2TeleOp`, `V2ShooterDataCollection` | **Competition-used** |
| `robot/Pinpoint` | Same: `@Config` import and annotation only. **No public static non-final fields.** No telemetry or packets. | `V2TeleOp`, `V2ShooterDataCollection` | **Competition-used** |
| `tuning/V2BallSensorTuning` | `FtcDashboard` + `MultipleTelemetry` (sends Dashboard telemetry). No `@Config`. | itself | Tuning-only |
| `tuning/V2ShooterDataCollection` | `@Config`, `FtcDashboard`, `MultipleTelemetry` | itself | Tuning-only |
| `tuning/V2TurretTuning` | `@Config`, `FtcDashboard`, `MultipleTelemetry` | itself | Tuning-only |
| `tuning/V2WedgeTuning` | `@Config`, `FtcDashboard`, `MultipleTelemetry` | itself | Tuning-only |
| `tuning/V2PinpointCheck`, `V2DriveTest`, `V2MechanismTest` (Stage J) | `@Config`, `FtcDashboard`, `MultipleTelemetry` | themselves | Tuning-only |
| `tuning/V2DriftLogger` (review run) | `FtcDashboard` + `MultipleTelemetry`. No `@Config`. | itself | Tuning-only |
| `tuning/V2CameraTuning` (ThriftyCam run) | `FtcDashboard` + `MultipleTelemetry`, and `@Config("V2 Camera Tuning")` on the nested class `CameraTune` (11 fields). No `startCameraStream`. | itself | Tuning-only |
| `robot/Turret` (legacy) | `@Config`, 12 public static fields exposed | **no OpMode** | Unused / legacy |
| `Vision/Limelight` | `@Config`, 4 public static fields exposed (camera geometry) | **no OpMode** | Unused / legacy |

`Vision.ThriftyCam` has **no** Dashboard code (unit test `ThriftyCamSourceTest`).

**Search for Dashboard data actually being sent (repo fact).** The whole TeamCode tree was
searched for `FtcDashboard`, `TelemetryPacket`, `sendTelemetryPacket`, `startCameraStream`,
`MultipleTelemetry`, `getTelemetry()` and `acmerobotics`:
- `FtcDashboard.getInstance().getTelemetry()` wrapped in `MultipleTelemetry` appears **only**
  in tuning OpModes (one line each, in `init()`): the 4 above plus the Stage J bring-up tools
  `V2PinpointCheck`, `V2DriveTest` and `V2MechanismTest`, plus `V2DriftLogger`. `V2ConfigCheck` uses no Dashboard.
- `TelemetryPacket`, `sendTelemetryPacket` and `startCameraStream`: **no matches anywhere.**
- **`teleop/V2TeleOp` has no Dashboard import and no Dashboard call.** It uses only the
  plain Driver Station `telemetry`. None of the classes it uses sends Dashboard data.
  Drivetrain and Pinpoint only carry the `@Config` annotation, and neither exposes a field.
- So: **Dashboard configuration support** (the `@Config` annotation on Drivetrain and
  Pinpoint) is present in competition code. **Actively sending Dashboard data** happens only
  in the TUNING ONLY OpModes.

### 1.3 R503: 8 motors and 8 servos

**Rule text (TU08, Section 12, p. 134):**

> **R503** \*ROBOTS are limited to a total of 8 motors and 8 servos. A ROBOT may not have
> more than 8 motors and 8 servos from the allowable actuator lists per R501 and R502 for
> all MECHANISMS used in all configurations.

- Repo fact: **8 of 8 motors (at the limit)** and **6 of 8 servos** (turret 2, gate, hood,
  wedgeLeft, wedgeRight). Adding any motor needs
  one removed first. If the legacy `Turret` were initialized, it would add a 9th motor
  (`turret`).
- [ ] Physical count on the robot matches: 8 motors, 6 servos.

### 1.4 G407: at most 4 scoring elements controlled
Source: CLAUDE.md ("A robot may control at most 4 scoring elements (G407)"). The G407 text
itself was not quoted here.
- Repo fact: `Intake.IntakeLogic.BallCounter.MAX_BALLS = 4` (ball-count rework; the count is
  clamped to 0..4). At count 4, the controller
  status is `FULL` and manual intake is ignored (in INTAKE only: in SHOOT the entry beam
  counts too, but manual intake is not stopped at 4). The count depends on the entry beam
  and exit sensor times (A.2), so **it is unverified until the sensors are tuned**. While the
  entry beam is missing or its times are NaN the count is **unavailable** (intake manual only). See Appendix B
  for the AUTO → TeleOp count.
- [ ] Checked on the robot: the intake stops at 4 balls.

### 1.5 R702: Limelight legality (rule text, TU08 p. 140)
Table 12-9 lists the **Limelight Vision Limelight 3A (`LL_3A`)** as a supported
programmable vision coprocessor. Example 6 names the **Limelight 3G** as prohibited. The
code uses `Limelight3A`.
- [ ] The camera on the robot is a Limelight 3A (not a 3G).

**ThriftyCam (R707 / R708, rule text NOT quoted here; from the team's notes):** UVC
webcams may only use the UVC stream. `Vision.ThriftyCam` uses only the SDK's UVC
webcam path (`WebcamName` + `VisionPortal`).
- [ ] R707 / R708 wording checked in the manual, and the ThriftyCam is allowed.

### 1.5b Status LEDs (Prism): R202.J and R402.E (rule text NOT quoted here; from the team's notes)
- **R202.J:** LEDs must never flash faster than 5 Hz. Repo fact: the only blink is
  `LedStatus.SLOW_BLINK_HZ` = 1 Hz, run on the Prism itself, and the rate limit
  (`MIN_UPDATE_SEC` = 0.25 s) keeps any change pattern at or below 2 Hz (unit-tested).
- No tag-like patterns: only solid fills and a slow blink.
- **R402.E:** the LEDs are **never the alliance sign**. Idle shows the alliance colour as a
  hint only; the robot still needs its real alliance marker.
- [ ] Prism **boot artboard** checked (it plays at power-up, before any OpMode): no fast flashing.
- [ ] Rule wording checked in the manual.

### 1.6 Pre-match checklist (every match)
- [ ] **Laptop and Dashboard disconnected before every match.**
- [ ] Driver Station runs **V2 TeleOp** (not a `Tune:` OpMode).
- [ ] Driver Station **Camera Stream** not open (R704.D).
- [ ] INIT pressed with the robot still: nothing twitches (A.0). Turret homed if needed (hold Cross in init).
- [ ] Robot starts inside the size limit, with the wedge UP (stowed; UP position measured on the robot 12/20, see Wedge group).

---

## Phase A: no movement (sensors, encoders, init safety)

### A.0 INIT safety (G403) — do this first, for every OpMode

**Requirement:** pressing INIT (and the time in init_loop) **must not make any actuator
twitch or move** (G403).

**Repo fact: what each init sends.**
- **`setPower(0)` is sent in init by:**
  - `robot/Intake.init` (`intakeMotor.setPower(0)`)
  - `Intake.IntakeHardware.TransferMotor.init` (`m.setPower(0)`)
  - `Shooter.ShooterHardware.Flywheel.init` (`a.setPower(0)` and `b.setPower(0)`)

  These are called from `V2TeleOp` and `V2ShooterDataCollection`.
- **Directions and zero-power behavior only (no power):**
  - `Drivetrain.init`: directions and BRAKE
  - `TurretServos.init` and `V2TurretTuning.init`: CRServo directions
  - `Flywheel`: FLOAT
  - `Wedge.init`: servo directions
- **No position sent:** `Gate.init`, `Hood.init`, `Wedge.init`.
- **Other:** `Pinpoint.init` calls `resetPosAndIMU()`, so the robot must be still. `V2TeleOp`
  init_loop only reads (turret `observe`/`home`, ball sensors, flywheel speeds, Pinpoint).

**What this means (nothing changed in code):**
- A power-0 command to a stopped motor is intended to cause no motion, but **this has not
  been checked on hardware**. Watch the intake, transfer and both flywheel motors at INIT.
- Not checkable from the repo: whether a hub sends any servo signal before the first
  command, and whether a CRServo at power 0 holds still (a servo whose neutral is off can
  creep; see `tuning/DETAILS.md`, V2TurretTuning safety rule 10). **Check on the robot.**
- If anything twitches, stop and fix it before any other test. Changing Java needs its own
  approved stage.

- [ ] Robot on blocks. INIT **V2 TeleOp**: no motor or servo moves or twitches. Wait 10 s in init_loop.
- [ ] Same for **Tune: V2 Shooter Data**, **Tune: V2 Turret**, **Tune: V2 Wedge**, **Tune: V2 Ball Sensors**,
      **Tune: V2 Exit Sensor Setup** (writes to a sensor only on Cross), **Tune: V2 Config Check**, **Tune: V2 Pinpoint Check**, **Tune: V2 Drive Test**, **Tune: V2 Drift Logger**, **Tune: V2 Mechanism Test**
      (the last one's init sends only `Flywheel.init()`'s power 0, as every OpMode).
- [ ] Pressing Start in V2 TeleOp with no buttons held: nothing moves except as the controls say.
      **Two exceptions by design (review R6, R8):** (1) once the entry-sensor threshold and the
      two counter debounces are set, INTAKE runs the intake at full power (`POWER_ON` = 1.0) and
      the transfer with **no button held** until 4 balls are counted; (2) the 3 turret CRServos get
      power 0 every loop from the first loop, and a servo with an off-center neutral **creeps**.
- [ ] **First Start after setting the ball-sensor thresholds / debounces: on blocks, hand on STOP,
      nothing near the intake** (it starts by itself, R6).
- [ ] At the first Start, watch the turret for **creep at power 0** (R8); trim the servo neutral
      before any turret test (`tuning/DETAILS.md`, Tune: V2 Turret safety rule 10). The turret
      guard doesn't catch creep (only while homed; runaway needs a nonzero power, stall
      needs power >= `STALL_MIN_POWER`).

### A.1 Pinpoint (`robot/Pinpoint.java`, protected)
Config names: `pinpoint`.

| Constant / setting | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `setOffsets(x, y)` | 4.5, −7.125 in (old robot; code TODO: "Actually tune this via pedros autotuning") | Pod offsets from the robot's tracking center | **No tool for the values yet.** `pedro/procedures/PinpointTuner.java` exists, but Pedro is not configured (`pedro/Constants.create()` returns `null`, and `pedro/Tuning` is empty). **Tune: V2 Pinpoint Check** (ROTATE) only shows *that* they are off (x / y drift while turning in place). | Phase 0 |
| `setEncoderResolution` | `goBILDA_4_BAR_POD` | That the V2 pods are this type | No tool (check the part) | — |
| `setEncoderDirections` | FORWARD, REVERSED (old robot) | Pushing the robot forward and left gives +X / +Y as expected | **Tune: V2 Pinpoint Check** (push forward / left / rotate CCW; prints which argument to flip) | Phase 0 |
| `resetPosAndIMU()` in init | runs on every init | The robot must be still at INIT | — | — |

- [ ] Offsets, pod type and directions confirmed. `robot/DETAILS.md` updated.

### A.2 Ball sensors (`robot/Intake.java`, `BallSensors`) — digital, ball-count rework
The four REV Color Sensor V3 are **removed**. Config names: `entryBeam`, `exitSensor1` …
`exitSensor4` (all **Digital Device**; fit 1 to 4 exit sensors).

**Wiring (UNVERIFIED until wired):**
- [ ] **Entry beam**: Pololu Digital Distance Sensor v2, **5 cm** (item 5460) at the intake
      entry. Fixed range: an object within **5 cm** is detected. Output **ACTIVE-LOW: pin
      low = detected**. Configure as a Digital Device named `entryBeam`.
- [ ] **Cable mismatch:** the Pololu sensor has a **JST SH** connector (as given by the team;
      check the part), the REV hub digital port is **JST PH**: make or buy an **adapter cable**.
      Check the sensor's supply voltage against the hub's digital port before powering it.
- [ ] **Exit sensors**: Brushland Labs Color Rangefinder(s) at the top of the magazine.
      **I2C-then-digital, once per sensor:** plug into an **I2C** port, configure there as
      **"REV Color Sensor V3"** named `exitSensorN` (default address **0x52**, one per bus),
      run **Tune: V2 Exit Sensor Setup**, set `PIN0_MAX_DISTANCE_MM` from its live mm
      reading, press **Cross** once (it writes nothing otherwise and prints what it wrote).
      Then **move the cable to a digital port** and configure that port's **Pin 0 channel**
      as a Digital Device named `exitSensorN`. **Holding the sensor's reset button returns
      it to I2C mode.** Docs: https://docs.brushlandlabs.com
- [ ] Pin 0 = ball present (distance below the written threshold). Pin 1 is unused for now.

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| Names / ports | `entryBeam`, `exitSensor1..4` (Digital Device) | All fitted sensors FOUND; entry pin LOW with a hand within 5 cm | **Tune: V2 Config Check**, **Tune: V2 Ball Sensors** | Phase 0 |
| Exit Pin 0 distance (mm) | not set (written to each sensor, not a code constant; `PIN0_MAX_DISTANCE_MM` = NaN) | Ball at the sensor vs empty, mm | **Tune: V2 Exit Sensor Setup** | I2C wiring |
| `EXIT_PIN0_CHANNEL` | `UNVERIFIED` | Which channel (EVEN / ODD) of a digital port carries Pin 0: the configured name must toggle with a ball | **Tune: V2 Ball Sensors** (channel shown per sensor) | exit setup |
| `EXIT_ACTIVE_LOW` | `false` (UNVERIFIED) | Ball at the sensor reads BALL | **Tune: V2 Ball Sensors** | channel |
| `ENTRY_ACTIVE_LOW` | `true` (Pololu: pin low = detected) | Hand in front = BLOCKED | **Tune: V2 Ball Sensors** | names |
| `ENTRY_DEBOUNCE_SEC`, `ENTRY_MIN_CLEAR_SEC` | NaN (count **unavailable**, intake manual only) | One +1 per ball, none for flicker or touching balls | **Tune: V2 Ball Sensors** (Dashboard fields, events) | names |
| `ENTRY_STUCK_SEC` | NaN (no stuck check) | Longer than any normal ball pass | **Tune: V2 Ball Sensors** | entry times |
| `EXIT_DEBOUNCE_SEC`, `EXIT_MERGE_WINDOW_SEC` | NaN (no exit counting) | One −1 per ball leaving; "merged" when two sensors see one ball | **Tune: V2 Ball Sensors** (RB = exit counting on) | exit setup |
| `DRIFT_FIX_SEC` | NaN (off) | Longer than a ball normally sits under an exit sensor while shooting | **Tune: V2 Ball Sensors** | exit times |
| Bulk caching | not enabled in V2 TeleOp | Loop time with all sensors; enabling hub bulk caching (AUTO) would serve the digital reads from one bulk read. A code change outside this rework: decide first | `Loop (ms)` in V2 TeleOp | all above |

- [ ] The intake count goes +1 per ball, −1 per ball reversed out, −1 per ball shot (SHOOT,
      gate open), never above 4 (**G407**).

### A.3 Turret encoder, no power (`robot/TurretSystem.java`: `TurretHardware` and `TurretLogic.TurretControl`)
Config names: `turretAbsEncoder` (and the servos in B.6).

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| Encoder type | **assumed analog** (`AnalogTurretEncoder`) | The V2 encoder really is analog | No tool (check the part). If it isn't, a new `RawAngleSource` is needed (future wiring). | Phase 0 |
| `HOME_ANGLE_DEG` (`TurretEncoderTracker`) | 0.0 (facing robot-forward) | The home pose the team will park in | **Tune: V2 Turret** (hold Cross to home) | encoder type |
| `ENCODER_SIGN` | 1 | Pushing CCW (from above) increases the angle | **Tune: V2 Turret**, HAND mode | home |
| `RATIO` | 6.25 (100T:16T, `DEFAULT_RATIO`) | Measured ratio against a protractor | **Tune: V2 Turret** (ratio check, `protractorDeg`) | sign |
| `MIN_DEG`, `MAX_DEG` | NaN | Limits short of the hard stops (the paste lines take off the margin) | **Tune: V2 Turret**, HAND mode, Dpad ←/→ | ratio, sign |

### A.4 Flywheel encoders, no power (`robot/Shooter.java`, `Flywheel`)
Config names: `shoot1`, `shoot2`. Motor directions and speed are in C.3.
- Tool: **Tune: V2 Mechanism Test**, FLYWHEEL **step 1** (no power, works in init): spin by hand
  the shooting way; both encoders ≥ `MIN_CHECK_TPS` and positive (signed readings, review fix B1) = PASS, otherwise it prints which
  `MOTOR1/2_DIRECTION` to flip. Step 2 (powered) is locked until this passes.
- [ ] Flywheel encoder check PASSED.

### A.5 Limelight (`Vision/Limelight.java`, protected) — NOT wired into any match OpMode
Config names: `limelight`.

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `CAMERA_HEIGHT_IN`, `TAG_HEIGHT_IN`, `CAMERA_TILT_DEG`, `CAMERA_RADIUS_INCHES` | 17.5, 29.5, 12.07, 6.0 (old robot; code comment: "Used for just testing and a KeepSake") | V2 camera mount and BIOBUZZ tag height | No tool yet | V2 vision plan (future wiring) |
| `BLUE_GOAL_ID`, `RED_GOAL_ID`, `GPP/PGP/PPG_PATTERN_ID` | 20, 24, 21, 22, 23 (DECODE) | BIOBUZZ tag IDs, if any | No tool yet | game manual |
| `DETECTOR_PIPELINE`, `FIDUCIAL_PIPELINE` | 9, 0 | Pipelines set up on the camera | No tool yet | camera setup |
- [ ] Camera is a Limelight 3A (R702, §1.5). It's `@Config` but unused (§1.2).
- [ ] Connection: **Tune: V2 Config Check**, Triangle = `start()`, Square = `getStatus()` once (geometry, IDs and pipelines still have no tool).

### A.6 ThriftyCam (`Vision/Vision.java`) — NOT wired into any match OpMode
**Repo fact:** monochrome UVC webcam (OV9281). It finds POLLEN by **brightness** only, so
**only POLLEN can ever be detected**. It can't tell red from blue, so it can't tell our
NECTAR from the opponent's (G408, team note). Production `ThriftyCam.Settings` thresholds
are all NaN (detects nothing). Tool: **Tune: V2 Camera** (camera only, no actuator).

How to run: select **Tune: V2 Camera**, press **INIT only**, then the Driver Station
**three-dot menu → Camera Stream** (tap to refresh). Details in `tuning/DETAILS.md`.

| Setting | Production value | Tuning start (**a tuning starting guess, NOT a measured value**) | Applies |
|---|---|---|---|
| Config name `WEBCAM_NAME` | `Webcam 1` (UNVERIFIED) | | |
| `minBrightness` / `maxBrightness` (Y 0..255) | NaN | 170 / 255 | rebuild (Cross) |
| `minArea` / `maxArea` (px at 640x480) | NaN | 120 / 30000 | live |
| `minCircularity` | NaN | 0.60 | live |
| ROI (px) | NaN = whole frame | NaN | rebuild (Cross) |
| `exposureMs` / `gain` | NaN = auto | NaN | live |
| `sizeA` / `sizeB` (radius = a + b·y) | NaN = no size-by-row filter | NaN, filled by the Triangle fit | live |
| `sizeTolerance` | NaN = no size-by-row filter | NaN: **team chooses** (above the printed largest deviation) | live |
| `persistHits` / `persistFrames` / `persistMaxDistPx` | NaN = persistence off | NaN (no guess given) | live |
| Distance constant `k`, camera height, tilt, intrinsics (`Vision.FloorVision`) | none in the repo | measure on the V2 mount | future wiring |

Steps:
- [ ] `Webcam 1` found: status `STARTING` then `STREAMING` (not `NOT_CONFIGURED`).
- [ ] FPS noted: ______. Control Hub loop time with the camera on noted: ______.
Tuning order (**exposure first**): lower exposure → brightness window → size (area, then
size-by-row) → roundness → ROI → persistence last, only if needed.
- [ ] Manual exposure set and **lowered** until POLLEN isn't saturated: ______ ms (gain ______).
- [ ] POLLEN outlined, red / blue NECTAR **not** outlined (ball not outlined: **lower**
  `MIN_BRIGHTNESS`; red or blue outlined: **raise** it; then Cross).
- [ ] Size-by-row calibration: one POLLEN at **4 or 5 floor positions** (near to far,
  different rows), **Square** at each, then **Triangle**. `sizeA` ______ `sizeB` ______,
  largest deviation ______, **tolerance chosen by the team** ______.
- [ ] Raw vs POLLEN counts and reject reasons checked with NECTAR, walls and lights in view.
- [ ] Persistence (only if flicker remains): N ______ of M ______ frames, distance ______ px.
- [ ] Checked under the venue lighting, with manual exposure if auto exposure drifts.
- [ ] Checked for **infrared** (red NECTAR or lights looking bright) and **glossy
  highlights** (shiny spots on NECTAR, walls or floor passing the window).
- [ ] Values written down here: ______. (No match OpMode uses them yet.)

---

### A.7 Status LEDs (`robot/Leds.java`: `PrismLeds` and `LedStatus`) — optional, in V2 TeleOp
**Repo fact:** goBILDA Prism over I2C; vendor driver in `Prism/` (unchanged, MIT). V2 TeleOp
updates it in init and loop from signals it already has; **missing = no change in behavior**.
Tool: **Tune: V2 LEDs** (LEDs only, no Dashboard).

| Value | Current | Status |
|---|---|---|
| Config name `NAME` | `prism` | UNVERIFIED |
| `LED_COUNT` | 24 (4 × 6) | UNVERIFIED: compare with `getNumberOfLEDs()` in Tune: V2 LEDs |
| `BRIGHTNESS` (cap) | 50 / 100 | UI choice |
| `LedStatus.SLOW_BLINK_HZ`, `MIN_UPDATE_SEC`, `STABLE_SEC` | 1 Hz, 0.25 s, 0.15 s | UI choices |

- [ ] Robot **on blocks**; XT30 power and I2C cable as in Phase 0; port noted: ______.
- [ ] Tune: V2 LEDs: status `READY`, device LEDs ______ (= 24?).
- [ ] Every state checked (Dpad right): colour and fill as in `robot/DETAILS.md` (LedStatus).
- [ ] Brightness chosen: ______ (no glare for drivers).
- [ ] One-minute loop test: mean loop ______ ms, max ______ ms; sends ______, mean ______ ms, max ______ ms.
- [ ] V2 TeleOp with the Prism unplugged: drives as before, telemetry `LEDs: not configured (prism)`.

---

## Phase B: low-power motion (robot on blocks, hand on STOP)

### B.1 Drivetrain (`robot/Drivetrain.java`, protected)
Config names: `fl`, `bl`, `fr`, `br`.

| Constant / setting | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| Directions fl / bl / fr / br | FORWARD / REVERSE / FORWARD / FORWARD (old robot) | Stick forward turns every wheel forward; strafe and turn are correct | **Tune: V2 Drive Test**: SINGLE (each motor alone, verdict by name, prints the direction constant line to set, e.g. `FL_DIR = DcMotor.Direction.REVERSE`), then COMPOSITE (real `drive()`: forward, strafe right, turn CW) | A.0 |
| Zero-power behavior | BRAKE (all 4) | Wanted on V2 | — | — |
| `turnSpeed` | 1 (private; `setTurnSpeed` is not called by any OpMode) | — | — | — |

**First drive test with V2 Drive Only** (`teleop/V2DriveOnly`, group V2; drivetrain only,
sticks scaled by `FIRST_TEST_SCALE = 0.3`). Do this after the Tune: V2 Drive Test checks above.
- [ ] Robot **on blocks**, wheels off the ground, hand on STOP.
- [ ] Select **V2 Drive Only**, press Init. Telemetry shows `drivetrain ready`; no wheel moves (G403).
      If it shows `DRIVETRAIN NOT CONFIGURED`, fix the config names (`fl`, `bl`, `fr`, `br`) first.
- [ ] Press Start, sticks centered: no wheel moves.
- [ ] Left stick forward: all 4 wheels spin forward. Telemetry `Stick drive (y)` is positive.
- [ ] Left stick right: wheels spin in the strafe-right pattern. `Stick strafe (x)` is positive.
- [ ] Right stick right: robot would turn clockwise (seen from above). `Stick turn (rx)` is positive.
- [ ] Press Stop: all wheels stop.
- [ ] On the floor, open space, same checks at 0.3: drives forward, strafes right, turns CW.
- [ ] Only after all of these pass, raise `FIRST_TEST_SCALE` in `V2DriveOnly.java` (and its README).

### B.1b Field-centric comparison (TUNING ONLY, optional; the match drive stays robot-centric)
Tool: **Tune: V2 Field Centric** (`tuning/V2FieldCentricTest`; drivetrain only, scale 0.3, no Dashboard,
not in V2TeleOp). Do it after B.1 and A.1 (Pinpoint) pass.

| Constant | Current value | Measure / confirm |
|---|---|---|
| Heading source | Pinpoint if present, else Control Hub IMU | Telemetry `Heading source` is not `NONE` |
| `IMU_NAME` | `"imu"` (UNVERIFIED; not in Config Check's 24 names) | Only needed without the Pinpoint |
| `IMU_LOGO`, `IMU_USB` | null (unset: IMU not used) | Control Hub mounting on V2 |
| `POWER_SCALE` | 0.3 (UI choice) | — |

- [ ] Keep the robot still during INIT (`Pinpoint.init()` resets its IMU). No wheel moves in INIT (G403).
- [ ] Point the robot at "forward", press **Triangle** (zero heading, an offset only): heading ~0.
- [ ] FIELD mode (the start mode), left stick forward: the robot drives forward.
- [ ] Turn the robot ~90°: heading ~±90 (turning left / CCW should read positive). Push forward:
      the robot must still move toward the **original** forward.
- [ ] **Cross** toggles to ROBOT mode: forward is the robot's own front again.
- [ ] With no heading source, FIELD mode shows `FIELD-CENTRIC REFUSED` and nothing moves.

### B.2 Intake (`robot/Intake.java`, protected, copied from the old robot)
Config names: `intake`.

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `POWER_ON` / `POWER_OFF` / `POWER_REVERSE` | 1.0 / 0.0 / −1.0 (private, old robot) | Full power is safe and the direction pulls balls in | **Tune: V2 Mechanism Test**, INTAKE (capped, held; observation only, the constants are in protected `Intake.java`) | A.0 |
| Motor direction | not set in code (SDK default) | + power pulls balls in | **Tune: V2 Mechanism Test**, INTAKE (right / wrong way verdict) | — |

Quick hand test for B.2, B.3 and B.5 together: **Tune: V2 Lower Mechanisms** (`tuning/V2LowerMechTest`,
DELETABLE, no Dashboard). Hold RB / LB = intake fwd / rev, RT / LT = transfer fwd / rev, at
`POWER_CAP = 0.3` (UNVERIFIED); Dpad up / down steps both wedge servos 0.01 from
`LEFT_START_POS` / `RIGHT_START_POS` (NaN = locked: type the physical position first); Dpad left / right
goes to the saved `Intake.Wedge` UP / DOWN (saved: measured on the robot 12/20).
- [ ] Nothing moves in INIT. Each motor runs only while held and stops on release.
- [ ] A missing device shows `not configured, skipped`; the others still work.

### B.3 Transfer (`robot/Intake.java`, `TransferMotor`)
Config names: `transfer`.

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `DIRECTION` | FORWARD | dir +1 moves balls toward the shooter | **Tune: V2 Mechanism Test**, TRANSFER (prints `DIRECTION`) | — |
| `POWER` | NaN (the transfer sends 0) | FULL power (firing, reverse). Start low | **Tune: V2 Mechanism Test**, TRANSFER (prints `POWER` = the cap you tested) | A.0 |
| `INTAKE_TRANSFER_POWER` (12/2026) | NaN (= transfer stopped while the gate is closed, the old behavior) | LOW power while the gate is closed (INTAKE, SHOOT after a shot): **with 4 balls the closed gate must still hold**; ≤ `POWER` | **Tune: V2 Mechanism Test**, SEQUENCE (Dpad ↑/↓, prints the line) | **gate `OPEN_POS` first** (B.4) |
| `TRANSFER_START_DELAY_SEC` (V2TeleOp) | 0.0 | **Keep 0**: gate open + FULL transfer in the same loop (12/2026) | — | gate |
| `TRANSFER_WAITS_FOR_GATE` (V2TeleOp) | true | Only switches the start delay; the interlock never allows FULL with the gate closed | — | — |

### B.4 Gate (`robot/Intake.java`, `Gate`)
Config names: `gate`.

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `CLOSED_POS` | **0.0** (closed = 0 per team, servos zeroed 12/16) | Confirm the gate is really closed at 0.0 (**it is sent on the first loop after Start**) | **Tune: V2 Mechanism Test**, GATE or SEQUENCE | A.0 |
| `OPEN_POS` | NaN (**gate never opens: firing blocked**) | Open enough for a ball, short of any stop | **Tune: V2 Mechanism Test**, SEQUENCE (Dpad →/←, then LB + ✕ to fire) or GATE | `CLOSED_POS` confirmed |
| `GATE_OPEN_DELAY_SEC` (V2TeleOp) | 0.0 | Delay after entering SHOOT | No tool yet | positions |
| PWM range (gate, hood, wedge) | **not set in code** = SDK default 600–2400 µs | Axon servos normally use 500–2500 µs: decide whether the code should set it (not changed) | — | before any position is recorded |

**Gate / transfer sequence (12/2026, mechanical team: the gate can't hold 4 balls against
two motors).** INTAKE = intake full, transfer LOW, gate closed. SHOOT + fire condition
(Square + flywheel READY, or Cross override) = gate open **and** transfer FULL in the same
loop, intake full; fire ends = gate closed and transfer LOW in the same loop. The transfer
is never above LOW unless the gate is commanded open in that loop (one interlock in
`Intake.IntakeLogic.IntakeTransferController`). **Tune in this order:**
1. [ ] `CLOSED_POS` 0.0 really closes the gate (Mechanism Test GATE or SEQUENCE: hold RB, watch the gate).
2. [ ] Gate `OPEN_POS`: Mechanism Test **SEQUENCE**, `MOTOR_POWER_CAP` low, Dpad → in small steps,
       hold LB + ✕ to fire one ball at a time. Paste `OPEN_POS`.
3. [ ] `INTAKE_TRANSFER_POWER`: SEQUENCE, start at 0, Dpad ↑ in small steps while holding RB with
       4 balls loaded; the closed gate must hold. Paste the value (≤ `POWER`).
4. [ ] In V2TeleOp: SHOOT, Square with READY (or ✕) fires; release closes the gate. Telemetry
       `Fire condition / gate / transfer` matches.

**Whole-robot check without flywheels: Tune: V2 Full Robot Test** (`tuning/V2FullRobotTest`, TUNING
ONLY, no Dashboard, NOT verified on hardware). **Order:** set gate `OPEN_POS` (step 2), tune
`INTAKE_TRANSFER_POWER` (step 3), then run this test. Drive with the sticks (full speed, no
limiter); △ = intake on (stays on); ○ = kill (intake + transfer off, gate closed, IDLE; driving
still works); □ = SHOOT with a fake 2.0 s rev (no flywheels), then press and hold □ in READY = fire
(gate open + transfer FULL through the real controller rule, fire button AND ready); Dpad up =
wedge DOWN (deployed), Dpad down = wedge UP (stowed). Full control list: `tuning/README.md`.
- [ ] Nothing moves in INIT; the gate goes closed on the first loop after Start.
- [ ] Driving still works with any mechanism unplugged, and in every state (IDLE / INTAKE / REVVING / READY / FIRING).
- [ ] □ while REVVING does nothing; firing only once the screen says READY; releasing □ closes the gate.
- [ ] ○ from any state: intake and transfer stop, gate closed, state IDLE.
- [ ] With `OPEN_POS` NaN the screen says `FIRING BLOCKED: set gate open position` and the gate stays closed.

### B.5 Wedge (`robot/Intake.java`)
Config names: `wedgeLeft`, `wedgeRight`.

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `LEFT_DIRECTION`, `RIGHT_DIRECTION` | FORWARD, REVERSE (mirrored) | Both move the wedge the same way for the same logical position (consistent with the 12/20 measurement: both logical +0.500 UP to DOWN) | **Tune: V2 Wedge** (linkage free / one horn off first) | A.0 |
| `LEFT_UP`, `LEFT_DOWN`, `RIGHT_UP`, `RIGHT_DOWN` | **0.200, 0.700, 0.400, 0.900** (logical), measured on the robot 12/20 | Raw servo values measured with both servos FORWARD: left UP 0.200 / DOWN 0.700, right UP 0.600 / DOWN 0.100. RIGHT is REVERSE, so its constants are 1 − raw. **A servo or horn change means re-measuring.** [x] measured 12/20 | **Tune: V2 Lower Mechanisms** or **Tune: V2 Wedge** (set the start position = physical position) | directions |
| Linked servos | treated as LINKED | Mech team confirms linked or independent | — (if independent, the tuning OpMode changes) | — |
| `FIRST_PRESS_STATE` | DOWN (deployed) | The wedge starts raised to fit R102 | No tool (rules / mech check) | — |
| TeleOp button | Dpad right (`wedgeButton()`) | The drivers agree | — | — |

### B.6 Turret motion (`robot/TurretSystem.java`)
Config names: `turretServoA`, `turretServoB` (2 Axon servos in continuous-rotation mode;
`turretServoC` removed 12/2026: the super servos did not arrive).

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `SERVO_DIRECTIONS` | FORWARD × 2 | + power increases the angle; neither servo fights the other (two servos on one gear may need **opposite** directions) | **Tune: V2 Turret** DIR TEST (all servos, then each servo) | A.3 complete, `LIMIT_MARGIN_DEG` set |
| Servo neutral | — | No creep at power 0 | **Tune: V2 Turret** HAND mode (watch the angle) | A.3 |
| JOG check | — | Stops at the safe limits | **Tune: V2 Turret** JOG | direction test passed |

Note (repo fact): `V2TurretTuning` copies the wiring in `TurretServos.init()`. Keep the two the same.

---

## Phase C: tuning

### C.1 Turret gains and geometry (`robot/TurretSystem.java`)

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `KP`, `KD`, `MAX_POWER` | 0.0, 0.0, 0.0 (no output) | Step response without large overshoot | **Tune: V2 Turret** GAINS | B.6 |
| `PIVOT_FORWARD_IN`, `PIVOT_LEFT_IN` | NaN | Turret pivot offset from the Pinpoint tracking point | **No tool yet** (measure) | A.1 |
| `RUNAWAY_OPPOSITE_DEG`, `RUNAWAY_ERROR_GROWTH_DEG` (`TurretServos`, review Fix 3) | NaN (**V2TeleOp turret never moves**) | Runaway guard in the match path: above the largest overshoot seen. Same meaning as the tuning OpMode's values | **Tune: V2 Turret** (the values that worked in JOG / GAINS); copy by hand, no paste line | gains (row above) |
| `STALL_MIN_POWER` (review Fix 3) | NaN (**never moves**) | A power at which the turret **always** moves (use more than the smallest that works) | **Tune: V2 Turret** JOG (observe); no tool computes it | runaway values |
| `STALL_MIN_MOVE_DEG` (review Fix 3) | NaN (**never moves**) | Above the angle noise with the turret still | **Tune: V2 Turret** HAND mode (observe) | `STALL_MIN_POWER` |
| `STALL_SEC` (review Fix 3) | NaN (**never moves**) | Comfortably longer than moving `STALL_MIN_MOVE_DEG` at `STALL_MIN_POWER` (and a loop-time hiccup) | No tool (estimate from JOG) | `STALL_MIN_MOVE_DEG` |
| `SETTLED_DEADBAND_DEG` (review Run 4, **optional**) | NaN (no exemption; the turret **still moves**) | Only if the turret trips `STALE_NO_MOTION` while parked just short of a target: within this many degrees of the target the stall check is suspended. Small, so `KP * SETTLED_DEADBAND_DEG` is close to `STALL_MIN_POWER` (an encoder that freezes inside it isn't caught). A set value must be > 0 | No tool (observe in V2 TeleOp / GAINS) | `STALL_SEC` |

**Order for the turret guard (review Fix 3):** gains first, then the two runaway values, then
`STALL_MIN_POWER` → `STALL_MIN_MOVE_DEG` → `STALL_SEC` (`tuning/DETAILS.md`, V2 Turret step 12),
then, only if needed, `SETTLED_DEADBAND_DEG` (review Run 4; NaN is fine and doesn't block the turret).
While any of the five is NaN, telemetry shows `TURRET GUARD UNSET (...)` and the turret gets
power 0. A trip (`RUNAWAY_*`, `STALE_*`) latches until the OpMode is restarted and re-homed.
- [ ] Guard check on blocks, hand on STOP: turret homed with a target, unplug the encoder:
      `STALE_NO_MOTION` and the servos stop within `STALL_SEC` (with `SETTLED_DEADBAND_DEG` set: target
      well outside the deadband).

### C.2 Hood (`robot/Shooter.java`, `Hood`)
Config names: `hood`.

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `MIN_POS`, `MAX_POS` | NaN (nothing sent) | Limits inside the gear-contact range, never into the stop | **Tune: V2 Mechanism Test**, HOOD (`HOOD_START_POS` first; prints `MIN_POS` / `MAX_POS`). The old `TestHood.java` in `robot/DETAILS.md` is reference only. | A.0 |
| `ShotTables.loadHood` (`Shooter.ShooterLogicV2`) | empty | distance → hood points | **Tune: V2 Shooter Data** | limits, C.3 |

### C.3 Shooter / flywheel (`robot/Shooter.java`, `Flywheel`; `teleop/V2TeleOp.java`)
Config names: `shoot1`, `shoot2`.

**Order (review Fix 2, extended in Run 4):** A.4 hand-spin PASS → Mechanism Test FLYWHEEL step 2
(largest difference seen, and how the speeds rise) → set `MISMATCH_TPS` → set `MISMATCH_HOLD_SEC`
(or leave it NaN: never cut, never READY on a mismatch) → set `MIN_SPINUP_TPS` and
`SPINUP_TIMEOUT_SEC` (**required: while either is NaN the flywheel refuses to run in V2 TeleOp
and in Shooter Data**) → set `maxTps` in Shooter Data (and later `FLYWHEEL_MAX_TPS`) → band and
ready settings → tables. The three Run 4 values are in `robot/Shooter.java`, `Flywheel`.

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `MOTOR1_DIRECTION`, `MOTOR2_DIRECTION` | REVERSE, FORWARD | Both spin the flywheel the same way, with + speed on both encoders | **Tune: V2 Mechanism Test**, FLYWHEEL step 1 (A.4) | A.0 |
| `TICKS_PER_REV` | NaN (RPM shows NaN) | Encoder ticks per flywheel rev (telemetry only) | No tool yet (motor/gearing spec) | — |
| `MISMATCH_TPS` | NaN (**now required**, review Fix 2: NaN = the flywheel runs but is **never READY**, so SHOOT never feeds without the fire override and Shooter Data can't log points) | Allowed difference between the two encoders; beyond it `ENCODER_MISMATCH` (never READY), and power 0 once it lasted `MISMATCH_HOLD_SEC` (review Run 4). Take it from the largest difference **during spin-up**, not only at speed | No tool for the value. **Tune: V2 Mechanism Test** FLYWHEEL step 2 shows the largest difference seen (data only); **Tune: V2 Shooter Data** shows motor 1 / 2 speeds. | directions |
| `MISMATCH_HOLD_SEC` (review Run 4) | NaN (**never cut**: a mismatch only shows `ENCODER_MISMATCH` and blocks READY) | Seconds a mismatch must last before power 0. Longer than the time the healthy difference stays above `MISMATCH_TPS` during a full-power spin-up. Not latched | No tool computes it. Mechanism Test step 2 shows the speeds, but at a ramped, capped power (slower than the real spin-up) | `MISMATCH_TPS` |
| `MIN_SPINUP_TPS` (review Run 4) | NaN (**flywheel refuses to run**, `CONFIG_UNSET`) | Spin-up check: at power 1 the faster encoder must pass this within `SPINUP_TIMEOUT_SEC`, else power 0 and `ENCODER_DEAD`, latched until SHOOT is left (both encoders dead). Low, well below the lowest table / fallback speed, above the encoder noise at rest | No tool computes it (observe the speeds in Mechanism Test step 2 / Shooter Data) | directions (A.4) |
| `SPINUP_TIMEOUT_SEC` (review Run 4) | NaN (**flywheel refuses to run**) | Longer than the slowest healthy time to pass `MIN_SPINUP_TPS` at full power (low battery) | No tool computes it | `MIN_SPINUP_TPS` |
| `FLYWHEEL_MAX_TPS` (V2TeleOp, review Fix 2) | NaN (**flywheel refuses to run**, `CONFIG_UNSET`) | Hard overspeed cutoff on **either** encoder (`OVERSPEED`); must be above every table / fallback speed (else `TARGET_ABOVE_MAX`) | No tool for the value (motor / wheel limit, team choice). **Tune: V2 Shooter Data** has the same setting (`maxTps`, Dashboard), which must be set before it spins | directions |
| `FLYWHEEL_BANG_BAND_TPS`, `_READY_TOL_TPS`, `_DROP_TOL_TPS`, `_READY_HOLD_SEC` (V2TeleOp) | NaN | Bang-bang band and ready detector (review Fix 2: bang-bang on the **faster** encoder, READY needs **both** in tolerance) | **Tune: V2 Shooter Data** (`bangBandTps`, `readyTolTps`, `dropTolTps`, `readyHoldSec`) | `MISMATCH_TPS`, `maxTps` |
| `FLYWHEEL_FALLBACK_TPS` (V2TeleOp) | NaN (off) | Speed for an unknown distance | No tool yet | tables |
| `ShotTables.loadSpeed` | empty | distance → speed points | **Tune: V2 Shooter Data** | settings above, C.4 |
| `FEED_WITHOUT_SHOOTER` (V2TeleOp) | true (code: "flip to false once the robot is wired") | Set false once wired | — | shooter wired |
| `REQUIRE_SHOOTER_READY` (V2TeleOp) | true | Wanted behavior | — | — |

- [ ] Spin-up check on blocks, hand on STOP, flywheel clear (review Run 4): with both encoder cables
      unplugged, SHOOT gives power for at most `SPINUP_TIMEOUT_SEC`, then `FLYWHEEL ENCODERS DEAD` and
      power 0 until Right bumper leaves SHOOT.
- [ ] Healthy full-power spin-up from rest (low battery too) never shows `ENCODER_DEAD`, and never cuts
      on `ENCODER_MISMATCH` (if `MISMATCH_HOLD_SEC` is set).

### C.4 Field and match setup (`teleop/V2TeleOp.java`, `robot/TurretSystem.java` (`TurretAiming`))

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| Start pose | 0, 0, 0 (code TODO: "set real start pose for V2") | Real V2 start pose | No tool yet | A.1 |
| `BLUE_CORNER`, `RED_CORNER` | (135.5, 9, 0°), (8.5, 9, 180°): "Proven on RI5W/DECODE; confirm on BIOBUZZ field" | BIOBUZZ corner poses | No tool yet | A.1 |
| `HiveTargets.createV2()` CELL points | 4 points **unset** | Field coordinates of the 4 CELLs | No tool yet | game manual / field |
| `V2_INITIAL_UP_CELL_BLUE`, `_RED` | 0, 0 | Which CELL is up at the start | No tool yet | game manual |
| Intake timing: `PRESENT_DEBOUNCE_SEC`, `ABSENT_DEBOUNCE_SEC`, `EMPTY_DEBOUNCE_SEC` | NaN | Debounces for counting and the empty check. Since review Run 3 (R14) the empty timer only starts after the top pair has seen a ball in that SHOOT session; `EMPTY_DEBOUNCE_SEC` must still cover the last ball's travel from the top sensor into the flywheel | No tool yet (V2 TeleOp telemetry shows status and count) | A.2 |
| `RUN_ON_SEC` | 0.0 (team default) | Transfer run-on after the intake stops | No tool yet | B.3 |

### C.5 Shoot on the move (`Utils/DriveLogic.java` (`MovingShot`), `V2Config`) — NOT wired into any OpMode

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `ENABLED` | false | Flip only after everything below is set and it is wired in (future wiring) | — | all below |
| `LATENCY_SEC` | NaN (SOTM off) | Time from the pose reading to the ball leaving | No tool yet | C.3, C.1 |
| `loadTravelTime` table | empty (SOTM off) | Ball travel time (s) by distance (in) | No tool yet | C.3 tables |
| `MAX_SOTM_SPEED_IN_PER_SEC` | NaN (SOTM off) | Fastest speed at which moving shots are still accurate | No tool yet | tables |
| `MAX_TURRET_RATE_DPS` | NaN (not checked) | Fastest the turret can turn | No tool yet (**Tune: V2 Turret** GAINS step response is the closest) | C.1 |
| `VELOCITY_FILTER_TAU_SEC` | NaN (no velocity) | Low-pass for the velocity estimate | No tool yet | A.1 |

### C.6 Pinpoint drift filter (`Utils/DriveLogic.java` (`DriftFilter`), `V2Config`) — NOT wired into any OpMode

| Constant | Current value | Measure / confirm | Tool | Depends on |
|---|---|---|---|---|
| `SIGMA_X_IN_PER_SQRT_SEC`, `SIGMA_Y_IN_PER_SQRT_SEC` (Q) | NaN (pass-through) | Pinpoint random-walk drift, robot still. The paste line is **corrected for window averaging** (review Fix 1, the team's own correction: raw reads 2-18% low per lag; corrected reads ~22% high if the loop is slower than 1 s) | **Tune: V2 Drift Logger** (shows corrected and raw) | A.1 |
| `R_X_IN2`, `R_Y_IN2` (R) | NaN (pass-through) | Limelight position variance, robot still | **Tune: V2 Drift Logger** | A.5, Limelight stage |
| `INITIAL_VARIANCE_IN2` (P0) | NaN (pass-through) | How wrong the start pose can be, squared; must be > 0 | No tool (team choice) | C.4 start pose |
| `GATE` | NaN (updates rejected) | Outlier gate, in standard deviations | No tool (team choice) | Q, R |
| `MAX_AGE_SEC` | NaN (updates rejected) | Oldest usable vision reading | No tool (the logger shows staleness) | A.5 |
| `MAX_SPEED_IN_PER_SEC`, `MAX_OMEGA_DPS` | NaN (updates rejected) | Vision only below these | No tool yet | velocity source |

- [ ] **Tune: V2 Drift Logger** run for several minutes on a still robot; Q and R lines pasted.

---

## Appendix A: in the code but not wired into any OpMode (repo fact)

| Item | Where | Note |
|---|---|---|
| `Limelight` | `Vision/Limelight.java` | No **match** OpMode calls `initialize`; `V2TeleOp` says it is "intentionally NOT initialized". The tuning OpMode **Tune: V2 Drift Logger** calls it read-only (review run). |
| Legacy `Turret` | `robot/Turret.java` | Old robot. Names `shoot1`, `shoot2`, `turret`, `hood`, `turretEncoder`. To be retired. |
| `ShooterTables`, `Interpolator` | `Utils/ShooterTables.java`, `Utils/ShooterLogic.java` (`Interpolator`) | Used only by the legacy `Turret`. |
| `Drivetrain.setTurnSpeed` / `getTurnSpeed` | `robot/Drivetrain.java` | Not called by any OpMode. |
| Turret `snapshot()` / `restore()` | `TurretServos`, `TurretLoop`, `TurretEncoderTracker` | Not called anywhere (no Autonomous). See Appendix B. |
| `BallPassCounter.setCount(n)`, `BallCounter.setCount(n)` | `robot/Intake.java` | Exist, but `IntakeTransferController` exposes only `resetCount()` (`BallCounter` via `getBallCounter()`). Not used by any OpMode. |
| Pedro | `pedro/Constants.java` (`create()` returns `null`), `pedro/Tuning.java` (empty), `pedro/procedures/*` | Pedro is not configured, so its tuners can't run. |
| `MovingShot` | `Utils/DriveLogic.java` (`MovingShot`) | Shoot-on-the-move logic. Default off, all settings NaN. No OpMode calls it (C.5). |
| `ThriftyCam` | `Vision/Vision.java` | POLLEN by brightness. Thresholds NaN, live view off. Used only by **Tune: V2 Camera** (A.6). |
| `FloorVision` distance / `pixelToFloor` | `Vision/Vision.java` | Calibration NaN; nothing calls them yet. |
| `DriftFilter.AxisFilter` / `PoseFilter` | `Utils/DriveLogic.java` (`DriftFilter`) | Pinpoint drift filter. All settings NaN. No OpMode calls it (C.6); only its statistics are used, by `V2DriftLogger`. |
| Autonomous | — | **No `@Autonomous` OpMode exists.** |

---

## Appendix B: AUTO → TeleOp handoff (future wiring; none of this is wired)

**Repo fact:** there is no Autonomous OpMode, and no code passes state from one OpMode to
another. Every item below is **future wiring**. Nothing here is implemented end to end or
verified.

| State | What exists in code today | What is missing |
|---|---|---|
| **Turret** homed angle | `TurretServos.snapshot()` / `restore(snap, toleranceDeg)` (logic in `TurretEncoderTracker`, unit-tested on a PC). `restore` refuses if the encoder moved more than `toleranceDeg`. A move of a whole encoder turn (57.6° of turret) can't be detected (documented in code). | Nothing calls them. There is no storage between OpModes. **The tolerance is unset: no constant exists.** Until wired, TeleOp starts unhomed and must be homed in init. |
| **Wedge** up/down | `WedgeToggle` starts `UNKNOWN` in TeleOp; nothing is sent until the first press. | **No feedback:** the state is assumed from the last command. An Autonomous that deploys the wedge must hand its state to TeleOp. Until then, the first TeleOp press always goes to `FIRST_PRESS_STATE`. |
| **Ball count** | `V2TeleOp` builds a new `IntakeTransferController` in init, so the count is **0** at TeleOp start. `BallCounter.setCount(n)` (the counter V2 TeleOp uses since the ball-count rework) is reachable only through `getBallCounter()` and no OpMode calls it. The drift fix only restores a count of 1 when a ball sits at an exit sensor; it is not a preload handoff. Since review Run 3 (R5): reverse no longer resets the count (intake reverse counts passes at the entry sensor **down**, transfer reverse never changes it), and after a Triangle reset telemetry shows `count reset: balls may still be held, G407` until the next `EMPTIED`. | Balls held from AUTO aren't counted, so the robot could take more than 4 (**G407**, at most 4 scoring elements). A handoff, or a driver procedure, is needed. Triangle can only **reset to 0**. Since review Run 4 the entry sensor counts in SHOOT too (manual intake there is counted, but not stopped at 4), the count is kept across manual mode switches and only `EMPTIED` / Triangle reset it. In SHOOT the count only goes up until `EMPTIED`, so it can be high there (intake stops early), not low. |

---

## Appendix C: inconsistencies and things to watch (repo fact)

1. **Dashboard in competition classes:** `Drivetrain` and `Pinpoint` have `@Config` (with no
   fields exposed) and are used by `V2TeleOp`. See §1.2 for the open question and the
   team's interpretation.
2. **Legacy names overlap the V2 names:** the legacy `Turret` uses `shoot1`, `shoot2` and
   `hood`, the same names (and devices) as `ShooterHardware`. It also uses `turret` and
   `turretEncoder`, which V2 replaces with `turretServoA` / `turretServoB` and `turretAbsEncoder`. No
   conflict while the legacy `Turret` stays uninitialized.
3. **Duplicated turret wiring:** `tuning/V2TurretTuning.init()` copies `TurretServos.init()`.
4. **The READMEs and the code agree on every device name** (all 25 checked after the
   ball-count rework; 24 since `turretServoC` was removed, 12/2026).
5. **Motors are at the limit:** 8 of 8 (R503).
6. **I2C bus count:** resolved by the ball-count rework: the 4 REV color sensors are gone, so
   only `pinpoint` and `prism` (0x38, sets its bus to 400 kHz) are on I2C at runtime. The
   Brushland exit sensors use I2C only for the one-time setup (address 0x52).
7. **Hub bulk caching is off in V2 TeleOp:** each digital ball-sensor read is its own hub
   command. Measure `Loop (ms)` with every sensor fitted; enabling bulk caching is a separate
   decision (it changes how every hub read behaves).

---

## Not verified (could not be checked from the repo)
- Hub inventory: servo ports per hub (the team's "Servo Hub has 6" is not in the repo) and
  whether Pinpoint can really share a bus. `robot/DETAILS.md` says it can, and that the
  Control Hub has 4 I2C buses; both are unverified on hardware.
- How the Limelight 3A connects to the robot.
- Whether Dashboard 0.6.0 runs a server when the Robot Controller app starts, and whether
  having it at all is legal (§1.2 open question).
- The G403, G407 and R102 rule text (not in Section 12). Their wording here comes from CLAUDE.md.
- Any behavior on real hardware: every item in this document.
