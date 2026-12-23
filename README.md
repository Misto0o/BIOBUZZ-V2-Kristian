# BIOBUZZ V2 — FTC Team 6183

Robot code for FTC Team 6183's **V2 robot** in the **BIOBUZZ (2026–2027)** season.

- Built on the [Pedro Pathing](https://pedropathing.com) Quickstart.
- FTC SDK **12.0.0**, Pedro Pathing **3.0.2** (`revhub`) with `tuning` **1.0.3**,
  FTC Dashboard **0.6.0**.
- The drivetrain is **robot-centric** (no field-centric driving). Field-centric exists only as a
  comparison test, **Tune: V2 Field Centric** (`tuning/`, TUNING ONLY, not in V2TeleOp).

> The FTC SDK's own README (setup, release notes) is kept in
> [`SDK_README.md`](SDK_README.md).

## Start here (plain English)

**New to the code? Read this part, then the `README.md` in whichever folder you need.**
Each folder's `DETAILS.md` is an older reference from before the 12/2026 cleanup.

**The robot in one breath:** it drives around robot-centric, sucks balls in with an
**intake**, pushes them up with a **transfer** motor to a **gate** that holds them (4 max),
then in **SHOOT** mode spins a **flywheel**, aims a **turret** and tilts a **hood**, and
fires when the flywheel is at speed. A **flower wedge** flips up and down on a button, and
**status LEDs** show what's going on.

**The lower half is wired; the shooter and turret are not.** Everything compiles and the math is
unit-tested on a laptop, but **this version has not run on the robot**. Most numbers are placeholders set to
`NaN` ("not measured yet"), and the code won't move a part until its numbers are filled in.

| I want to... | Go to |
|---|---|
| Drive the robot / learn the buttons | [`teleop/README.md`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/README.md) |
| Understand a robot part (intake, shooter, turret, LEDs...) | [`robot/README.md`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/README.md) |
| Measure or tune something on the robot | [`tuning/README.md`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/README.md) |
| Know what to do on build day, in order | [`BUILD_DAY_CHECKLIST.md`](BUILD_DAY_CHECKLIST.md) |
| Understand the cameras | [`Vision/README.md`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Vision/README.md) |
| Find shared math helpers | [`Utils/README.md`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/README.md) |
| Know about the LED driver code | [`Prism/README.md`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Prism/README.md) |

The rest of this page is the detailed project overview.

**Build day:** [`BUILD_DAY_CHECKLIST.md`](BUILD_DAY_CHECKLIST.md) lists every
UNVERIFIED value, placeholder and hardware-config name in the code (24 names since
the turret went from 3 to 2 servos,
including the digital ball sensors `entryBeam` / `exitSensor1..4`, `prism` for
the status LEDs and `Webcam 1` for the ThriftyCam),
in a safe bring-up order (config → no-movement checks → low-power motion →
tuning), pointing to the tool for each item (Stage J bring-up tools in `tuning/`), with the match-rule checks (G403, R503, R704, G407) and the open
Dashboard question for the FTA.
Rules for working on the code (for people and AI assistants) are in
[`CLAUDE.md`](CLAUDE.md).

## Folder map

All team code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

| Folder | What's in it |
|---|---|
| [`teleop/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/README.md) | `V2TeleOp` (match) and `V2DriveOnly` (wheels only). |
| [`Auto/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Auto/README.md) | `redSimpleAuto` and `redSoloAuto`. They don't move until Pedro is set up. |
| [`robot/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/README.md) | One file per part: `Drivetrain`, `Pinpoint`, `Intake`, `Transfer`, `Gate`, `FlowerWedge`, `Shooter` (flywheel, hood), `V2Turret`, and the old robot's `Turret`, kept for the Limelight code. |
| [`Utils/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/README.md) | `Automation` (intake / shoot sequence, ball counting, gate and transfer safety rule), `DistanceSensor` (entry beam), `BrushlandColorSensor` (exit sensors), `Leds`, `ShooterTables` (old robot), `Aliance`. |
| [`Vision/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Vision/README.md) | `Limelight` (AprilTags, DECODE values) and `Vision` (ThriftyCam). Not used in a match program yet. |
| [`tuning/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/README.md) | Pit tools. `tuning/throwaway/` holds the ones to delete later. |
| [`Prism/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Prism/README.md) | goBILDA LED driver, vendor code, unchanged. |
| `pedro/` | Pedro Pathing setup from the Quickstart. Not configured yet. |

Other folders you might see:
- `FtcRobotController/` — the FTC SDK app module. Don't edit it.
- `TeamCode/src/main/java/.../teamcode/readme.md` — the SDK's generic TeamCode
  readme (out of date for this project, kept for reference).

Package names are case-sensitive: `Auto`, `teleop`, `robot`, `Vision`, `Utils`, `tuning`, `pedro`.

## How to build

**Android Studio (normal way):** open this folder as a project, wait for Gradle
sync, then use **Build › Make Project**, or press Run with the Control Hub /
Robot Controller phone connected to deploy.

**Command line (quick compile check):**

```sh
./gradlew :TeamCode:compileDebugJavaWithJavac
```

If you get `JAVA_HOME is not set`, point it at the JDK bundled with Android
Studio, e.g. in Git Bash:

```sh
JAVA_HOME="/c/Program Files/Android/Android Studio/jbr" ./gradlew :TeamCode:compileDebugJavaWithJavac
```

A successful compile only means the code builds. It does **not** mean it works
on the robot.

**Unit tests (run on your PC, no robot needed):**

```sh
./gradlew :TeamCode:testDebugUnitTest
```

Tests live in `TeamCode/src/test/java/...` (JUnit 4). Most test pure logic. Some read the source text, because an
OpMode can't run on a PC: `MatchRuleSourceTest`, `V2TeleOpSourceTest`, `TuningOpModesSourceTest` and others ending in
`SourceTest`. Passing tests don't prove anything about the robot.

## Current status

The lower half (drive, intake, transfer, gate, wedge, ball sensors) is wired. The code in this version compiles
and passes its unit tests; **it has not been run on the robot**.

- **Set:** wedge positions (measured 12/20), gate closed = 0.0.
- **Unset, so firing is blocked:** gate open position, both transfer powers. Find the gate position with **Tune: V2 Lower Body**.
- **Unset, so there is no ball count:** the counting times (**Tune: V2 Ball Sensors**). The intake does not stop at 4 by itself (G407).
- **Shooter and turret:** not wired; tables, limits, gains and safety numbers unset. Without flywheels, V2 TeleOp uses a fake 2 s spin-up.
- **Old-robot values, unverified:** Pinpoint offsets and directions, Limelight constants and tag IDs, corner reset poses.
- **Autonomous:** two path-only autos in `Auto/`; they can't move yet. **Not written:** Pedro setup, field positions of the CELLs.
- **Removed in the 12/2026 cleanup** (still in git history): shoot-on-the-move math and the Pinpoint drift filter, which nothing used.

Every value and the order to measure them: [`BUILD_DAY_CHECKLIST.md`](BUILD_DAY_CHECKLIST.md).
