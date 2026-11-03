# BIOBUZZ V2 — FTC Team 6183

Robot code for FTC Team 6183's **V2 robot** in the **BIOBUZZ (2026–2027)** season.

- Built on the [Pedro Pathing](https://pedropathing.com) Quickstart.
- FTC SDK **12.0.0**, Pedro Pathing **3.0.2** (`revhub`) with `tuning` **1.0.3**,
  FTC Dashboard **0.6.0**.
- The drivetrain is **robot-centric** (no field-centric driving).

> The FTC SDK's own README (setup, release notes) is kept in
> [`SDK_README.md`](SDK_README.md).

New to the code? Read this page, then the README in each folder below.
Rules for working on the code (for people and AI assistants) are in
[`CLAUDE.md`](CLAUDE.md).

## Folder map

All team code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

| Folder | What's in it |
|---|---|
| [`teleop/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/README.md) | Driver-controlled OpModes: `V2TeleOp` (skeleton). |
| [`robot/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/README.md) | Robot subsystems: `Drivetrain`, `Pinpoint` (odometry), `Turret` (old-robot scaffolding). |
| [`Vision/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Vision/README.md) | `Limelight` camera / AprilTag code. |
| [`Utils/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Utils/README.md) | Helpers: `Aliance` enum, `Interpolator` lookup table, `ShooterTables` (empty, old-robot scaffolding). |
| `pedro/` | Pedro Pathing setup from the Quickstart: `Constants` (stub), `Tuning` (empty placeholder), and `procedures/` tuner building blocks. Not team-written; no README here. |

Other folders you might see:
- `FtcRobotController/` — the FTC SDK app module. Don't edit it.
- `TeamCode/src/main/java/.../teamcode/readme.md` — the SDK's generic TeamCode
  readme (out of date for this project, kept for reference).

Package names are case-sensitive: `teleop`, `robot`, `Vision`, `Utils`, `pedro`.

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

## Current status / not yet done

Nothing in this repo has been tested on the V2 robot yet.

- **V2 TeleOp skeleton exists** (`teleop/V2TeleOp`, shown as "V2 TeleOp"):
  drive and odometry only, untested on the robot. No Autonomous yet.
- **Pedro is not configured.** `pedro/Constants.create()` returns `null`, and
  `pedro/Tuning` is an empty placeholder.
- **Turret and ShooterTables are old-robot scaffolding** awaiting a V2 rewrite.
  `ShooterTables` has no data points, so `Turret.distanceToVelocity()` and
  `Turret.distanceToPosition()` throw an exception until points are added.
- **Old-robot constants are unverified on V2:** Pinpoint pod offsets and encoder
  directions, Drivetrain motor directions, and Limelight camera/AprilTag
  constants all come from the previous robot.
- Hardware-map names in the code (`fl`, `pinpoint`, `limelight`, …) are the old
  robot's names. The V2 robot configuration must use the same names, or the
  code must be changed.
