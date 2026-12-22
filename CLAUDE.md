# CLAUDE.md

FTC Team 6183, BIOBUZZ season, robot V2. The drivetrain is **robot-centric**
(no field-centric). Built on the Pedro Pathing Quickstart with FTC SDK 12.0.0.

Old DECODE repo (READ-ONLY reference, never edit it):
C:\Users\cryst\StudioProjects\FTC6183-Offseason-Kristian

## Current situation

- The V2 robot exists. The lower half (drive, intake, transfer, gate, wedge, ball sensors) is wired; the shooter and
  turret are not. The wedge positions were measured on it, but this version of the code has not been run on it.
- Hardware names, directions, limits, gains, thresholds and positions are placeholders
  marked UNVERIFIED. Never invent values; use NaN or a clearly labelled placeholder.
- For what is built and its status, read the root README.md and the README in each folder.

- Vision/Limelight.java: the team lead approved editing it for V2 (update tag IDs and other DECODE constants (Do NOT change the Loclaization Code), remove the neural detector). Still plan first and wait for approval; never invent field values.

## Checks

- Compile: `./gradlew :TeamCode:compileDebugJavaWithJavac`
- Tests: `./gradlew :TeamCode:testDebugUnitTest`
- If `JAVA_HOME` is unset, point it at Android Studio's `jbr` folder.
- Report real results: test counts, compile output, `git status`.
- Do not change an existing test's assertion to make it pass without explaining why.

## Before coding

- Inspect the existing code before assuming anything.
- Never invent files, classes, methods, or hardware-map names. Refer only to ones
  that actually exist in this repo.

## Workflow

- Plan first, then wait for approval before implementing. Stop after each stage or part.
- Keep changes small and general. Don't rewrite unrelated systems.
- No commits or pushes unless asked.

## Protected files (ask before editing)

- `robot/Pinpoint.java`, `Vision/Limelight.java`, `robot/Drivetrain.java`
- `robot/Intake.java`: the old repo's intake motor code, unchanged (the other mechanisms now have their own files)
- `Prism/`: goBILDA vendor code, never edit
- Legacy, to be retired: `robot/Turret.java` (import lines only) and `Utils/ShooterTables.java` with its nested `Interpolator`. `Vision/Limelight.java` needs `Turret`, which needs both

## Match rules

- No powered movement in TeleOp init or init_loop (G403). Servo commands start on Start.
- At most 8 motors and 8 servos (R503). A robot may control at most 4 scoring elements (G407).
- Dashboard: allowed in code for pit tuning (@Config, tuning OpModes). Competition OpModes must not send Dashboard telemetry or packets or start any camera stream. No laptop connected to the robot Wi-Fi during matches (R704.C). Whether the library merely being installed is allowed is unconfirmed; ask the FTA or Q&A.

## Code layout

- `robot/`: one file per part: Drivetrain, Pinpoint, Intake, Transfer, Gate, FlowerWedge, Shooter (flywheel and hood), V2Turret (all turret math, control and servos).
- `Utils/`: Automation (automated behavior and ball counting), DistanceSensor (entry beam), BrushlandColorSensor (exit sensors), Leds, ShooterTables, Aliance.
- `teleop/`: only V2TeleOp and V2DriveOnly. `tuning/`: pit tools (TurretTools holds the pit-only turret logic). `tuning/throwaway/`: tools to delete later.
- Pure logic has no hardware imports and has unit tests: all of Automation, ShooterTables and Aliance, and the `PURE LOGIC` section of FlowerWedge, Shooter, V2Turret, Leds and Vision (`MatchRuleSourceTest` checks this).
- The gate / transfer safety rule is only in `Automation.IntakeTransferController`: full transfer only while the gate is commanded open.
- One file per mechanism, with no pit-only code in it (that goes in `tuning/`), and few, short comments: only what the code can't say (units, safety, match rules, UNVERIFIED values). No change history.

## Honesty about testing

- Never claim something works on the robot just because it compiles. Say what
  was actually verified: compiled, unit-checked, or run on the robot.

## Docs

- Whenever you create, change, or remove a class, hardware name, constant, or
  OpMode, update the README in that folder in the same change.
- Add a root `README.md` entry for anything new at the project level.
- No README is needed in the `pedro` folder.
