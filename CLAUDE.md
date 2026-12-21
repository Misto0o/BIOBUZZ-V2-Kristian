# CLAUDE.md

FTC Team 6183, BIOBUZZ season, robot V2. The drivetrain is **robot-centric**
(no field-centric). Built on the Pedro Pathing Quickstart with FTC SDK 12.0.0.

Old DECODE repo (READ-ONLY reference, never edit it):
C:\Users\cryst\StudioProjects\FTC6183-Offseason-Kristian

## Current situation

- We are preprogramming: the V2 robot does not exist yet. Nothing here has run on a robot.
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
- `robot/Intake.java`: its top-level `Intake` body (`INSTANCE`, `init`, `on`, `idle`, `reverse`, the power constants) is the old repo's code, unchanged. Since Run 2 the same file also holds the nested V2 classes `IntakeLogic`, `IntakeHardware` and `Wedge` (not protected before the merge; the team lead decides if they are now)
- Legacy, to be retired: the old `robot/Turret.java` and `Utils/ShooterTables.java` (`Utils/ShooterLogic.java` now holds only the legacy `Interpolator` they use)

## Match rules

- No powered movement in TeleOp init or init_loop (G403). Servo commands start on Start.
- At most 8 motors and 8 servos (R503). A robot may control at most 4 scoring elements (G407).
- Dashboard: allowed in code for pit tuning (@Config, tuning OpModes). Competition OpModes must not send Dashboard telemetry or packets or start any camera stream. No laptop connected to the robot Wi-Fi during matches (R704.C). Whether the library merely being installed is allowed is unconfirmed; ask the FTA or Q&A.

## Code layout

- Pure logic goes in `Utils/` with no hardware imports, plus unit tests.
- Hardware wrappers go in `robot/`.
- Prefer a few medium-size files with nested classes over many tiny files.

## Honesty about testing

- Never claim something works on the robot just because it compiles. Say what
  was actually verified: compiled, unit-checked, or run on the robot.

## Docs

- Whenever you create, change, or remove a class, hardware name, constant, or
  OpMode, update the README in that folder in the same change.
- Add a root `README.md` entry for anything new at the project level.
- No README is needed in the `pedro` folder.
