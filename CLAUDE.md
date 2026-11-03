# CLAUDE.md

FTC Team 6183, BIOBUZZ season, robot V2. The drivetrain is **robot-centric**
(no field-centric). Built on the Pedro Pathing Quickstart with FTC SDK 12.0.0.

Compile check: `./gradlew :TeamCode:compileDebugJavaWithJavac`
(if `JAVA_HOME` is unset, point it at Android Studio's `jbr` folder).

## Before coding
- Inspect the existing code before assuming anything.
- Never invent files, classes, methods, or hardware-map names. Refer only to ones
  that actually exist in this repo.

## Workflow
- Plan first, then wait for approval before implementing.
- Keep changes small and general. Don't rewrite unrelated systems.
- No commits or pushes unless asked.

## Protected files
- Do not edit `robot/Pinpoint.java` or `Vision/Limelight.java` without asking first.

## Honesty about testing
- Never claim something works on the robot just because it compiles. Say what
  was actually verified: compiled, unit-checked, or run on the robot.

## Docs
- Whenever you create, change, or remove a class, hardware name, constant, or
  OpMode, update the README in that folder in the same change.
- Add a root `README.md` entry for anything new at the project level.
- No README is needed in the `pedro` folder.
