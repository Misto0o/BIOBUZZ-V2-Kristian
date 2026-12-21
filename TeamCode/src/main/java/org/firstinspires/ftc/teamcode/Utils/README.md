# Utils/ — shared math helpers

> **Plain-English guide.** Every method, setting and formula is in
> [DETAILS.md](DETAILS.md). Read this page first.

---

## What is this folder?

Small pieces of **math and logic** that don't belong to one robot part. **No code here
touches a motor or sensor** (a test checks that), so all of it can be tested on a laptop.

Most part-specific logic (intake, shooter, turret, LEDs, floor camera) used to live
here, but it moved into the part's own file in `robot/` or `Vision/`.

---

## The files

| File | What's inside | Used today? |
|---|---|---|
| `Aliance.java` | `BLUE` or `RED`. ⚠️ Spelled with **one "l"** (`Aliance`), so type it exactly like that. | ✅ Yes, everywhere |
| `RobotLogic.java` | `RobotMode` (INTAKE or SHOOT) and `BringUpLogic` (helpers for the bring-up tools) | ✅ Yes |
| `DriveLogic.java` | Three ideas for later: `DriftFilter`, `MovingShot`, `FieldCentricMath` (see below) | ⚠️ Only by tuning tools |
| `ShooterLogic.java` | `Interpolator`: the **old robot's** lookup table | ❌ Old robot only |
| `ShooterTables.java` | The **old robot's** shooter tables. Empty. | ❌ Old robot only |

---

## What each thing does, in plain words

**`RobotMode`**: just two words, `INTAKE` or `SHOOT`. TeleOp and the turret both use
it to know what the robot is doing.

**`BringUpLogic`**: the "brain" behind the build-day tools in `tuning/` (Config Check,
Pinpoint Check, Drive Test, Mechanism Test). It does things like "which wheel did the
driver say was backwards?" and "is this speed under the safety cap?". It also keeps a
list of hardware names that only appear inside protected files, so a test can catch
a name that changes.

**`DriftFilter`** (in `DriveLogic.java`): odometry slowly "drifts" (gets a bit wrong
over time). This filter would use the Limelight camera to correct that drift. **It's
not connected to anything yet**, and all its numbers are NaN. **Tune: V2 Drift Logger**
measures the numbers it needs.

**`MovingShot`** (in `DriveLogic.java`): **shoot-on-the-move**. When the robot is
moving, a ball keeps the robot's speed after it leaves. So you aim a little "ahead"
to make up for it. This works out that aim point. **It's switched off and not connected
to TeleOp.**

**`FieldCentricMath`** (in `DriveLogic.java`): the math for field-centric driving
(stick forward = up the field, whichever way the robot faces). **Only used by the
Tune: V2 Field Centric test.** Our match driving stays robot-centric.

**`Interpolator` and `ShooterTables`**: the old robot's way of looking up shooter speed
by field position. Kept only because the old `robot/Turret.java` (which
`Vision/Limelight.java` needs) uses them. V2 uses `ShotTables` in `robot/Shooter.java`
instead. ⚠️ The old tables are empty, so the old turret's lookups crash if called.

---

## How to use something from here

Import the inner class, then use its short name:

```java
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;
...
RobotMode mode = RobotMode.INTAKE;
```

**Rule for this folder:** no hardware code (`com.qualcomm...`, `android...`). If it
needs a motor or sensor, it belongs in `robot/`.
