# Vision/

| Class | What it is | Status |
|---|---|---|
| `Limelight` | Limelight 3A camera: AprilTag detection and robot pose from tags. | From the old robot. Camera, tag, and pipeline constants unverified on V2 / BIOBUZZ. |

Ask before editing `Limelight.java` (see `CLAUDE.md`).

**Who uses it:** no match OpMode. The tuning OpMode **Tune: V2 Drift Logger**
(`tuning/V2DriftLogger`) calls it read-only (`initialize`, `setRobotOrientation`,
`getRawResult`, `getMegaTagPose`, `getMT1Pose`) to measure vision noise; the file
itself was not edited. The planned Pinpoint drift filter (`Utils/DriftFilter`,
not wired in) would take its updates from MegaTag 2; see `Utils/README.md`.

---

## Limelight

Reads AprilTags with a Limelight 3A camera to find which tags are visible, how
far away they are, and where the robot is on the field.

Get it with `Limelight.INSTANCE` (singleton).

**Hardware-map name:** `limelight` (`Limelight3A`).

**Key methods**
- `initialize(HardwareMap)`: call once in init. Sets the poll rate to 100 Hz,
  switches to the AprilTag pipeline, and starts the camera.
- `start()` / `stop()`: `stop()` intentionally does nothing (see Gotchas).
- `switchToFiducial()` / `switchToDetector()`: switch between pipeline `0`
  (AprilTags) and pipeline `9` (detector).
- `hasTarget(tagID)`: is this tag visible right now?
- `distanceFromTag(tagID)`: rough distance to a tag in inches, or 0 if not seen.
- `patternFromObelisk()`: returns the visible pattern tag ID (21, 22, or 23), or -1.
- `getMT1Pose()` / `getMT1Yaw()`: robot X/Y (inches) and heading from the
  Limelight's MegaTag1 pose, converted to field coordinates with a 0–144 inch
  origin in the corner, matching Pinpoint.
- `getMegaTagPose()` / `getMegaTagYaw()`: the same from MegaTag2. Kept for
  reference and not currently used. MegaTag2 needs `setRobotOrientation(yaw)`
  called first.
- `getMT1PoseRaw()` / `getMegaTagPoseRaw()`: unconverted poses, for debugging.
- `getSnapshotPose()` / `getAveragedSnapshotPose(samples)`: one pose, or an
  average of several.
- `getPositionFromTargetTranslation(Aliance)`: robot X/Y from the goal tag,
  using `robot/Turret`'s goal coordinates and turret angle.

**Constants (old robot / previous game, unverified on V2 and BIOBUZZ)**
- AprilTag IDs: `BLUE_GOAL_ID = 20`, `RED_GOAL_ID = 24`, pattern tags `21`,
  `22`, `23`. These are the previous season's tags. Check the BIOBUZZ game manual.
- Pipelines: `FIDUCIAL_PIPELINE = 0`, `DETECTOR_PIPELINE = 9`. These must match
  what's configured on the camera itself.
- The pose conversion (swap X/Y, then shift by 72 inches) assumes the previous
  field setup.
- `CAMERA_HEIGHT_IN`, `TAG_HEIGHT_IN`, `CAMERA_TILT_DEG`, and
  `CAMERA_RADIUS_INCHES` are the old robot's camera mount. Nothing in the code
  uses them (`getPositionFromTargetTranslation` hard-codes `6.0` instead).

**Gotchas**
- If the camera isn't found, `initialize()` **silently** sets it to null and
  carries on. Every method then returns a "nothing" value (`false`, `0`, `-1`,
  or `null`), so a missing camera looks like "no tags visible". Check the
  hardware config first.
- `stop()` deliberately keeps the camera running, because restarting it adds a delay.
- `getAveragedSnapshotPose(n)` **blocks** for about n × 20 ms (`Thread.sleep`).
  Don't call it inside the drive loop.
- `getMT1Yaw()` and `getMegaTagYaw()` return `-1` for "no data", and -1 is also
  a valid angle.
- `distanceFromTag()` adds a fixed +16 inches on two axes for the old camera mount.
- `getPositionFromTargetTranslation()` depends on `Turret`, which is old-robot
  scaffolding, so don't rely on it for V2 yet.
