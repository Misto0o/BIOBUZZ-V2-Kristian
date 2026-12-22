> **OLD REFERENCE, written before the 12/2026 cleanup. Where it disagrees with [README.md](README.md) or the code, they win.**
> Moved: `IntakeLogic` -> `Utils/Automation`; `TransferMotor` -> `robot/Transfer`; `Gate` -> `robot/Gate`; `Wedge` -> `robot/FlowerWedge`;
> `BallSensors` -> `Utils/DistanceSensor` + `Utils/BrushlandColorSensor`; `TurretSystem` -> `robot/V2Turret` (`TurretTuning` -> `tuning/TurretTools`); `robot/Leds` -> `Utils/Leds`;
> `Interpolator` -> `Utils/ShooterTables`. Deleted: `MovingShot`, the drift filter, `ThresholdCapture`, Full Robot Test, Mechanism Test,
> Lower Mechanisms, Wedge tuning. Deleted code is in git history (commit 849095c).

# Vision/ — technical details

> **New here? Read [README.md](README.md) first.** It explains this folder in plain English.
> This file is the full engineering reference: every constant, status, rule and open assumption.

| Class | What it is | Status |
|---|---|---|
| `Limelight` | Limelight 3A camera: AprilTag detection and robot pose from tags. | From the old robot. Camera, tag, and pipeline constants unverified on V2 / BIOBUZZ. |
| `Vision.ThriftyCam` (in `Vision.java`) | ThriftyCam (OV9281, **monochrome** UVC webcam): finds POLLEN by **brightness** with the SDK `ColorBlobLocatorProcessor`. Nested `Settings`, `Status`. | Compiles; source-text tested; **NOT verified on the robot. Not wired into any match OpMode.** Every threshold NaN by default (detects nothing). |
| `Vision.FloorVision` | Floor camera logic (ThriftyCam, POLLEN by brightness): `Target` (x, y, radius, area, circularity, xError), brightness / area / circularity filters, `select` and `nearest` (largest radius), `xError`, `distanceFromRadius` / `radiusCalibration`, `pixelToFloor` (`FloorPoint`), `sameSetting`; noise filters `SizeByRow` (radius = a + b·y fit), `Persistence` (N of M frames), and `filter` (`Selection` with per-filter reject counts). | Logic only, unit-tested (`FloorVisionTest`). **NOT verified on the robot.** Used by `Vision.ThriftyCam` and `tuning/V2CameraTuning`. Not wired into any match OpMode. |

**File layout (Run 2: one file per mechanism):** `Vision.java` holds the floor camera: pure logic
`Vision.FloorVision` (was `Utils/FloorVision.java`) in its `SECTION: PURE LOGIC, NO HARDWARE` part, and the
webcam wrapper `Vision.ThriftyCam` (was `Vision/ThriftyCam.java`) in its `SECTION: HARDWARE` part.
Import them as `org.firstinspires.ftc.teamcode.Vision.Vision.ThriftyCam` / `...Vision.Vision.FloorVision`.
`Limelight.java` is separate and unchanged.

Ask before editing `Limelight.java` (see `CLAUDE.md`).

**Who uses it:** no match OpMode. The tuning OpMode **Tune: V2 Drift Logger**
(`tuning/V2DriftLogger`) calls it read-only (`initialize`, `setRobotOrientation`,
`getRawResult`, `getMegaTagPose`, `getMT1Pose`) to measure vision noise; the file
itself was not edited. The planned Pinpoint drift filter (`Utils/DriveLogic.DriftFilter`,
not wired in) would take its updates from MegaTag 2; see `Utils/DETAILS.md`.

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

---

## ThriftyCam

Finds **POLLEN** (yellow, 2.8 in) with the ThriftyCam, a **monochrome** UVC webcam
(OV9281; grayscale confirmed on a laptop). The camera **cannot see colour**, so it
looks for **bright** round blobs: yellow should look very bright in grayscale, and
red or blue NECTAR (3.6 in) darker. **That assumption is UNVERIFIED** (see Risks).

**Hardware-config name:** `Webcam 1` (`ThriftyCam.WEBCAM_NAME`, **UNVERIFIED**; the
SDK's default webcam name). It is **not** in `Tune: V2 Config Check`'s list of 22 names
(that file was not edited); `Tune: V2 Camera` shows `NOT_CONFIGURED` if it is missing.

**Who uses it:** only the TUNING ONLY OpMode **Tune: V2 Camera**
(`tuning/V2CameraTuning`). **Not wired into `V2TeleOp`** (a unit test checks this).

**Pipeline** (SDK 12.0.0 `ColorBlobLocatorProcessor`, every class and method name
checked against the SDK 12.0.0 jars in the Gradle cache): 640x480 MJPEG →
YCrCb, keep pixels with `minBrightness <= Y <= maxBrightness` (Cr and Cb 0..255, so
colour is ignored) → Gaussian blur (`blurSize`, 5) → OPENING morph (erode
`erodeSize` 3, then dilate `dilateSize` 3) → external contours only. Blob
coordinates are full-frame pixels (the SDK offsets them by the ROI). Then, in Java
(`Vision.FloorVision.filter`), so they can change while it runs: **area →
circularity → size by row → persistence**. Each rejected blob is counted under the
first filter that dropped it.

**API**
- `new ThriftyCam(hardwareMap, settings)`: builds the portal only if the
  brightness window is valid (finite, 0 ≤ min ≤ max ≤ 255). Never throws for a
  missing camera.
- `update()`: call once per loop. Reads the blobs, filters them, and (once
  streaming) applies manual exposure / gain if set.
- `hasPollen()`, `getBestPollen()` (largest radius = closest, or `null`),
  `getAllPollen()` (largest first, never `null`).
  Each target (`FloorVision.Target`) has `x`, `y`, `radiusPx`, `areaPx`,
  `circularity`, `xError` (-1 left edge .. +1 right edge).
- `getRawCount()` (blobs from the processor), `getFilteredCount()` (POLLEN after
  every filter), `getSelection()` (per-filter reject counts: `areaRejects`,
  `circularityRejects`, `sizeRejects`, `persistenceRejects`, `badRadius`, and
  `bestShape` = the largest blob that passed area + circularity).
- `getSizeModel()`, `isSizeFilterOn()`, `isPersistenceOn()`.
- `getFps()` (NaN with no portal), `getStatus()` (`NOT_CONFIGURED`,
  `BRIGHTNESS_UNSET`, `STARTING`, `STREAMING`, `DISABLED`, `ERROR`, `CLOSED`),
  `getDetail()`, `getCameraControlNote()`.
- `setEnabled(boolean)`: processor on / off (the camera keeps streaming).
- `needsRebuild()`: true if a field baked into the processor changed.
- `close()`: safe to call twice.

**`ThriftyCam.Settings`** (plain object, no Dashboard). Production defaults:

| Field | Default | Live or rebuild |
|---|---|---|
| `minBrightness`, `maxBrightness` | NaN (**UNVERIFIED**): no portal is built | **rebuild** |
| `roiLeft`, `roiTop`, `roiRight`, `roiBottom` (px) | NaN = whole frame | **rebuild** |
| `blurSize`, `erodeSize`, `dilateSize` | 5, 3, 3 (processing choice, not measured) | **rebuild** |
| `drawContours` | false | **rebuild** |
| `liveView` | **false** (R704.D; a unit test checks it) | **rebuild** |
| `minArea`, `maxArea` (px at 640x480) | NaN: nothing passes | live |
| `minCircularity` (0..1) | NaN: nothing passes | live |
| `exposureMs`, `gain` | NaN = camera auto, not touched | live (sent when changed) |
| `sizeA`, `sizeB` (radius = a + b·y) | NaN = not calibrated: **no size-by-row filtering** | live |
| `sizeTolerance` (relative, 0.2 = 20%) | NaN = **no size-by-row filtering** | live |
| `persistHits` (N), `persistFrames` (M), `persistMaxDistPx` | NaN = **persistence off** | live (a change clears the history) |

"Rebuild" means a new `ThriftyCam` (close, then construct again). The SDK can't
change these on a running processor.

**Match rules**
- **R704.D (no continuous video stream):** `liveView` defaults to false; only
  `Tune: V2 Camera` turns it on. No Dashboard code in `Vision.java` (unit test).
- **SDK finding:** EasyOpenCV 1.7.3 (`OpenCvCameraBase` constructor) always registers
  the camera as the Driver Station **Camera Stream** source, **whatever
  `enableLiveView` says**. `enableLiveView` only controls the Robot Controller
  screen preview. The DS Camera Stream is a user-requested preview that works only
  in INIT. **Don't open it during a match.**
- **R707 / R708:** UVC webcams may only use the UVC stream. This code uses the SDK's
  UVC webcam path only.
- **G408 (team note):** only POLLEN is detectable. The camera can't tell red from
  blue, so this code can never tell our NECTAR from the opponent's.

**Risks (all unverified until tried on the field)**
- **Infrared sensitivity:** mono OV9281 modules often have no IR-cut filter, so
  red NECTAR, field lights or sunlight may look much brighter than expected.
- **Glossy highlights:** a shiny spot on a red / blue ball, the floor or the field
  wall can pass the brightness window. The circularity and area filters help, but
  only partly.
- **Exposure changes:** with auto exposure, brightness shifts with the venue
  lighting and with what fills the frame. Set manual `exposureMs` (and `gain`) once
  tuned. Some UVC cameras refuse manual exposure; the note in telemetry says so.
- **Loop-time cost:** processing 640x480 frames on the Control Hub uses CPU (the
  processor runs on its own thread, but it competes with the main loop). Check the
  OpMode loop time with the camera on. Use an ROI or `setEnabled(false)` when not needed.

**Noise filters** (pure logic in `Vision.FloorVision`, unit-tested, NOT verified
on the robot):
- **Size by row:** on a flat floor a ball lower in the image (larger y) is closer,
  so bigger. `radius = a + b·y` is fitted from 4-5 calibration samples (Tune: V2
  Camera). A blob whose radius is more than `sizeTolerance` (relative) away from
  the model at its row is rejected: a big highlight high in the image, a small
  speck low in it. Unset model or tolerance = off. It assumes the ball is on the
  floor: a ball held up or in a robot is rejected.
- **Persistence:** a blob counts only if its track was seen in at least N of the
  last M frames, matching frame to frame within `persistMaxDistPx` (so a moving
  ball is followed if it moves less than that per frame). Removes one-frame
  flicker. Cost: a new ball appears N frames late. Any NaN = off.

**Distance and floor position** (pure math in `Vision.FloorVision`, NaN until
calibrated): `distanceFromRadius(radiusPx, k)` with `k` from
`radiusCalibration(tapeDistance, radiusPx)`, and `pixelToFloor(...)` with camera
height, tilt and intrinsics. **ThriftyCam doesn't call them yet**: no camera mount
or calibration exists.

---

## Floor camera logic (pure: `Vision.FloorVision`, in `Vision.java`)

> Moved from `Utils/DETAILS.md` with the code (Run 2 consolidation). It is in the
> `SECTION: PURE LOGIC, NO HARDWARE` part of `Vision/Vision.java`.

### Floor camera logic (`Vision.java`)

Pure logic for `Vision.ThriftyCam` (no OpenCV, no hardware imports). Unit-tested
on a PC (`FloorVisionTest`); **NOT verified on the robot.** Rule: a NaN (unset)
setting never lets anything through. Filters return false, math returns NaN.

| Method | What it does |
|---|---|
| `validBrightnessWindow(min, max)` / `inBrightnessWindow(y, min, max)` | Y (0..255) window checks. NaN or min > max = invalid. |
| `passesArea(area, min, max)` / `passesCircularity(c, min)` | Shape filters. Any NaN = false. |
| `select(candidates, minArea, maxArea, minCirc)` | Targets that pass both, **largest radius first**. Never null. |
| `nearest(targets)` | Largest radius (closest), or null. |
| `xError(x, width)` | (x − centre) / half-width, clamped to −1..+1. |
| `distanceFromRadius(r, k)` | k / r. **k is a calibration constant, NaN until measured**; get it with `radiusCalibration(tapeDistance, r)`. |
| `pixelToFloor(u, v, camHeight, tiltDownDeg, fx, fy, cx, cy, targetHeight)` | Pinhole projection (no distortion, no roll) to forward / right inches from the point under the lens. NaN in, or a ray at or above the horizon, gives an invalid (NaN) `FloorPoint`. Use the ball's centre height as `targetHeight` (0 = floor). |
| `sameSetting(a, b)` | NaN-aware equality (detects a changed setting). |
| `SizeByRow.fit(ys, radii)` | Least-squares `radius = a + b·y`. Skips NaN / non-positive samples. **UNSET (NaN)** with fewer than `MIN_SAMPLES` (3, a choice) valid samples, or when every y is the same (degenerate). |
| `SizeByRow.accepts(y, r, tol)` | `abs(r − expected) / expected <= tol`. **Unset model or NaN tolerance = always true (filter off).** Expected radius <= 0 (outside the calibrated range) rejects. Also `expectedRadius`, `relativeDeviation`, `largestDeviation` (for choosing a tolerance), `isDisabled`. |
| `Persistence` | `configure(N, M, maxDistPx)` (any NaN or N < 1, M < N, dist < 0 = **disabled, passes everything**; a change clears the history), `update(frame)` returns the detections whose track was hit in >= N of the last M frames. Tracks are matched largest radius first to the nearest track within `maxDistPx` of its last position, so a moving ball is followed. A track with no hit in M frames is dropped. `reset()`. |
| `filter(raw, minArea, maxArea, minCirc, sizeModel, sizeTol, persistence)` | area → circularity → size by row → persistence. Returns `Selection`: `kept` (largest radius first), `bestShape` (largest after area + circularity, used for calibration), `rawCount`, `badRadius`, `areaRejects`, `circularityRejects`, `sizeRejects`, `persistenceRejects`, `filteredCount()`. |

No camera height, tilt, intrinsics or `k` exist anywhere in the repo yet: they
must be measured on the V2 camera mount.
