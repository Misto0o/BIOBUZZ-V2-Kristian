// ════════════════════════════════════════════════════════════════════════
// VISION (one file per mechanism, Run 2 consolidation: pure refactor, no behavior change)
//
// Replaces these old files (their code is moved here unchanged, as public static nested classes):
//   - Utils/FloorVision.java -> Vision.FloorVision
//   - Vision/ThriftyCam.java -> Vision.ThriftyCam
//
// Vision/Limelight.java is NOT part of this file and is unchanged.
//
// Layout: "SECTION: PURE LOGIC, NO HARDWARE" first, then "SECTION: HARDWARE".
// Search a title in capitals (for example "VISION") to jump between parts.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.Vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.Vision.Vision.FloorVision;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.Scalar;

import java.util.ArrayList;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.TimeUnit;

/**
 * Floor camera: pure filtering math (FloorVision) and the ThriftyCam webcam wrapper (hardware).
 * Vision/Limelight.java is separate and unchanged.
 */
public final class Vision {

    /** Not instantiable: a holder for the nested classes below. */
    private Vision() {}

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: PURE LOGIC, NO HARDWARE
    // No SDK hardware type (com.qualcomm, HardwareMap, DcMotor, Servo, DigitalChannel, ...) may be
    // used from here to the next "SECTION: HARDWARE" line, so this logic stays unit-testable on a PC.
    // Checked by MatchRuleSourceTest.pureLogicSectionsHaveNoHardwareTypes.
    // ════════════════════════════════════════════════════════════════════════

    // ────────────────────────────────────────────────────────────────────────
    // FLOOR VISION   (was Utils/FloorVision.java)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * Pure logic for the floor camera (ThriftyCam, POLLEN by brightness). NO OpenCV, NO hardware imports.
     * Unit-tested on a PC; NOT verified on the robot.
     *
     * Rule for every method: a NaN (unset) setting never lets anything through. Filters return false,
     * math returns NaN. Nothing here invents a robot value; calibration constants are passed in.
     */
    public static final class FloorVision {

        /** Not instantiable: static members only. */
        private FloorVision() {}

        /** Brightness is the Y channel of YCrCb, 0..255 (8-bit). */
        public static final double Y_MIN = 0.0, Y_MAX = 255.0;

        // ── One detected blob as plain numbers ──

        /** A blob in full-frame pixel coordinates (x right, y down). Immutable. */
        public static final class Target {
            public final double x, y, radiusPx, areaPx, circularity;
            /** Horizontal offset from the image centre: -1 = left edge, 0 = centre, +1 = right edge. NaN if unknown. */
            public final double xError;

            /** Builds a target from the blob measurements in pixels. */
            public Target(double x, double y, double radiusPx, double areaPx, double circularity, double frameWidthPx) {
                this.x = x;
                this.y = y;
                this.radiusPx = radiusPx;
                this.areaPx = areaPx;
                this.circularity = circularity;
                this.xError = xError(x, frameWidthPx);
            }
        }

        // ── Filters (plain numbers) ──

        /** True only if min and max are finite and 0 <= min <= max <= 255. */
        public static boolean validBrightnessWindow(double minY, double maxY) {
            return isFinite(minY) && isFinite(maxY) && minY >= Y_MIN && maxY <= Y_MAX && minY <= maxY;
        }

        /** Is a brightness value inside the window? False if the window is invalid or y is NaN. */
        public static boolean inBrightnessWindow(double y, double minY, double maxY) {
            return validBrightnessWindow(minY, maxY) && isFinite(y) && y >= minY && y <= maxY;
        }

        /** min <= area <= max. False if any value is NaN, or min > max. */
        public static boolean passesArea(double areaPx, double minArea, double maxArea) {
            return isFinite(areaPx) && isFinite(minArea) && isFinite(maxArea)
                    && minArea >= 0 && minArea <= maxArea && areaPx >= minArea && areaPx <= maxArea;
        }

        /** circularity >= min (circularity is 0..1, 1 = perfect circle). False if either is NaN. */
        public static boolean passesCircularity(double circularity, double minCircularity) {
            return isFinite(circularity) && isFinite(minCircularity) && circularity >= minCircularity;
        }

        /**
         * The targets that pass the area and circularity filters, largest radius first (closest first).
         * With any limit NaN the result is empty. Never null.
         */
        public static List<Target> select(List<Target> candidates, double minArea, double maxArea, double minCircularity) {
            List<Target> out = new ArrayList<>();
            if (candidates == null) return out;
            for (Target t : candidates) {
                if (t == null) continue;
                if (!isFinite(t.radiusPx) || t.radiusPx <= 0) continue;
                if (passesArea(t.areaPx, minArea, maxArea) && passesCircularity(t.circularity, minCircularity)) out.add(t);
            }
            Collections.sort(out, (a, b) -> Double.compare(b.radiusPx, a.radiusPx));
            return out;
        }

        /** The nearest target (largest radius), or null if there is none. Ignores NaN / non-positive radii. */
        public static Target nearest(List<Target> targets) {
            Target best = null;
            if (targets == null) return null;
            for (Target t : targets) {
                if (t == null || !isFinite(t.radiusPx) || t.radiusPx <= 0) continue;
                if (best == null || t.radiusPx > best.radiusPx) best = t;
            }
            return best;
        }

        // ── Geometry ──

        /** (x - centre) / half-width, clamped to -1..+1. NaN if x is NaN or the width is not positive. */
        public static double xError(double xPx, double frameWidthPx) {
            if (!isFinite(xPx) || !isFinite(frameWidthPx) || frameWidthPx <= 0) return Double.NaN;
            double half = frameWidthPx / 2.0;
            double e = (xPx - half) / half;
            return Math.max(-1.0, Math.min(1.0, e));
        }

        /**
         * Distance from apparent radius: distance = k / radiusPx (pinhole camera, the ball's size is fixed).
         * k (inches x pixels) is a calibration constant: NaN until measured, so the result is NaN.
         * Same units as the distance used in {@link #radiusCalibration}. NaN if radius is not positive.
         */
        public static double distanceFromRadius(double radiusPx, double k) {
            if (!isFinite(radiusPx) || radiusPx <= 0 || !isFinite(k) || k <= 0) return Double.NaN;
            return k / radiusPx;
        }

        /** k for {@link #distanceFromRadius}: a tape-measured distance times the radius seen there. NaN on bad input. */
        public static double radiusCalibration(double measuredDistance, double radiusPx) {
            if (!isFinite(measuredDistance) || measuredDistance <= 0 || !isFinite(radiusPx) || radiusPx <= 0) return Double.NaN;
            return measuredDistance * radiusPx;
        }

        /** A point on the floor, relative to the camera's spot on the floor: forward and to the right (inches). */
        public static final class FloorPoint {
            public final double forwardIn, rightIn;

            /** Builds a floor point (inches forward, inches right). */
            FloorPoint(double forwardIn, double rightIn) {
                this.forwardIn = forwardIn;
                this.rightIn = rightIn;
            }

            /** True if both coordinates are finite. */
            public boolean isValid() {
                return isFinite(forwardIn) && isFinite(rightIn);
            }

            static final FloorPoint INVALID = new FloorPoint(Double.NaN, Double.NaN);
        }

        /**
         * Pixel -> floor projection for a pinhole camera with no lens distortion and no roll.
         *
         * @param u, v             pixel (x right, y down)
         * @param cameraHeightIn   lens height above the floor (inches), NaN until measured
         * @param tiltDownDeg      camera pitch below horizontal (degrees, positive = looking down), NaN until measured
         * @param fx, fy           focal lengths in pixels (intrinsics), NaN until calibrated
         * @param cx, cy           principal point in pixels (intrinsics), NaN until calibrated
         * @param targetHeightIn   height of the point being looked at above the floor (e.g. a ball's centre). 0 = floor.
         * @return forward / right offset from the point on the floor under the lens; INVALID (NaN) if any
         *         input is NaN, the camera is not above the target, or the pixel's ray never comes down to
         *         the target height (at or above the horizon).
         */
        public static FloorPoint pixelToFloor(double u, double v, double cameraHeightIn, double tiltDownDeg,
                                              double fx, double fy, double cx, double cy, double targetHeightIn) {
            double[] in = {u, v, cameraHeightIn, tiltDownDeg, fx, fy, cx, cy, targetHeightIn};
            for (double d : in) if (!isFinite(d)) return FloorPoint.INVALID;
            if (fx <= 0 || fy <= 0) return FloorPoint.INVALID;
            double drop = cameraHeightIn - targetHeightIn;
            if (drop <= 0) return FloorPoint.INVALID;

            // Ray in camera frame: right, down, forward(=1).
            double xr = (u - cx) / fx;
            double yd = (v - cy) / fy;
            double t = Math.toRadians(tiltDownDeg);
            // Rotate by the tilt (pitch down) into a level frame: forward and down.
            double forward = Math.cos(t) - yd * Math.sin(t);
            double down = Math.sin(t) + yd * Math.cos(t);
            if (down <= 1e-9) return FloorPoint.INVALID;  // at or above the horizon
            double s = drop / down;
            double f = s * forward;
            if (f <= 0) return FloorPoint.INVALID;          // behind the camera
            return new FloorPoint(f, s * xr);
        }

        // ── Size by row: a ball's radius depends on its row (y) on a flat floor ──

        /**
         * Linear model radius = a + b * y, fitted by least squares from calibration samples (y, radiusPx)
         * taken with POLLEN on the floor. Immutable. {@link #UNSET} (NaN) until calibrated: then
         * {@link #accepts} lets everything through (no size-by-row filtering).
         */
        public static final class SizeByRow {
            /** Fewest valid samples for a fit. A choice (2 points always fit exactly, 3 give a check), not measured. */
            public static final int MIN_SAMPLES = 3;
            public static final SizeByRow UNSET = new SizeByRow(Double.NaN, Double.NaN);

            public final double a, b;

            /** Builds the size model radius = a + b * y. */
            public SizeByRow(double a, double b) {
                this.a = a;
                this.b = b;
            }

            /** True if both model coefficients are finite. */
            public boolean isCalibrated() {
                return isFinite(a) && isFinite(b);
            }

            /** Model radius at row y (px). NaN if not calibrated or y is NaN. */
            public double expectedRadius(double y) {
                if (!isCalibrated() || !isFinite(y)) return Double.NaN;
                return a + b * y;
            }

            /** |r - expected| / expected. NaN if the model or input is unusable or expected <= 0. */
            public double relativeDeviation(double y, double radiusPx) {
                double e = expectedRadius(y);
                if (!isFinite(e) || e <= 0 || !isFinite(radiusPx)) return Double.NaN;
                return Math.abs(radiusPx - e) / e;
            }

            /** True if filtering is OFF: the model is unset, or the tolerance is NaN / negative. */
            public boolean isDisabled(double relTolerance) {
                return !isCalibrated() || !isFinite(relTolerance) || relTolerance < 0;
            }

            /**
             * Accept a blob? Disabled ({@link #isDisabled}) = always true. Otherwise true only if the radius
             * is within relTolerance of the model at its row. A row where the model gives a radius <= 0
             * (outside the calibrated range) rejects.
             */
            public boolean accepts(double y, double radiusPx, double relTolerance) {
                if (isDisabled(relTolerance)) return true;
                double d = relativeDeviation(y, radiusPx);
                return isFinite(d) && d <= relTolerance;
            }

            /**
             * Least-squares fit. Non-finite or non-positive-radius samples are skipped. Returns UNSET if
             * fewer than MIN_SAMPLES valid samples remain, the arrays are null / of different length, or
             * every valid sample has the same y (degenerate: no slope can be found).
             */
            public static SizeByRow fit(double[] ys, double[] radii) {
                if (ys == null || radii == null || ys.length != radii.length) return UNSET;
                int n = 0;
                double sy = 0, sr = 0;
                for (int i = 0; i < ys.length; i++) {
                    if (!validSample(ys[i], radii[i])) continue;
                    n++;
                    sy += ys[i];
                    sr += radii[i];
                }
                if (n < MIN_SAMPLES) return UNSET;
                double my = sy / n, mr = sr / n;
                double sxx = 0, sxy = 0;
                for (int i = 0; i < ys.length; i++) {
                    if (!validSample(ys[i], radii[i])) continue;
                    double dy = ys[i] - my;
                    sxx += dy * dy;
                    sxy += dy * (radii[i] - mr);
                }
                if (sxx <= 1e-9) return UNSET;
                double b = sxy / sxx;
                return new SizeByRow(mr - b * my, b);
            }

            /** Largest relative deviation of the valid samples from this model (for choosing a tolerance). NaN if none. */
            public double largestDeviation(double[] ys, double[] radii) {
                if (!isCalibrated() || ys == null || radii == null || ys.length != radii.length) return Double.NaN;
                double worst = Double.NaN;
                for (int i = 0; i < ys.length; i++) {
                    if (!validSample(ys[i], radii[i])) continue;
                    double d = relativeDeviation(ys[i], radii[i]);
                    if (isFinite(d) && (Double.isNaN(worst) || d > worst)) worst = d;
                }
                return worst;
            }

            /** True for a usable calibration sample (finite row, finite radius > 0). */
            private static boolean validSample(double y, double r) {
                return isFinite(y) && isFinite(r) && r > 0;
            }
        }

        // ── Persistence: a target counts only if seen in N of the last M frames ──

        /**
         * Frame-to-frame persistence filter. Each detection is matched (largest radius first) to the nearest
         * track whose last position is within maxDistPx; a track remembers hit / miss for its last M frames.
         * A detection counts only if its track was hit in at least N of the last M frames (this frame
         * included). Tracks follow a moving ball as long as it moves less than maxDistPx per frame. A
         * track with no hit in M frames is dropped.
         *
         * N, M and maxDistPx are NaN placeholders: any NaN or invalid value (N < 1, M < N, maxDist < 0)
         * = DISABLED, everything passes. Changing a setting clears the history.
         */
        public static final class Persistence {
            /** One tracked target and its hit history over the last M frames. */
            private static final class Track {
                double x, y;
                final boolean[] hits;
                int head = 0;  // index of the newest frame

                /** Starts a track at (x, y) with an M-frame history. */
                Track(double x, double y, int m) {
                    this.x = x;
                    this.y = y;
                    hits = new boolean[m];
                }

                /** Records whether this frame matched the track. */
                void push(boolean hit) {
                    head = (head + 1) % hits.length;
                    hits[head] = hit;
                }

                /** Number of frames in the history that matched. */
                int count() {
                    int c = 0;
                    for (boolean h : hits) if (h) c++;
                    return c;
                }
            }

            private double cfgN = Double.NaN, cfgM = Double.NaN, cfgDist = Double.NaN;
            private int n, m;
            private double maxDist;
            private boolean enabled = false;
            private final List<Track> tracks = new ArrayList<>();

            /** Sets the parameters (call every loop; history is cleared only when a value changes). */
            public void configure(double minHits, double window, double maxDistPx) {
                if (sameSetting(minHits, cfgN) && sameSetting(window, cfgM) && sameSetting(maxDistPx, cfgDist)) return;
                cfgN = minHits;
                cfgM = window;
                cfgDist = maxDistPx;
                tracks.clear();
                enabled = isFinite(minHits) && isFinite(window) && isFinite(maxDistPx) && maxDistPx >= 0;
                if (enabled) {
                    n = (int) Math.round(minHits);
                    m = (int) Math.round(window);
                    maxDist = maxDistPx;
                    enabled = n >= 1 && m >= n;
                }
            }

            /** True if the persistence filter is on. */
            public boolean isEnabled() {
                return enabled;
            }

            /** Forget every track (e.g. the camera stopped streaming). */
            public void reset() {
                tracks.clear();
            }

            /** One frame. Returns the detections that persisted, in input order. Disabled = all of them. */
            public List<Target> update(List<Target> detections) {
                List<Target> in = new ArrayList<>();
                if (detections != null) for (Target t : detections) if (t != null && isFinite(t.x) && isFinite(t.y)) in.add(t);
                if (!enabled) return in;

                List<Target> order = new ArrayList<>(in);
                Collections.sort(order, (p, q) -> Double.compare(q.radiusPx, p.radiusPx));
                List<Track> matched = new ArrayList<>();
                Map<Target, Track> trackOf = new IdentityHashMap<>();
                for (Target t : order) {
                    Track best = null;
                    double bestD = Double.POSITIVE_INFINITY;
                    for (Track tr : tracks) {
                        if (matched.contains(tr)) continue;
                        double d = Math.hypot(t.x - tr.x, t.y - tr.y);
                        if (d <= maxDist && d < bestD) {
                            best = tr;
                            bestD = d;
                        }
                    }
                    if (best == null) {
                        best = new Track(t.x, t.y, m);
                        tracks.add(best);
                    } else {
                        best.x = t.x;
                        best.y = t.y;
                    }
                    matched.add(best);
                    trackOf.put(t, best);
                }
                for (int i = tracks.size() - 1; i >= 0; i--) {
                    Track tr = tracks.get(i);
                    tr.push(matched.contains(tr));
                    if (tr.count() == 0) tracks.remove(i);
                }
                List<Target> out = new ArrayList<>();
                for (Target t : in) if (trackOf.get(t).count() >= n) out.add(t);
                return out;
            }
        }

        // ── Full filter chain with reject counts (for telemetry) ──

        /** Result of {@link #filter}: the kept targets (largest radius first) and why the others were dropped. */
        public static final class Selection {
            public final List<Target> kept;
            /** The best (largest-radius) target that passed area and circularity, before size-by-row and persistence. Null if none. */
            public final Target bestShape;
            public final int rawCount, badRadius, areaRejects, circularityRejects, sizeRejects, persistenceRejects;

            /** Builds a selection result with the kept targets and reject counts. */
            Selection(List<Target> kept, Target bestShape, int rawCount, int badRadius, int areaRejects,
                      int circularityRejects, int sizeRejects, int persistenceRejects) {
                this.kept = kept;
                this.bestShape = bestShape;
                this.rawCount = rawCount;
                this.badRadius = badRadius;
                this.areaRejects = areaRejects;
                this.circularityRejects = circularityRejects;
                this.sizeRejects = sizeRejects;
                this.persistenceRejects = persistenceRejects;
            }

            /** Number of targets that passed every filter. */
            public int filteredCount() {
                return kept.size();
            }

            public static final Selection EMPTY = new Selection(Collections.<Target>emptyList(), null, 0, 0, 0, 0, 0, 0);
        }

        /**
         * area -> circularity -> size by row -> persistence. Each blob is counted once, under the first
         * filter that rejects it. persistence may be null (= disabled). Never null.
         */
        public static Selection filter(List<Target> raw, double minArea, double maxArea, double minCircularity,
                                       SizeByRow sizeModel, double sizeTolerance, Persistence persistence) {
            if (raw == null) raw = Collections.emptyList();
            SizeByRow model = sizeModel != null ? sizeModel : SizeByRow.UNSET;
            int bad = 0, area = 0, circ = 0, size = 0;
            List<Target> shape = new ArrayList<>(), sized = new ArrayList<>();
            int rawCount = 0;
            for (Target t : raw) {
                if (t == null) continue;
                rawCount++;
                if (!isFinite(t.radiusPx) || t.radiusPx <= 0) { bad++; continue; }
                if (!passesArea(t.areaPx, minArea, maxArea)) { area++; continue; }
                if (!passesCircularity(t.circularity, minCircularity)) { circ++; continue; }
                shape.add(t);
                if (!model.accepts(t.y, t.radiusPx, sizeTolerance)) { size++; continue; }
                sized.add(t);
            }
            List<Target> kept = persistence != null ? persistence.update(sized) : sized;
            int persist = sized.size() - kept.size();
            kept = new ArrayList<>(kept);
            Collections.sort(kept, (p, q) -> Double.compare(q.radiusPx, p.radiusPx));
            return new Selection(Collections.unmodifiableList(kept), nearest(shape), rawCount, bad, area, circ, size, persist);
        }

        /** NaN-aware equality: both NaN counts as equal (used to see if a setting changed). */
        public static boolean sameSetting(double a, double b) {
            return (Double.isNaN(a) && Double.isNaN(b)) || a == b;
        }

        /** True if v is neither NaN nor infinite. */
        private static boolean isFinite(double d) {
            return !Double.isNaN(d) && !Double.isInfinite(d);
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: HARDWARE
    // Hardware wrappers: these talk to the SDK. Compiles; NOT verified on the robot.
    // ════════════════════════════════════════════════════════════════════════

    // ────────────────────────────────────────────────────────────────────────
    // THRIFTYCAM   (was Vision/ThriftyCam.java)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * ThriftyCam (OV9281, MONOCHROME UVC webcam): finds POLLEN by BRIGHTNESS. Compiles; NOT verified on
     * the robot. NOT wired into any match OpMode.
     *
     * The camera cannot see colour. The assumption (UNVERIFIED) is that yellow POLLEN looks much brighter
     * in grayscale than red / blue NECTAR. Infrared sensitivity and glossy highlights could break it.
     *
     * Pipeline (SDK 12.0.0 ColorBlobLocatorProcessor, names checked against the SDK 12.0.0 jars):
     * YCrCb window on Y only (Cr, Cb 0..255) -> small Gaussian blur -> OPENING morph -> external contours.
     * The area, circularity, size-by-row and persistence filters run here in Java
     * ({@link FloorVision#filter}), in that order, so they can change while running. The brightness window, ROI, blur and morph sizes are baked into the processor:
     * changing them needs a new ThriftyCam ({@link #needsRebuild()}).
     *
     * Match rules: live view defaults to OFF (R704.D: no continuous video stream). Only a TUNING ONLY
     * OpMode turns it on. UVC stream only (R707 / R708). No FTC Dashboard here.
     *
     * Production default: every threshold is NaN, so no portal is built and nothing is detected.
     */
    public static class ThriftyCam {

        /** Hardware-config name of the webcam. UNVERIFIED (SDK default name for a webcam). */
        public static final String WEBCAM_NAME = "Webcam 1";
        /** Stream size and format. 640x480 MJPEG (a choice, not measured: check the FPS on the robot). */
        public static final int FRAME_WIDTH = 640, FRAME_HEIGHT = 480;

        /**
         * Plain settings, read by the constructor and (for the live fields) by every update().
         * Every threshold starts NaN (UNVERIFIED): detection does nothing until all are set.
         */
        public static class Settings {
            // Baked into the processor (change = rebuild)
            /** Y (brightness) window, 0..255. NaN = unset: no portal is built. */
            public double minBrightness = Double.NaN, maxBrightness = Double.NaN;
            /** Region of interest in pixels (left, top, right, bottom). Any NaN = whole frame. */
            public double roiLeft = Double.NaN, roiTop = Double.NaN, roiRight = Double.NaN, roiBottom = Double.NaN;
            /** Blur and opening-morph kernel sizes (px). Processing choice, NOT measured. */
            public int blurSize = 5, erodeSize = 3, dilateSize = 3;
            /** Draw contours on the live view / camera stream (tuning only, no effect without a viewer). */
            public boolean drawContours = false;
            /** RC-screen live view. Default false (R704.D). Only a TUNING ONLY OpMode sets true. */
            public boolean liveView = false;

            // Live (read every update)
            /** Contour area window (px at 640x480). NaN = nothing passes. */
            public double minArea = Double.NaN, maxArea = Double.NaN;
            /** Minimum circularity 0..1. NaN = nothing passes. */
            public double minCircularity = Double.NaN;
            /** Manual exposure (ms). NaN = leave the camera's auto exposure alone. */
            public double exposureMs = Double.NaN;
            /** Manual gain (camera units). NaN = leave it alone. Usually needs manual exposure to have an effect. */
            public double gain = Double.NaN;
            /** Size-by-row model radius = sizeA + sizeB * y (px), from Tune: V2 Camera. NaN = not calibrated: no size filtering. */
            public double sizeA = Double.NaN, sizeB = Double.NaN;
            /** Relative radius tolerance for the size-by-row model (0.2 = 20%). NaN = no size filtering. */
            public double sizeTolerance = Double.NaN;
            /** Persistence: seen in at least persistHits of the last persistFrames frames, within persistMaxDistPx. Any NaN = off. */
            public double persistHits = Double.NaN, persistFrames = Double.NaN, persistMaxDistPx = Double.NaN;

            /** Copy: a field-by-field copy of these settings. */
            public Settings copy() {
                Settings s = new Settings();
                s.minBrightness = minBrightness; s.maxBrightness = maxBrightness;
                s.roiLeft = roiLeft; s.roiTop = roiTop; s.roiRight = roiRight; s.roiBottom = roiBottom;
                s.blurSize = blurSize; s.erodeSize = erodeSize; s.dilateSize = dilateSize;
                s.drawContours = drawContours; s.liveView = liveView;
                s.minArea = minArea; s.maxArea = maxArea; s.minCircularity = minCircularity;
                s.exposureMs = exposureMs; s.gain = gain;
                s.sizeA = sizeA; s.sizeB = sizeB; s.sizeTolerance = sizeTolerance;
                s.persistHits = persistHits; s.persistFrames = persistFrames; s.persistMaxDistPx = persistMaxDistPx;
                return s;
            }

            /** True if a field baked into the processor / portal differs from o. */
            public boolean processorDiffers(Settings o) {
                return !FloorVision.sameSetting(minBrightness, o.minBrightness)
                        || !FloorVision.sameSetting(maxBrightness, o.maxBrightness)
                        || !FloorVision.sameSetting(roiLeft, o.roiLeft) || !FloorVision.sameSetting(roiTop, o.roiTop)
                        || !FloorVision.sameSetting(roiRight, o.roiRight) || !FloorVision.sameSetting(roiBottom, o.roiBottom)
                        || blurSize != o.blurSize || erodeSize != o.erodeSize || dilateSize != o.dilateSize
                        || drawContours != o.drawContours || liveView != o.liveView;
            }
        }

        /** Camera status: where the camera is in its start / stream / close life cycle. */
        public enum Status { NOT_CONFIGURED, BRIGHTNESS_UNSET, STARTING, STREAMING, DISABLED, ERROR, CLOSED }

        private final Settings settings;     // caller's object: live fields read each update()
        private final Settings built;        // snapshot of what the processor was built with
        private VisionPortal portal;
        private ColorBlobLocatorProcessor processor;
        private Status status;
        private String detail = "";
        private boolean enabled = true;
        private boolean closed = false;
        private double appliedExposureMs = Double.NaN, appliedGain = Double.NaN;
        private String cameraControlNote = "auto (not set)";
        private List<FloorVision.Target> pollen = Collections.emptyList();
        private FloorVision.Selection selection = FloorVision.Selection.EMPTY;
        private final FloorVision.Persistence persistence = new FloorVision.Persistence();

        /**
         * Builds the portal if the brightness window is valid. Never throws for a missing camera: the
         * status says NOT_CONFIGURED and every getter returns "nothing".
         */
        public ThriftyCam(HardwareMap hardwareMap, Settings settings) {
            this.settings = settings != null ? settings : new Settings();
            this.built = this.settings.copy();

            if (!FloorVision.validBrightnessWindow(built.minBrightness, built.maxBrightness)) {
                status = Status.BRIGHTNESS_UNSET;
                detail = "min/max brightness NaN or outside 0..255: no portal built";
                return;
            }
            WebcamName cam;
            try {
                cam = hardwareMap.get(WebcamName.class, WEBCAM_NAME);
            } catch (RuntimeException e) {
                status = Status.NOT_CONFIGURED;
                detail = "no webcam named \"" + WEBCAM_NAME + "\": " + e.getMessage();
                return;
            }
            try {
                processor = new ColorBlobLocatorProcessor.Builder()
                        .setTargetColorRange(new ColorRange(ColorSpace.YCrCb,
                                new Scalar(built.minBrightness, 0, 0),
                                new Scalar(built.maxBrightness, 255, 255)))
                        .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                        .setRoi(roi(built))
                        .setBlurSize(built.blurSize)
                        .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.OPENING)
                        .setErodeSize(built.erodeSize)
                        .setDilateSize(built.dilateSize)
                        .setDrawContours(built.drawContours)
                        .build();
                portal = new VisionPortal.Builder()
                        .setCamera(cam)
                        .setCameraResolution(new Size(FRAME_WIDTH, FRAME_HEIGHT))
                        .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                        .enableLiveView(built.liveView)
                        .addProcessor(processor)
                        .build();
                status = Status.STARTING;
            } catch (RuntimeException e) {
                status = Status.ERROR;
                detail = "portal build failed: " + e.getMessage();
                closeQuietly();
            }
        }

        /** ROI from the settings, or the whole frame if any edge is NaN or the box is empty. */
        private static ImageRegion roi(Settings s) {
            double l = s.roiLeft, t = s.roiTop, r = s.roiRight, b = s.roiBottom;
            if (Double.isNaN(l) || Double.isNaN(t) || Double.isNaN(r) || Double.isNaN(b)) return ImageRegion.entireFrame();
            int li = clamp((int) Math.round(l), 0, FRAME_WIDTH), ri = clamp((int) Math.round(r), 0, FRAME_WIDTH);
            int ti = clamp((int) Math.round(t), 0, FRAME_HEIGHT), bi = clamp((int) Math.round(b), 0, FRAME_HEIGHT);
            if (ri <= li || bi <= ti) return ImageRegion.entireFrame();
            return ImageRegion.asImageCoordinates(li, ti, ri, bi);
        }

        /** Clamp: v limited to lo..hi. */
        private static int clamp(int v, int lo, int hi) {
            return Math.max(lo, Math.min(hi, v));
        }

        /** Call once per loop. Reads the latest blobs, filters them, and applies exposure / gain once streaming. */
        public void update() {
            persistence.configure(settings.persistHits, settings.persistFrames, settings.persistMaxDistPx);
            if (portal == null || closed) {
                clearResults();
                return;
            }
            VisionPortal.CameraState state;
            try {
                state = portal.getCameraState();
            } catch (RuntimeException e) {
                status = Status.ERROR;
                detail = "camera state: " + e.getMessage();
                clearResults();
                return;
            }
            if (state == VisionPortal.CameraState.ERROR) {
                status = Status.ERROR;
                detail = "camera reported ERROR";
            } else if (state == VisionPortal.CameraState.STREAMING) {
                status = enabled ? Status.STREAMING : Status.DISABLED;
                applyCameraControls();
            } else {
                status = Status.STARTING;
                detail = String.valueOf(state);
            }
            if (status != Status.STREAMING) {
                clearResults();
                return;
            }

            List<ColorBlobLocatorProcessor.Blob> blobs = processor.getBlobs();
            List<FloorVision.Target> raw = new ArrayList<>();
            if (blobs != null) {
                for (ColorBlobLocatorProcessor.Blob b : blobs) {
                    Circle c = b.getCircle();
                    if (c == null) continue;
                    raw.add(new FloorVision.Target(c.getX(), c.getY(), c.getRadius(), b.getContourArea(),
                            b.getCircularity(), FRAME_WIDTH));
                }
            }
            selection = FloorVision.filter(raw, settings.minArea, settings.maxArea, settings.minCircularity,
                    getSizeModel(), settings.sizeTolerance, persistence);
            pollen = selection.kept;
        }

        /** Clear results: empties the POLLEN list and selection and resets persistence. */
        private void clearResults() {
            pollen = Collections.emptyList();
            selection = FloorVision.Selection.EMPTY;
            persistence.reset();
        }

        /** The size-by-row model from the (live) settings; UNSET while sizeA or sizeB is NaN. */
        public FloorVision.SizeByRow getSizeModel() {
            return new FloorVision.SizeByRow(settings.sizeA, settings.sizeB);
        }

        /** True if the size-by-row filter is active (model calibrated and tolerance set). */
        public boolean isSizeFilterOn() {
            return !getSizeModel().isDisabled(settings.sizeTolerance);
        }

        /** True if the persistence filter is active (all three settings valid). */
        public boolean isPersistenceOn() {
            return persistence.isEnabled();
        }

        /** Blobs from the processor this frame (before any Java filter). */
        public int getRawCount() {
            return selection.rawCount;
        }

        /** Blobs that passed every filter this frame (= getAllPollen().size()). */
        public int getFilteredCount() {
            return selection.filteredCount();
        }

        /** This frame's counts per filter (rawCount, areaRejects, circularityRejects, sizeRejects, persistenceRejects, ...). */
        public FloorVision.Selection getSelection() {
            return selection;
        }

        /** Sends exposure / gain when the (live) setting changed. NaN = not touched. Never blocks. */
        private void applyCameraControls() {
            double exp = settings.exposureMs, g = settings.gain;
            try {
                if (!Double.isNaN(exp) && !FloorVision.sameSetting(exp, appliedExposureMs)) {
                    ExposureControl ec = portal.getCameraControl(ExposureControl.class);
                    if (ec == null || !ec.isExposureSupported()) {
                        cameraControlNote = "manual exposure NOT supported by this camera";
                    } else {
                        if (ec.getMode() != ExposureControl.Mode.Manual) ec.setMode(ExposureControl.Mode.Manual);
                        long ms = Math.max(ec.getMinExposure(TimeUnit.MILLISECONDS),
                                Math.min(ec.getMaxExposure(TimeUnit.MILLISECONDS), Math.round(exp)));
                        boolean ok = ec.setExposure(ms, TimeUnit.MILLISECONDS);
                        cameraControlNote = "exposure " + ms + " ms " + (ok ? "set" : "REFUSED");
                    }
                    appliedExposureMs = exp;
                }
                if (!Double.isNaN(g) && !FloorVision.sameSetting(g, appliedGain)) {
                    GainControl gc = portal.getCameraControl(GainControl.class);
                    if (gc == null) {
                        cameraControlNote += "; gain NOT supported";
                    } else {
                        int gi = Math.max(gc.getMinGain(), Math.min(gc.getMaxGain(), (int) Math.round(g)));
                        boolean ok = gc.setGain(gi);
                        cameraControlNote += "; gain " + gi + (ok ? " set" : " REFUSED");
                    }
                    appliedGain = g;
                }
            } catch (RuntimeException e) {
                cameraControlNote = "camera control failed: " + e.getMessage();
                appliedExposureMs = exp;   // don't retry every loop
                appliedGain = g;
            }
        }

        /** Has POLLEN: true if any POLLEN passed the filters on the last update. */
        public boolean hasPollen() {
            return !pollen.isEmpty();
        }

        /** Largest radius (closest) POLLEN, or null. */
        public FloorVision.Target getBestPollen() {
            return FloorVision.nearest(pollen);
        }

        /** All POLLEN that passed the filters, largest radius first. Never null. */
        public List<FloorVision.Target> getAllPollen() {
            return pollen;
        }

        /** Frames per second from the portal; NaN without a portal. */
        public double getFps() {
            if (portal == null || closed) return Double.NaN;
            try {
                return portal.getFps();
            } catch (RuntimeException e) {
                return Double.NaN;
            }
        }

        /** Status: the current camera status. */
        public Status getStatus() {
            return status;
        }

        /** Extra text for telemetry (why it's not streaming). */
        public String getDetail() {
            return detail;
        }

        /** Camera control note: telemetry text about exposure / gain control. */
        public String getCameraControlNote() {
            return cameraControlNote;
        }

        /** True if a processor field (brightness, ROI, blur, morph, drawing, live view) changed since construction. */
        public boolean needsRebuild() {
            return settings.processorDiffers(built);
        }

        /** Turns the processor on / off (saves CPU while off; the camera keeps streaming). */
        public void setEnabled(boolean on) {
            enabled = on;
            if (portal == null || closed) return;
            try {
                portal.setProcessorEnabled(processor, on);
            } catch (RuntimeException ignored) {
                // status is updated in update()
            }
            if (!on) clearResults();
        }

        /** Closes the camera. Safe to call more than once. */
        public void close() {
            if (closed) return;
            closed = true;
            closeQuietly();
            status = Status.CLOSED;
            clearResults();
        }

        /** Close quietly: closes the portal (if any), ignoring errors. */
        private void closeQuietly() {
            VisionPortal p = portal;
            portal = null;
            if (p != null) {
                try {
                    p.close();
                } catch (RuntimeException ignored) {
                    // already closing
                }
            }
        }
    }
}
