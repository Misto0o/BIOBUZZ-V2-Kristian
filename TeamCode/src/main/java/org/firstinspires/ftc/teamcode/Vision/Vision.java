// ════════════════════════════════════════════════════════════════════════
// VISION: the ThriftyCam floor camera. The Limelight is in Limelight.java.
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

public final class Vision {
    private Vision() {}

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: PURE LOGIC, NO HARDWARE
    // No SDK hardware types here (checked by MatchRuleSourceTest).
    // ════════════════════════════════════════════════════════════════════════

    /** Finds POLLEN by brightness. An unset (NaN) setting never lets a blob through. */
    public static final class FloorVision {
        private FloorVision() {}

        /** 8-bit brightness. */
        public static final double Y_MIN = 0.0, Y_MAX = 255.0;

        /** Full-frame pixels, x right, y down. */
        public static final class Target {
            public final double x, y, radiusPx, areaPx, circularity;
            /** -1 = left edge, 0 = centre, +1 = right edge. */
            public final double xError;

            public Target(double x, double y, double radiusPx, double areaPx, double circularity, double frameWidthPx) {
                this.x = x;
                this.y = y;
                this.radiusPx = radiusPx;
                this.areaPx = areaPx;
                this.circularity = circularity;
                this.xError = xError(x, frameWidthPx);
            }
        }

        public static boolean validBrightnessWindow(double minY, double maxY) {
            return isFinite(minY) && isFinite(maxY) && minY >= Y_MIN && maxY <= Y_MAX && minY <= maxY;
        }

        public static boolean inBrightnessWindow(double y, double minY, double maxY) {
            return validBrightnessWindow(minY, maxY) && isFinite(y) && y >= minY && y <= maxY;
        }

        public static boolean passesArea(double areaPx, double minArea, double maxArea) {
            return isFinite(areaPx) && isFinite(minArea) && isFinite(maxArea)
                    && minArea >= 0 && minArea <= maxArea && areaPx >= minArea && areaPx <= maxArea;
        }

        public static boolean passesCircularity(double circularity, double minCircularity) {
            return isFinite(circularity) && isFinite(minCircularity) && circularity >= minCircularity;
        }

        /** Largest radius (closest) first. Empty if any limit is NaN. */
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

        public static Target nearest(List<Target> targets) {
            Target best = null;
            if (targets == null) return null;
            for (Target t : targets) {
                if (t == null || !isFinite(t.radiusPx) || t.radiusPx <= 0) continue;
                if (best == null || t.radiusPx > best.radiusPx) best = t;
            }
            return best;
        }

        public static double xError(double xPx, double frameWidthPx) {
            if (!isFinite(xPx) || !isFinite(frameWidthPx) || frameWidthPx <= 0) return Double.NaN;
            double half = frameWidthPx / 2.0;
            double e = (xPx - half) / half;
            return Math.max(-1.0, Math.min(1.0, e));
        }

        /** distance = k / radius. k is NaN until calibrated. */
        public static double distanceFromRadius(double radiusPx, double k) {
            if (!isFinite(radiusPx) || radiusPx <= 0 || !isFinite(k) || k <= 0) return Double.NaN;
            return k / radiusPx;
        }

        /** k from one tape-measured distance and the radius seen there. */
        public static double radiusCalibration(double measuredDistance, double radiusPx) {
            if (!isFinite(measuredDistance) || measuredDistance <= 0 || !isFinite(radiusPx) || radiusPx <= 0) return Double.NaN;
            return measuredDistance * radiusPx;
        }

        /** Inches from the point under the camera. */
        public static final class FloorPoint {
            public final double forwardIn, rightIn;

            FloorPoint(double forwardIn, double rightIn) {
                this.forwardIn = forwardIn;
                this.rightIn = rightIn;
            }

            public boolean isValid() {
                return isFinite(forwardIn) && isFinite(rightIn);
            }

            static final FloorPoint INVALID = new FloorPoint(Double.NaN, Double.NaN);
        }

        /**
         * Pixel to floor position for a camera tilted down. NaN until the camera is measured, or above the horizon.
         * Height in inches, tilt in degrees (positive = down), fx / fy / cx / cy in pixels, target height above the floor.
         */
        public static FloorPoint pixelToFloor(double u, double v, double cameraHeightIn, double tiltDownDeg,
                                              double fx, double fy, double cx, double cy, double targetHeightIn) {
            double[] in = {u, v, cameraHeightIn, tiltDownDeg, fx, fy, cx, cy, targetHeightIn};
            for (double d : in) if (!isFinite(d)) return FloorPoint.INVALID;
            if (fx <= 0 || fy <= 0) return FloorPoint.INVALID;
            double drop = cameraHeightIn - targetHeightIn;
            if (drop <= 0) return FloorPoint.INVALID;

            // Ray in the camera frame: right, down, forward (= 1).
            double xr = (u - cx) / fx;
            double yd = (v - cy) / fy;
            double t = Math.toRadians(tiltDownDeg);
            // Rotate by the tilt.
            double forward = Math.cos(t) - yd * Math.sin(t);
            double down = Math.sin(t) + yd * Math.cos(t);
            if (down <= 1e-9) return FloorPoint.INVALID;  // at or above the horizon
            double s = drop / down;
            double f = s * forward;
            if (f <= 0) return FloorPoint.INVALID;          // behind the camera
            return new FloorPoint(f, s * xr);
        }

        /** A ball's radius depends on its row: radius = a + b * y. UNSET = no size filtering. */
        public static final class SizeByRow {
            /** 2 points always fit exactly, so 3 is the least that checks anything. */
            public static final int MIN_SAMPLES = 3;
            public static final SizeByRow UNSET = new SizeByRow(Double.NaN, Double.NaN);

            public final double a, b;

            public SizeByRow(double a, double b) {
                this.a = a;
                this.b = b;
            }

            public boolean isCalibrated() {
                return isFinite(a) && isFinite(b);
            }

            public double expectedRadius(double y) {
                if (!isCalibrated() || !isFinite(y)) return Double.NaN;
                return a + b * y;
            }

            public double relativeDeviation(double y, double radiusPx) {
                double e = expectedRadius(y);
                if (!isFinite(e) || e <= 0 || !isFinite(radiusPx)) return Double.NaN;
                return Math.abs(radiusPx - e) / e;
            }

            /** Off while the model or tolerance is unset. */
            public boolean isDisabled(double relTolerance) {
                return !isCalibrated() || !isFinite(relTolerance) || relTolerance < 0;
            }

            public boolean accepts(double y, double radiusPx, double relTolerance) {
                if (isDisabled(relTolerance)) return true;
                double d = relativeDeviation(y, radiusPx);
                return isFinite(d) && d <= relTolerance;
            }

            /** Least squares. UNSET if there are too few samples or all are on one row. */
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

            private static boolean validSample(double y, double r) {
                return isFinite(y) && isFinite(r) && r > 0;
            }
        }

        /** A blob counts only if seen in N of the last M frames, moving less than maxDistPx per frame. Any NaN = off. */
        public static final class Persistence {
            private static final class Track {
                double x, y;
                final boolean[] hits;
                int head = 0;  // newest frame

                Track(double x, double y, int m) {
                    this.x = x;
                    this.y = y;
                    hits = new boolean[m];
                }

                void push(boolean hit) {
                    head = (head + 1) % hits.length;
                    hits[head] = hit;
                }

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

            /** A changed setting clears the history. */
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

            public boolean isEnabled() {
                return enabled;
            }

            public void reset() {
                tracks.clear();
            }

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

        public static final class Selection {
            public final List<Target> kept;
            /** Best blob before the size and persistence filters; null if none. */
            public final Target bestShape;
            public final int rawCount, badRadius, areaRejects, circularityRejects, sizeRejects, persistenceRejects;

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

            public int filteredCount() {
                return kept.size();
            }

            public static final Selection EMPTY = new Selection(Collections.<Target>emptyList(), null, 0, 0, 0, 0, 0, 0);
        }

        /** Order: area, circularity, size by row, persistence. Each blob is counted at the first filter that rejects it. */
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

        /** NaN equals NaN. */
        public static boolean sameSetting(double a, double b) {
            return (Double.isNaN(a) && Double.isNaN(b)) || a == b;
        }

        private static boolean isFinite(double d) {
            return !Double.isNaN(d) && !Double.isInfinite(d);
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: HARDWARE
    // ════════════════════════════════════════════════════════════════════════

    /**
     * The camera is MONOCHROME: it assumes yellow POLLEN looks brighter than red / blue NECTAR (UNVERIFIED).
     * Not used in a match OpMode. Live view stays off in matches (R704.D).
     */
    public static class ThriftyCam {
        /** UNVERIFIED. */
        public static final String WEBCAM_NAME = "Webcam 1";
        public static final int FRAME_WIDTH = 640, FRAME_HEIGHT = 480;

        /** NaN = unset; nothing is detected until all thresholds are set. */
        public static class Settings {
            // Changing these needs a rebuild:
            /** 0..255. NaN = the camera is not started. */
            public double minBrightness = Double.NaN, maxBrightness = Double.NaN;
            /** Pixels. Any NaN = whole frame. */
            public double roiLeft = Double.NaN, roiTop = Double.NaN, roiRight = Double.NaN, roiBottom = Double.NaN;
            /** Pixels. */
            public int blurSize = 5, erodeSize = 3, dilateSize = 3;
            public boolean drawContours = false;
            /** Tuning only; must stay false in matches (R704.D). */
            public boolean liveView = false;

            // These can change while running:
            /** Pixels at 640x480. NaN = nothing passes. */
            public double minArea = Double.NaN, maxArea = Double.NaN;
            /** 0..1. NaN = nothing passes. */
            public double minCircularity = Double.NaN;
            /** Milliseconds. NaN = auto exposure. */
            public double exposureMs = Double.NaN;
            /** NaN = unchanged. Usually needs manual exposure. */
            public double gain = Double.NaN;
            /** radius = sizeA + sizeB * y, from Tune: V2 Camera. NaN = no size filter. */
            public double sizeA = Double.NaN, sizeB = Double.NaN;
            /** 0.2 = 20%. NaN = no size filter. */
            public double sizeTolerance = Double.NaN;
            /** Any NaN = off. */
            public double persistHits = Double.NaN, persistFrames = Double.NaN, persistMaxDistPx = Double.NaN;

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

            public boolean processorDiffers(Settings o) {
                return !FloorVision.sameSetting(minBrightness, o.minBrightness)
                        || !FloorVision.sameSetting(maxBrightness, o.maxBrightness)
                        || !FloorVision.sameSetting(roiLeft, o.roiLeft) || !FloorVision.sameSetting(roiTop, o.roiTop)
                        || !FloorVision.sameSetting(roiRight, o.roiRight) || !FloorVision.sameSetting(roiBottom, o.roiBottom)
                        || blurSize != o.blurSize || erodeSize != o.erodeSize || dilateSize != o.dilateSize
                        || drawContours != o.drawContours || liveView != o.liveView;
            }
        }

        public enum Status { NOT_CONFIGURED, BRIGHTNESS_UNSET, STARTING, STREAMING, DISABLED, ERROR, CLOSED }

        private final Settings settings;     // live, read every update()
        private final Settings built;        // what the processor was built with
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

        /** Never throws for a missing camera; the status says NOT_CONFIGURED. */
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

        private static ImageRegion roi(Settings s) {
            double l = s.roiLeft, t = s.roiTop, r = s.roiRight, b = s.roiBottom;
            if (Double.isNaN(l) || Double.isNaN(t) || Double.isNaN(r) || Double.isNaN(b)) return ImageRegion.entireFrame();
            int li = clamp((int) Math.round(l), 0, FRAME_WIDTH), ri = clamp((int) Math.round(r), 0, FRAME_WIDTH);
            int ti = clamp((int) Math.round(t), 0, FRAME_HEIGHT), bi = clamp((int) Math.round(b), 0, FRAME_HEIGHT);
            if (ri <= li || bi <= ti) return ImageRegion.entireFrame();
            return ImageRegion.asImageCoordinates(li, ti, ri, bi);
        }

        private static int clamp(int v, int lo, int hi) {
            return Math.max(lo, Math.min(hi, v));
        }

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

        private void clearResults() {
            pollen = Collections.emptyList();
            selection = FloorVision.Selection.EMPTY;
            persistence.reset();
        }

        public FloorVision.SizeByRow getSizeModel() {
            return new FloorVision.SizeByRow(settings.sizeA, settings.sizeB);
        }

        public boolean isSizeFilterOn() {
            return !getSizeModel().isDisabled(settings.sizeTolerance);
        }

        public boolean isPersistenceOn() {
            return persistence.isEnabled();
        }

        public int getRawCount() {
            return selection.rawCount;
        }

        public int getFilteredCount() {
            return selection.filteredCount();
        }

        public FloorVision.Selection getSelection() {
            return selection;
        }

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

        public boolean hasPollen() {
            return !pollen.isEmpty();
        }

        public FloorVision.Target getBestPollen() {
            return FloorVision.nearest(pollen);
        }

        public List<FloorVision.Target> getAllPollen() {
            return pollen;
        }

        public double getFps() {
            if (portal == null || closed) return Double.NaN;
            try {
                return portal.getFps();
            } catch (RuntimeException e) {
                return Double.NaN;
            }
        }

        public Status getStatus() {
            return status;
        }

        public String getDetail() {
            return detail;
        }

        public String getCameraControlNote() {
            return cameraControlNote;
        }

        public boolean needsRebuild() {
            return settings.processorDiffers(built);
        }

        /** Saves CPU while off; the camera keeps streaming. */
        public void setEnabled(boolean on) {
            enabled = on;
            if (portal == null || closed) return;
            try {
                portal.setProcessorEnabled(processor, on);
            } catch (RuntimeException ignored) {
            }
            if (!on) clearResults();
        }

        public void close() {
            if (closed) return;
            closed = true;
            closeQuietly();
            status = Status.CLOSED;
            clearResults();
        }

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
