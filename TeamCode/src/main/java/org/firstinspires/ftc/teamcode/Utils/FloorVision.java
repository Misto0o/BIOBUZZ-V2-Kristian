package org.firstinspires.ftc.teamcode.Utils;

import java.util.ArrayList;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;

/**
 * Pure logic for the floor camera (ThriftyCam, POLLEN by brightness). NO OpenCV, NO hardware imports.
 * Unit-tested on a PC; NOT verified on the robot.
 *
 * Rule for every method: a NaN (unset) setting never lets anything through. Filters return false,
 * math returns NaN. Nothing here invents a robot value; calibration constants are passed in.
 */
public final class FloorVision {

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
