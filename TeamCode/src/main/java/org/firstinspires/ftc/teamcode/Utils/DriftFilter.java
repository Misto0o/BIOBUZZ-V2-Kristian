package org.firstinspires.ftc.teamcode.Utils;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Pinpoint drift filter (review run, Stream 2): a small Kalman filter that estimates how far the
 * Pinpoint position has drifted, using occasional vision (Limelight) positions. Pure logic, no
 * hardware, unit-tested on a PC. NOT verified on the robot and NOT wired into anything.
 *
 * Model, per axis (x and y separately): the Pinpoint reading = true position + drift, and the
 * drift is a slow random walk. Vision reads the true position plus noise.
 *
 *   predict(dt):  P += Q * dt                     (Q = sigma^2, sigma in inches per sqrt(second))
 *   update:       K = P / (P + R)
 *                 drift += K * (pinpoint - vision - drift)
 *                 P = (1 - K) * P
 *   corrected = pinpoint - drift
 *
 * There are NO default tuning values: sigma, R, initial P and the gate are constructor parameters,
 * and the production config (V2Config) holds NaN. Not configured = the Pinpoint value passes
 * through unchanged.
 *
 * Heading is NOT filtered here. MegaTag 2 takes the Pinpoint heading as an input, so its pose
 * cannot tell us anything independent about heading drift (see Utils/README.md).
 *
 * Nested: AxisFilter, PoseFilter (x + y with the "is this vision reading usable" checks), Config,
 * V2Config, and the drift-logger statistics (WindowAverager, RunningStats, randomWalkSigma:
 * corrected for window averaging, with randomWalkSigmaRaw / lagSigma as the uncorrected values).
 */
public final class DriftFilter {

    private DriftFilter() {}

    static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    static boolean positive(double v) {
        return finite(v) && v > 0;
    }

    public enum UpdateResult {
        /** The vision reading was used. */
        APPLIED,
        /** sigma, R or initial P is unset: the filter is a pass-through. */
        NOT_CONFIGURED,
        /** A value passed in was NaN / infinite (or a variance was not > 0). */
        BAD_INPUT,
        /** The gate is NaN (or not > 0): every update is rejected. */
        GATE_UNSET,
        /** |innovation| > gate * sqrt(P + R): rejected as an outlier. */
        OUTLIER,
        /** maxAgeSec, maxSpeedInPerSec or maxOmegaDps is NaN: every update is rejected (PoseFilter only). */
        LIMITS_UNSET,
        /** The vision reading is older than maxAgeSec (PoseFilter only). */
        TOO_OLD,
        /** The robot is driving faster than maxSpeedInPerSec (PoseFilter only). */
        MOVING,
        /** The robot is turning faster than maxOmegaDps (PoseFilter only). */
        ROTATING
    }

    // ─────────────────────────────────────────────────────────────────────────

    /** Drift filter for ONE axis. */
    public static final class AxisFilter {

        private final double q;        // sigma^2, units^2 per second
        private final double sigma;
        private final double r;        // default measurement variance
        private final double p0;
        private final double gate;

        private double drift = 0.0;
        private double p;
        private double lastInnovation = Double.NaN;
        private double lastGain = Double.NaN;
        private int applied = 0, rejected = 0;

        /**
         * @param sigmaPerSqrtSec random-walk size of the drift, units per sqrt(second), >= 0. NaN = unset
         * @param measurementVariance default vision variance R, units^2, > 0. NaN = unset
         * @param initialVariance P at start and after reset(), units^2, > 0 (never 0). NaN = unset
         * @param gate reject an update if |innovation| > gate * sqrt(P + R). NaN = every update rejected
         * @throws IllegalArgumentException if a value is set but out of range (NaN is always allowed)
         */
        public AxisFilter(double sigmaPerSqrtSec, double measurementVariance, double initialVariance, double gate) {
            if (!Double.isNaN(sigmaPerSqrtSec) && (Double.isInfinite(sigmaPerSqrtSec) || sigmaPerSqrtSec < 0)) {
                throw new IllegalArgumentException("sigma must be NaN (unset) or finite >= 0, got " + sigmaPerSqrtSec);
            }
            if (!Double.isNaN(measurementVariance) && !positive(measurementVariance)) {
                throw new IllegalArgumentException("R must be NaN (unset) or finite > 0, got " + measurementVariance);
            }
            if (!Double.isNaN(initialVariance) && !positive(initialVariance)) {
                throw new IllegalArgumentException("initial P must be NaN (unset) or finite > 0, got " + initialVariance);
            }
            if (!Double.isNaN(gate) && !positive(gate)) {
                throw new IllegalArgumentException("gate must be NaN (unset) or finite > 0, got " + gate);
            }
            this.sigma = sigmaPerSqrtSec;
            this.q = sigmaPerSqrtSec * sigmaPerSqrtSec;
            this.r = measurementVariance;
            this.p0 = initialVariance;
            this.gate = gate;
            this.p = initialVariance;
        }

        /** True when sigma, R and initial P are all set. (The gate is separate: unset = updates rejected.) */
        public boolean isConfigured() {
            return finite(sigma) && finite(r) && finite(p0);
        }

        /** Time passes: the drift becomes less certain. Does nothing if not configured or dt is not > 0. */
        public void predict(double dtSec) {
            if (!isConfigured() || !positive(dtSec)) return;
            double next = p + q * dtSec;
            if (finite(next)) p = next;
        }

        /** Same as {@link #update(double, double, double)} with the constructor's R. */
        public UpdateResult update(double pinpointValue, double visionValue) {
            return update(pinpointValue, visionValue, r);
        }

        /**
         * Uses one vision reading taken at (about) the same time as pinpointValue.
         * @param measurementVariance this reading's variance R, units^2, > 0
         */
        public UpdateResult update(double pinpointValue, double visionValue, double measurementVariance) {
            UpdateResult check = check(pinpointValue, visionValue, measurementVariance);
            if (check != UpdateResult.APPLIED) {
                if (check != UpdateResult.NOT_CONFIGURED) rejected++;
                return check;
            }
            double innovation = pinpointValue - visionValue - drift;
            double k = p / (p + measurementVariance);
            drift += k * innovation;
            // (1 - K) * P written as P * R / (P + R): the same value, and it can never go negative.
            p = p * measurementVariance / (p + measurementVariance);
            lastInnovation = innovation;
            lastGain = k;
            applied++;
            return UpdateResult.APPLIED;
        }

        /** What update() would return, without changing anything. APPLIED = it would be used. */
        public UpdateResult check(double pinpointValue, double visionValue, double measurementVariance) {
            if (!isConfigured()) return UpdateResult.NOT_CONFIGURED;
            if (!finite(pinpointValue) || !finite(visionValue) || !positive(measurementVariance)) {
                return UpdateResult.BAD_INPUT;
            }
            if (!positive(gate)) return UpdateResult.GATE_UNSET;
            double innovation = pinpointValue - visionValue - drift;
            if (Math.abs(innovation) > gate * Math.sqrt(p + measurementVariance)) return UpdateResult.OUTLIER;
            return UpdateResult.APPLIED;
        }

        /** Drift back to 0 and P back to the initial uncertainty (e.g. after the Dpad Up corner reset). */
        public void reset() {
            drift = 0.0;
            p = p0;
            lastInnovation = Double.NaN;
            lastGain = Double.NaN;
        }

        /** pinpointValue - drift. Not configured: pinpointValue unchanged. */
        public double getCorrected(double pinpointValue) {
            if (!isConfigured()) return pinpointValue;
            return pinpointValue - drift;
        }

        /** Estimated drift (Pinpoint minus truth). 0 when not configured. */
        public double getDrift() { return drift; }
        /** Variance of the drift estimate, P. NaN when not configured. */
        public double getVariance() { return p; }
        /** sqrt(P), in the axis units. NaN when not configured. */
        public double getStdDev() { return Math.sqrt(p); }
        public double getLastInnovation() { return lastInnovation; }
        public double getLastGain() { return lastGain; }
        public int getAppliedCount() { return applied; }
        public int getRejectedCount() { return rejected; }
    }

    // ─────────────────────────────────────────────────────────────────────────

    /** Settings for PoseFilter. All UNVERIFIED; NaN = unset. */
    public static final class Config {
        /** Drift random-walk size per axis, inches per sqrt(second). From "Tune: V2 Drift Logger". */
        public double sigmaXInPerSqrtSec = Double.NaN, sigmaYInPerSqrtSec = Double.NaN;
        /** Vision variance per axis, inches^2. From "Tune: V2 Drift Logger". */
        public double rXIn2 = Double.NaN, rYIn2 = Double.NaN;
        /** Initial drift variance, inches^2 (must be > 0). */
        public double initialVarianceIn2 = Double.NaN;
        /** Innovation gate, in standard deviations. NaN = every update rejected. */
        public double gate = Double.NaN;
        /** Oldest vision reading that may be used, seconds. NaN = every update rejected. */
        public double maxAgeSec = Double.NaN;
        /** Vision is only used below this robot speed, in/s. NaN = every update rejected. */
        public double maxSpeedInPerSec = Double.NaN;
        /** Vision is only used below this turn rate, deg/s. NaN = every update rejected. */
        public double maxOmegaDps = Double.NaN;
    }

    /** Production settings for V2: all placeholders, so the filter is a pass-through. */
    public static final class V2Config {
        private V2Config() {}

        public static final double SIGMA_X_IN_PER_SQRT_SEC = Double.NaN; // UNVERIFIED (Q line of the drift logger)
        public static final double SIGMA_Y_IN_PER_SQRT_SEC = Double.NaN; // UNVERIFIED
        public static final double R_X_IN2 = Double.NaN;                 // UNVERIFIED (R line of the drift logger)
        public static final double R_Y_IN2 = Double.NaN;                 // UNVERIFIED
        public static final double INITIAL_VARIANCE_IN2 = Double.NaN;    // UNVERIFIED (P0)
        public static final double GATE = Double.NaN;                    // UNVERIFIED
        public static final double MAX_AGE_SEC = Double.NaN;             // UNVERIFIED
        public static final double MAX_SPEED_IN_PER_SEC = Double.NaN;    // UNVERIFIED
        public static final double MAX_OMEGA_DPS = Double.NaN;           // UNVERIFIED

        public static Config create() {
            Config c = new Config();
            c.sigmaXInPerSqrtSec = SIGMA_X_IN_PER_SQRT_SEC;
            c.sigmaYInPerSqrtSec = SIGMA_Y_IN_PER_SQRT_SEC;
            c.rXIn2 = R_X_IN2;
            c.rYIn2 = R_Y_IN2;
            c.initialVarianceIn2 = INITIAL_VARIANCE_IN2;
            c.gate = GATE;
            c.maxAgeSec = MAX_AGE_SEC;
            c.maxSpeedInPerSec = MAX_SPEED_IN_PER_SEC;
            c.maxOmegaDps = MAX_OMEGA_DPS;
            return c;
        }
    }

    /**
     * X and Y drift filters together, plus the checks that decide whether a vision reading may be
     * used at all (age, robot speed, turn rate). A reading is used for both axes or for neither.
     */
    public static final class PoseFilter {

        private final AxisFilter x, y;
        private final double rX, rY, maxAgeSec, maxSpeed, maxOmega;
        private UpdateResult lastResult = null;

        /** @throws IllegalArgumentException if c is null or a set value is out of range */
        public PoseFilter(Config c) {
            if (c == null) throw new IllegalArgumentException("config must not be null");
            x = new AxisFilter(c.sigmaXInPerSqrtSec, c.rXIn2, c.initialVarianceIn2, c.gate);
            y = new AxisFilter(c.sigmaYInPerSqrtSec, c.rYIn2, c.initialVarianceIn2, c.gate);
            rX = c.rXIn2;
            rY = c.rYIn2;
            maxAgeSec = checkLimit(c.maxAgeSec, "maxAgeSec");
            maxSpeed = checkLimit(c.maxSpeedInPerSec, "maxSpeedInPerSec");
            maxOmega = checkLimit(c.maxOmegaDps, "maxOmegaDps");
        }

        private static double checkLimit(double v, String name) {
            if (!Double.isNaN(v) && (Double.isInfinite(v) || v < 0)) {
                throw new IllegalArgumentException(name + " must be NaN (unset) or finite >= 0, got " + v);
            }
            return v;
        }

        /** Both axes configured. Otherwise getCorrectedX / Y return the Pinpoint value unchanged. */
        public boolean isConfigured() { return x.isConfigured() && y.isConfigured(); }

        /** Call every loop with the loop time. */
        public void predict(double dtSec) {
            if (!isConfigured()) return;
            x.predict(dtSec);
            y.predict(dtSec);
        }

        /** Uses the config's R for both axes. See the full overload. */
        public UpdateResult update(double pinX, double pinY, double visionX, double visionY,
                                   double visionAgeSec, double speedInPerSec, double omegaDps) {
            return update(pinX, pinY, visionX, visionY, rX, rY, visionAgeSec, speedInPerSec, omegaDps);
        }

        /**
         * Call ONLY when a new vision position exists. Order of checks (first match wins):
         * NOT_CONFIGURED, BAD_INPUT, LIMITS_UNSET, TOO_OLD, MOVING, ROTATING, GATE_UNSET, OUTLIER, APPLIED.
         *
         * @param visionAgeSec how old the vision reading is, seconds
         * @param speedInPerSec robot speed now (hypot of the field velocity), in/s
         * @param omegaDps robot turn rate now, deg/s (the sign does not matter)
         */
        public UpdateResult update(double pinX, double pinY, double visionX, double visionY,
                                   double varXIn2, double varYIn2,
                                   double visionAgeSec, double speedInPerSec, double omegaDps) {
            lastResult = decide(pinX, pinY, visionX, visionY, varXIn2, varYIn2, visionAgeSec, speedInPerSec, omegaDps);
            if (lastResult == UpdateResult.APPLIED) {
                x.update(pinX, visionX, varXIn2);
                y.update(pinY, visionY, varYIn2);
            }
            return lastResult;
        }

        private UpdateResult decide(double pinX, double pinY, double visionX, double visionY,
                                    double varX, double varY, double age, double speed, double omega) {
            if (!isConfigured()) return UpdateResult.NOT_CONFIGURED;
            if (!finite(pinX) || !finite(pinY) || !finite(visionX) || !finite(visionY)
                    || !positive(varX) || !positive(varY)
                    || !finite(age) || !finite(speed) || !finite(omega)) {
                return UpdateResult.BAD_INPUT;
            }
            if (Double.isNaN(maxAgeSec) || Double.isNaN(maxSpeed) || Double.isNaN(maxOmega)) {
                return UpdateResult.LIMITS_UNSET;
            }
            if (age < 0 || age > maxAgeSec) return UpdateResult.TOO_OLD;
            if (Math.abs(speed) > maxSpeed) return UpdateResult.MOVING;
            if (Math.abs(omega) > maxOmega) return UpdateResult.ROTATING;
            UpdateResult cx = x.check(pinX, visionX, varX);
            if (cx != UpdateResult.APPLIED) return cx;
            return y.check(pinY, visionY, varY);
        }

        /**
         * For the Dpad Up corner reset: the Pinpoint was just set to a known pose, so the drift is 0
         * again and the uncertainty goes back to the initial value.
         */
        public void reset() {
            x.reset();
            y.reset();
            lastResult = null;
        }

        public double getCorrectedX(double pinX) { return x.getCorrected(pinX); }
        public double getCorrectedY(double pinY) { return y.getCorrected(pinY); }
        public AxisFilter getX() { return x; }
        public AxisFilter getY() { return y; }
        /** Result of the last update() call, or null if none since construction / reset. */
        public UpdateResult getLastResult() { return lastResult; }
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Drift-logger statistics (used by tuning/V2DriftLogger)
    // ─────────────────────────────────────────────────────────────────────────

    /** Averages samples over fixed time windows (e.g. 1 s) and keeps the list of window means. */
    public static final class WindowAverager {

        private final double windowSec;
        private final int maxWindows;
        private final List<Double> means = new ArrayList<>();
        private double windowStart = Double.NaN;
        private double sum = 0;
        private int n = 0;

        /**
         * @param windowSec window length, seconds, > 0
         * @param maxWindows stop storing after this many windows (memory bound), > 0
         */
        public WindowAverager(double windowSec, int maxWindows) {
            if (!positive(windowSec)) throw new IllegalArgumentException("windowSec must be finite > 0");
            if (maxWindows <= 0) throw new IllegalArgumentException("maxWindows must be > 0");
            this.windowSec = windowSec;
            this.maxWindows = maxWindows;
        }

        /** Adds one sample. NaN / infinite values or times are ignored. A long gap just leaves windows out. */
        public void add(double value, double nowSec) {
            if (!finite(value) || !finite(nowSec)) return;
            if (Double.isNaN(windowStart)) windowStart = nowSec;
            if (nowSec - windowStart >= windowSec) {
                if (n > 0 && means.size() < maxWindows) means.add(sum / n);
                sum = 0;
                n = 0;
                windowStart = nowSec;
            }
            sum += value;
            n++;
        }

        public void reset() {
            means.clear();
            windowStart = Double.NaN;
            sum = 0;
            n = 0;
        }

        public int windowCount() { return means.size(); }
        public boolean isFull() { return means.size() >= maxWindows; }
        public double getWindowSec() { return windowSec; }

        public double[] means() {
            double[] out = new double[means.size()];
            for (int i = 0; i < out.length; i++) out[i] = means.get(i);
            return out;
        }
    }

    /** Lags (in windows) used by randomWalkSigma. An algorithm choice, not a robot value. */
    public static final int[] LAGS = { 1, 2, 4, 8 };
    /** A lag is only used when it has at least this many differences. An algorithm choice. */
    public static final int MIN_DIFFS_PER_LAG = 8;

    /**
     * Random-walk size of a stationary sensor, in units per sqrt(second), from its window means,
     * CORRECTED for the window averaging (fix run, Fix 1). This is the value to paste.
     *
     * For each lag k in LAGS: {@link #lagSigmaCorrected}. The result is the average over the lags
     * that have at least MIN_DIFFS_PER_LAG differences. NaN if no lag has enough data or an input
     * is invalid.
     *
     * RMS (about zero) is used on purpose: a steady creep in one direction also counts as drift.
     */
    public static double randomWalkSigma(double[] windowMeans, double windowSec) {
        return averageOverLags(windowMeans, windowSec, true);
    }

    /**
     * The same average WITHOUT the window-averaging correction (what randomWalkSigma returned
     * before the fix run). Reads low; kept for comparison only.
     */
    public static double randomWalkSigmaRaw(double[] windowMeans, double windowSec) {
        return averageOverLags(windowMeans, windowSec, false);
    }

    private static double averageOverLags(double[] windowMeans, double windowSec, boolean corrected) {
        if (windowMeans == null || !positive(windowSec)) return Double.NaN;
        double total = 0;
        int used = 0;
        for (int k : LAGS) {
            double s = corrected ? lagSigmaCorrected(windowMeans, windowSec, k) : lagSigma(windowMeans, windowSec, k);
            if (finite(s)) {
                total += s;
                used++;
            }
        }
        return used == 0 ? Double.NaN : total / used;
    }

    /**
     * One lag's RAW estimate: the RMS of the differences m[i + lag] - m[i], divided by
     * sqrt(lag * windowSec) (a random walk's spread grows with the square root of time).
     * NaN if there are fewer than MIN_DIFFS_PER_LAG differences.
     *
     * Reads LOW by the factor {@link #windowAverageBias}: the values are window AVERAGES, not
     * point samples, and averaging removes part of the walk.
     */
    public static double lagSigma(double[] windowMeans, double windowSec, int lag) {
        if (windowMeans == null || !positive(windowSec) || lag <= 0) return Double.NaN;
        int count = windowMeans.length - lag;
        if (count < MIN_DIFFS_PER_LAG) return Double.NaN;
        double sumSq = 0;
        for (int i = 0; i < count; i++) {
            double d = windowMeans[i + lag] - windowMeans[i];
            if (!finite(d)) return Double.NaN;
            sumSq += d * d;
        }
        return Math.sqrt(sumSq / count) / Math.sqrt(lag * windowSec);
    }

    /**
     * How low lagSigma reads for a random walk: sqrt(1 - 1 / (3 * lag)).
     *
     * Why: for a random walk averaged over equal windows of width w, two window means that are
     * `lag` windows apart differ with variance sigma^2 * w * (lag - 1/3), not sigma^2 * w * lag.
     * Checked by seeded simulation in DriftFilterTest (it is OUR correction; the article this
     * method came from could not be fetched). It assumes many samples per window (a loop much
     * faster than the window) and back-to-back windows of equal width. NaN if lag <= 0.
     */
    public static double windowAverageBias(int lag) {
        if (lag <= 0) return Double.NaN;
        return Math.sqrt(1.0 - 1.0 / (3.0 * lag));
    }

    /** One lag's estimate with the window-averaging bias removed: lagSigma / windowAverageBias(lag). */
    public static double lagSigmaCorrected(double[] windowMeans, double windowSec, int lag) {
        return lagSigma(windowMeans, windowSec, lag) / windowAverageBias(lag);
    }

    /** Running count, mean and sample variance (Welford). NaN / infinite samples are ignored. */
    public static final class RunningStats {
        private int n = 0;
        private double mean = 0, m2 = 0;

        public void add(double v) {
            if (!finite(v)) return;
            n++;
            double d = v - mean;
            mean += d / n;
            m2 += d * (v - mean);
        }

        public void reset() {
            n = 0;
            mean = 0;
            m2 = 0;
        }

        public int count() { return n; }
        /** NaN with no samples. */
        public double mean() { return n == 0 ? Double.NaN : mean; }
        /** Sample variance (n - 1). NaN with fewer than 2 samples. */
        public double variance() { return n < 2 ? Double.NaN : m2 / (n - 1); }
        public double stdDev() { return Math.sqrt(variance()); }
    }

    /** Lines to paste into DriftFilter.V2Config. NaN prints as Double.NaN. */
    public static List<String> pasteLines(double sigmaX, double sigmaY, double rX, double rY) {
        List<String> out = new ArrayList<>();
        out.add("// Utils/DriftFilter.java, V2Config:");
        out.add("public static final double SIGMA_X_IN_PER_SQRT_SEC = " + num(sigmaX) + ";  // Q");
        out.add("public static final double SIGMA_Y_IN_PER_SQRT_SEC = " + num(sigmaY) + ";  // Q");
        out.add("public static final double R_X_IN2 = " + num(rX) + ";  // R");
        out.add("public static final double R_Y_IN2 = " + num(rY) + ";  // R");
        return out;
    }

    static String num(double v) {
        if (!finite(v)) return "Double.NaN";
        return String.format(Locale.US, "%.6f", v);
    }
}
