package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.HiveTargets;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretAim;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * DRIVE LOGIC (localization and drive)
 *
 * Pinpoint drift filter (DriftFilter), shoot-on-the-move aiming math (MovingShot) and the
 * field-centric stick math used only by the field-centric comparison test (FieldCentricMath).
 * Pure logic, no hardware imports, unit-tested on a PC. NOT verified on the robot.
 *
 * Merged (no behavior change) from Utils/DriftFilter.java, Utils/MovingShot.java and
 * Utils/FieldCentricMath.java. Each is kept, unchanged and with the same name, as a public
 * static nested class (DriveLogic.DriftFilter, DriveLogic.MovingShot, DriveLogic.FieldCentricMath).
 * Search for a banner title ("DRIFT FILTER", "MOVING SHOT", "FIELD CENTRIC MATH") to jump.
 */
public final class DriveLogic {

    /** Not instantiable: a holder for the nested classes below. */
    private DriveLogic() {}

    // ════════════════════════════════════════════════════════════════════════
    // DRIFT FILTER   (was Utils/DriftFilter.java)
    // ════════════════════════════════════════════════════════════════════════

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
    public static final class DriftFilter {

        /** Not instantiable: static members only. */
        private DriftFilter() {}

        /** True if v is neither NaN nor infinite. */
        static boolean finite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }

        /** True if v is finite and > 0. */
        static boolean positive(double v) {
            return finite(v) && v > 0;
        }

        /** What happened to one vision reading passed to the filter. */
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
            /** Last innovation (pinpoint - vision - drift), inches. */
            public double getLastInnovation() { return lastInnovation; }
            /** Last Kalman gain K. */
            public double getLastGain() { return lastGain; }
            /** Number of vision readings applied. */
            public int getAppliedCount() { return applied; }
            /** Number of vision readings rejected. */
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
            /** Not instantiable: static members only. */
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

            /** A Config filled from the V2Config constants. */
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

            /** Checks a limit: NaN (unset) or finite >= 0. */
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

            /** Decides whether a vision reading may be used (configured, finite, within the limits). */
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

            /** Pinpoint x with the estimated x drift removed. */
            public double getCorrectedX(double pinX) { return x.getCorrected(pinX); }
            /** Pinpoint y with the estimated y drift removed. */
            public double getCorrectedY(double pinY) { return y.getCorrected(pinY); }
            /** The x-axis filter. */
            public AxisFilter getX() { return x; }
            /** The y-axis filter. */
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

            /** Forgets every window and the window in progress. */
            public void reset() {
                means.clear();
                windowStart = Double.NaN;
                sum = 0;
                n = 0;
            }

            /** Number of finished windows stored. */
            public int windowCount() { return means.size(); }
            /** True once maxWindows windows are stored. */
            public boolean isFull() { return means.size() >= maxWindows; }
            /** Window length, seconds. */
            public double getWindowSec() { return windowSec; }

            /** The finished window means, oldest first. */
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

        /** Average of the per-lag sigma estimates (corrected or not); NaN if none can be computed. */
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

            /** Adds a sample (NaN / infinite samples are ignored). */
            public void add(double v) {
                if (!finite(v)) return;
                n++;
                double d = v - mean;
                mean += d / n;
                m2 += d * (v - mean);
            }

            /** Forgets every sample. */
            public void reset() {
                n = 0;
                mean = 0;
                m2 = 0;
            }

            /** Number of samples added. */
            public int count() { return n; }
            /** NaN with no samples. */
            public double mean() { return n == 0 ? Double.NaN : mean; }
            /** Sample variance (n - 1). NaN with fewer than 2 samples. */
            public double variance() { return n < 2 ? Double.NaN : m2 / (n - 1); }
            /** Standard deviation (square root of the variance). */
            public double stdDev() { return Math.sqrt(variance()); }
        }

        /** Lines to paste into DriftFilter.V2Config. NaN prints as Double.NaN. */
        public static List<String> pasteLines(double sigmaX, double sigmaY, double rX, double rY) {
            List<String> out = new ArrayList<>();
            out.add("// Utils/DriveLogic.java, DriftFilter.V2Config:");
            out.add("public static final double SIGMA_X_IN_PER_SQRT_SEC = " + num(sigmaX) + ";  // Q");
            out.add("public static final double SIGMA_Y_IN_PER_SQRT_SEC = " + num(sigmaY) + ";  // Q");
            out.add("public static final double R_X_IN2 = " + num(rX) + ";  // R");
            out.add("public static final double R_Y_IN2 = " + num(rY) + ";  // R");
            return out;
        }

        /** Java constant text for a paste line: "Double.NaN" for NaN/infinite, else 6 decimals. */
        static String num(double v) {
            if (!finite(v)) return "Double.NaN";
            return String.format(Locale.US, "%.6f", v);
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // MOVING SHOT   (was Utils/MovingShot.java)
    // ════════════════════════════════════════════════════════════════════════

    /**
     * V2 shoot-on-the-move (SOTM) aiming: where to aim, and what distance to use for the flywheel /
     * hood tables, while the robot is driving. Pure logic, no hardware, unit-tested on a PC.
     * NOT verified on the robot and NOT wired into any OpMode.
     *
     * Idea: a ball keeps the robot's velocity when it leaves the shooter. So instead of the real
     * target we aim at a "virtual target" = target - (pivot velocity x ball travel time).
     *
     * Nested: Config, V2Config (production placeholders, all NaN / off), Inputs, Result, Status,
     * TurretFeasibility, VelocityEstimator. No static mutable state: every call gets its inputs.
     *
     * Conventions (same as TurretAim): field inches, heading degrees CCW positive, 0 = +x;
     * pivot offset in the robot frame (forward, left); velocities in the FIELD frame, in/s;
     * angular velocity in deg/s, CCW positive.
     */
    public static final class MovingShot {

        /** Not instantiable: static members only. */
        private MovingShot() {}

        /** Fixed number of refinement passes for the virtual target (an algorithm constant, not a robot value). */
        public static final int ITERATIONS = 5;

        /** Moving-shot status: whether the moving aim is used, and why not. */
        public enum Status {
            /** Enable flag off: static aim. */
            DISABLED,
            /** Pose, pivot offset or target is NaN / unset: there is NO aim at all (aim and distances NaN). */
            NO_STATIC_AIM,
            /** latencySec or maxSpeedInPerSec is NaN (or invalid): static aim. */
            CONFIG_UNSET,
            /** A velocity input is NaN / infinite: static aim. */
            NO_VELOCITY,
            /** Robot speed is above maxSpeedInPerSec: static aim. */
            TOO_FAST,
            /** Travel-time table is null or has no points: static aim. */
            TABLE_EMPTY,
            /** The table gave a negative or non-finite travel time, or the result was not finite: static aim. */
            BAD_TRAVEL_TIME,
            /** Virtual target in use. */
            OK
        }

        /** Whether the turret can turn fast enough to follow the moving aim. */
        public enum TurretFeasibility {
            /** maxTurretRateDps is NaN: not checked. */
            RATE_UNSET,
            /** No rate could be computed (no aim, no velocity, or the aim point is on the pivot). */
            NO_DATA,
            /** |required turret rate| <= maxTurretRateDps. */
            OK,
            /** The turret would have to turn faster than maxTurretRateDps to stay on the aim point. */
            TOO_FAST
        }

        /** Settings. All UNVERIFIED; NaN = unset = that feature is off. */
        public static final class Config {
            /** Master switch. Default off. */
            public boolean enabled = false;
            /**
             * Seconds between the pose reading and the ball leaving (sensor + loop + turret + feed delay).
             * The pose is predicted this far ahead. NaN = unset = SOTM off. 0 is a valid "no lead".
             */
            public double latencySec = Double.NaN;
            /** Above this robot speed (in/s) SOTM is not used. NaN = unset = SOTM off. */
            public double maxSpeedInPerSec = Double.NaN;
            /** Fastest the turret can turn (deg/s), for the feasibility status only. NaN = not checked. */
            public double maxTurretRateDps = Double.NaN;
        }

        /**
         * Production settings for V2. Everything is a placeholder: SOTM stays off until all are set.
         * The travel-time table is filled the same way as ShotTables (distance in -> seconds).
         */
        public static final class V2Config {
            /** Not instantiable: static members only. */
            private V2Config() {}

            /** Default-off switch. Flip only after the values below are measured. */
            public static final boolean ENABLED = false;
            public static final double LATENCY_SEC = Double.NaN;          // UNVERIFIED; NaN = SOTM off
            public static final double MAX_SOTM_SPEED_IN_PER_SEC = Double.NaN; // UNVERIFIED; NaN = SOTM off
            public static final double MAX_TURRET_RATE_DPS = Double.NaN;  // UNVERIFIED; NaN = not checked
            /** Low-pass time constant for VelocityEstimator, seconds. UNVERIFIED; NaN = estimator gives NaN. */
            public static final double VELOCITY_FILTER_TAU_SEC = Double.NaN;

            /** A Config filled from the V2Config constants. */
            public static Config create() {
                Config c = new Config();
                c.enabled = ENABLED;
                c.latencySec = LATENCY_SEC;
                c.maxSpeedInPerSec = MAX_SOTM_SPEED_IN_PER_SEC;
                c.maxTurretRateDps = MAX_TURRET_RATE_DPS;
                return c;
            }

            /** Ball travel time (s) by distance (in). Paste lines like: t.addPoint(distIn, seconds); */
            public static void loadTravelTime(DistanceTable t) {
                // Points to be measured on V2. Empty = SOTM off (TABLE_EMPTY).
            }
        }

        /** One loop's inputs. Fill every field each loop. NaN anywhere = static fallback (or no aim). */
        public static final class Inputs {
            public double robotX = Double.NaN, robotY = Double.NaN, headingDeg = Double.NaN;
            /** Field-frame velocity of the tracking point, in/s. */
            public double velXInPerSec = Double.NaN, velYInPerSec = Double.NaN;
            /** Angular velocity, deg/s, CCW positive. */
            public double omegaDps = Double.NaN;
            /** Turret pivot offset from the tracking point, robot frame, inches. */
            public double pivotForwardIn = Double.NaN, pivotLeftIn = Double.NaN;
            /** The real target point (the up CELL), field inches. NaN = no target. */
            public double targetX = Double.NaN, targetY = Double.NaN;

            /** Sets the target from this alliance's up CELL; NaN if that CELL's point is unset. */
            public void setTarget(HiveTargets hive, Aliance alliance) {
                if (hive == null) throw new IllegalArgumentException("hive must not be null");
                HiveTargets.Target t = hive.getTarget(alliance);
                targetX = t.isPresent() ? t.x() : Double.NaN;
                targetY = t.isPresent() ? t.y() : Double.NaN;
            }
        }

        /** Moving-shot result: aim point, distances, aim angle, travel time and turret rate check. */
        public static final class Result {
            public final Status status;
            /** Point to aim at, field inches: the virtual target when OK, else the real target; NaN if no aim. */
            public final double aimX, aimY;
            /**
             * Distance to use for the flywheel / hood tables, inches: pivot (at the predicted pose) to the
             * virtual target when OK; the plain static distance otherwise; NaN if no aim.
             */
            public final double effectiveDistanceIn;
            /** Static distance (current pose, real target), inches. NaN if no aim. */
            public final double staticDistanceIn;
            /**
             * Turret angle relative to robot forward (TurretAim convention): for the predicted pose and the
             * virtual target when OK, else for the current pose and the real target. NaN if no aim.
             */
            public final double aimAngleDeg;
            /** Travel time used, seconds. NaN unless OK. */
            public final double travelTimeSec;
            /** How far the last refinement pass moved the virtual target, inches (small = converged). NaN unless OK. */
            public final double residualIn;
            /** Turret rate needed to stay on the aim point, deg/s (CCW positive). NaN if unknown. */
            public final double requiredTurretRateDps;
            public final TurretFeasibility feasibility;

            /** Builds a moving-shot result. */
            Result(Status status, double aimX, double aimY, double effectiveDistanceIn, double staticDistanceIn,
                   double aimAngleDeg, double travelTimeSec, double residualIn,
                   double requiredTurretRateDps, TurretFeasibility feasibility) {
                this.status = status;
                this.aimX = aimX;
                this.aimY = aimY;
                this.effectiveDistanceIn = effectiveDistanceIn;
                this.staticDistanceIn = staticDistanceIn;
                this.aimAngleDeg = aimAngleDeg;
                this.travelTimeSec = travelTimeSec;
                this.residualIn = residualIn;
                this.requiredTurretRateDps = requiredTurretRateDps;
                this.feasibility = feasibility;
            }

            /** True only when the virtual target is in use. */
            public boolean usingLead() { return status == Status.OK; }

            /** Short text for telemetry and test messages. */
            @Override
            public String toString() {
                return "Result{" + status + ", aim=(" + aimX + ", " + aimY + "), dist=" + effectiveDistanceIn
                        + ", angle=" + aimAngleDeg + ", T=" + travelTimeSec + ", turret " + feasibility + "}";
            }
        }

        /**
         * Computes the aim for one loop. Never throws for unset / NaN values.
         * Check order (first match wins): NO_STATIC_AIM, DISABLED, CONFIG_UNSET, NO_VELOCITY, TOO_FAST,
         * TABLE_EMPTY, BAD_TRAVEL_TIME, OK. Every status except OK and NO_STATIC_AIM returns the static
         * aim (TurretAim on the current pose and the real target).
         *
         * @param travelTime distance (in) -> ball travel time (s); null or empty = TABLE_EMPTY
         * @throws IllegalArgumentException if in or config is null
         */
        public static Result compute(Inputs in, Config config, DistanceTable travelTime) {
            if (in == null) throw new IllegalArgumentException("inputs must not be null");
            if (config == null) throw new IllegalArgumentException("config must not be null");

            if (!finite(in.robotX) || !finite(in.robotY) || !finite(in.headingDeg)
                    || !finite(in.pivotForwardIn) || !finite(in.pivotLeftIn)
                    || !finite(in.targetX) || !finite(in.targetY)) {
                return new Result(Status.NO_STATIC_AIM, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                        Double.NaN, Double.NaN, Double.NaN, Double.NaN, feasibility(Double.NaN, config.maxTurretRateDps));
            }
            boolean velOk = finite(in.velXInPerSec) && finite(in.velYInPerSec) && finite(in.omegaDps);

            if (!config.enabled) return staticResult(Status.DISABLED, in, config, velOk);
            if (!finite(config.latencySec) || config.latencySec < 0
                    || !finite(config.maxSpeedInPerSec) || config.maxSpeedInPerSec < 0) {
                return staticResult(Status.CONFIG_UNSET, in, config, velOk);
            }
            if (!velOk) return staticResult(Status.NO_VELOCITY, in, config, false);
            if (Math.hypot(in.velXInPerSec, in.velYInPerSec) > config.maxSpeedInPerSec) {
                return staticResult(Status.TOO_FAST, in, config, true);
            }
            if (travelTime == null || travelTime.isEmpty()) return staticResult(Status.TABLE_EMPTY, in, config, true);

            // 1. Latency lead: where the robot will be when the ball actually leaves.
            double L = config.latencySec;
            double px = in.robotX + in.velXInPerSec * L;
            double py = in.robotY + in.velYInPerSec * L;
            double ph = in.headingDeg + in.omegaDps * L;

            // 2. Pivot position and velocity at that pose: v_pivot = v + omega x r.
            double[] pivot = pivotPoint(px, py, ph, in.pivotForwardIn, in.pivotLeftIn);
            double[] pv = pivotVelocity(in.velXInPerSec, in.velYInPerSec, in.omegaDps, ph,
                    in.pivotForwardIn, in.pivotLeftIn);

            // 3. Virtual target: the travel time depends on the distance to the virtual target, which
            //    depends on the travel time. Refine a fixed number of times, starting at the real target.
            double ax = in.targetX, ay = in.targetY;
            double t = Double.NaN, residual = Double.NaN;
            for (int i = 0; i < ITERATIONS; i++) {
                double d = Math.hypot(ax - pivot[0], ay - pivot[1]);
                t = travelTime.get(d);
                if (!finite(t) || t < 0) return staticResult(Status.BAD_TRAVEL_TIME, in, config, true);
                double nx = in.targetX - pv[0] * t;
                double ny = in.targetY - pv[1] * t;
                residual = Math.hypot(nx - ax, ny - ay);
                ax = nx;
                ay = ny;
            }
            double dist = TurretAim.distanceToTargetIn(px, py, ph, in.pivotForwardIn, in.pivotLeftIn, ax, ay);
            double angle = TurretAim.aimAngleDeg(px, py, ph, in.pivotForwardIn, in.pivotLeftIn, ax, ay);
            if (!finite(ax) || !finite(ay) || !finite(dist) || !finite(angle)) {
                return staticResult(Status.BAD_TRAVEL_TIME, in, config, true);
            }
            double rate = requiredTurretRateDps(pivot[0], pivot[1], pv[0], pv[1], in.omegaDps, ax, ay);
            return new Result(Status.OK, ax, ay, dist, staticDistance(in), angle, t, residual,
                    rate, feasibility(rate, config.maxTurretRateDps));
        }

        /** A result that falls back to the static (not moving) aim, with the given status. */
        private static Result staticResult(Status s, Inputs in, Config config, boolean velOk) {
            double d = staticDistance(in);
            double angle = TurretAim.aimAngleDeg(in.robotX, in.robotY, in.headingDeg,
                    in.pivotForwardIn, in.pivotLeftIn, in.targetX, in.targetY);
            double rate = Double.NaN;
            if (velOk) {
                double[] pivot = pivotPoint(in.robotX, in.robotY, in.headingDeg, in.pivotForwardIn, in.pivotLeftIn);
                double[] pv = pivotVelocity(in.velXInPerSec, in.velYInPerSec, in.omegaDps, in.headingDeg,
                        in.pivotForwardIn, in.pivotLeftIn);
                rate = requiredTurretRateDps(pivot[0], pivot[1], pv[0], pv[1], in.omegaDps, in.targetX, in.targetY);
            }
            return new Result(s, in.targetX, in.targetY, d, d, angle, Double.NaN, Double.NaN,
                    rate, feasibility(rate, config.maxTurretRateDps));
        }

        /** Static distance from the turret pivot to the target, inches. */
        private static double staticDistance(Inputs in) {
            return TurretAim.distanceToTargetIn(in.robotX, in.robotY, in.headingDeg,
                    in.pivotForwardIn, in.pivotLeftIn, in.targetX, in.targetY);
        }

        /** Pivot position in the field: {x, y}. Same formula as TurretAim. */
        public static double[] pivotPoint(double robotX, double robotY, double headingDeg,
                                          double pivotForwardIn, double pivotLeftIn) {
            double h = Math.toRadians(headingDeg);
            return new double[] {
                    robotX + pivotForwardIn * Math.cos(h) - pivotLeftIn * Math.sin(h),
                    robotY + pivotForwardIn * Math.sin(h) + pivotLeftIn * Math.cos(h) };
        }

        /**
         * Pivot velocity in the field: v + omega x r, where r is the pivot offset turned into the field
         * frame. For CCW rotation omega (rad/s), omega x r = omega * (-r.y, r.x). Returns {vx, vy} in/s.
         */
        public static double[] pivotVelocity(double velX, double velY, double omegaDps, double headingDeg,
                                             double pivotForwardIn, double pivotLeftIn) {
            double h = Math.toRadians(headingDeg);
            double rx = pivotForwardIn * Math.cos(h) - pivotLeftIn * Math.sin(h);
            double ry = pivotForwardIn * Math.sin(h) + pivotLeftIn * Math.cos(h);
            double w = Math.toRadians(omegaDps);
            return new double[] { velX - w * ry, velY + w * rx };
        }

        /**
         * Turret rate (deg/s, CCW positive, relative to the robot) needed to keep pointing at a fixed aim
         * point while the pivot moves and the robot turns: rate of the field bearing minus the robot's
         * own turn rate. NaN if an input is not finite or the aim point is on the pivot.
         */
        public static double requiredTurretRateDps(double pivotX, double pivotY, double pivotVelX, double pivotVelY,
                                                   double omegaDps, double aimX, double aimY) {
            double dx = aimX - pivotX, dy = aimY - pivotY;
            double d2 = dx * dx + dy * dy;
            if (!finite(d2) || d2 <= 0 || !finite(pivotVelX) || !finite(pivotVelY) || !finite(omegaDps)) return Double.NaN;
            // Bearing = atan2(dy, dx); the aim point is fixed, so d(dx)/dt = -pivotVelX, d(dy)/dt = -pivotVelY.
            double bearingRateRad = (dx * (-pivotVelY) - dy * (-pivotVelX)) / d2;
            return Math.toDegrees(bearingRateRad) - omegaDps;
        }

        /** RATE_UNSET if max is NaN / not > 0, NO_DATA if the rate is not finite, else OK or TOO_FAST. */
        public static TurretFeasibility feasibility(double requiredRateDps, double maxTurretRateDps) {
            if (!finite(maxTurretRateDps) || maxTurretRateDps <= 0) return TurretFeasibility.RATE_UNSET;
            if (!finite(requiredRateDps)) return TurretFeasibility.NO_DATA;
            return Math.abs(requiredRateDps) <= maxTurretRateDps ? TurretFeasibility.OK : TurretFeasibility.TOO_FAST;
        }

        /**
         * Velocity from pose samples: finite difference, then a first-order low-pass. NaN-safe.
         * Exists because robot/Pinpoint.java (protected) does not expose the Pinpoint's own velocity.
         *
         * - tauSec (low-pass time constant) is a constructor parameter with no default: NaN = not
         *   configured = every output is NaN (so SOTM reports NO_VELOCITY). 0 = no filtering.
         * - A NaN / infinite sample, or time not moving forward, never produces a velocity: a bad sample
         *   resets the estimator (outputs NaN until two good samples); dt <= 0 keeps the last output.
         * - Heading difference is wrapped, so crossing +/-180 does not give a spike.
         * - Call reset() after any pose jump (e.g. the Dpad Up corner reset), or the jump shows up as a
         *   huge velocity for a while.
         */
        public static final class VelocityEstimator {

            private final double tauSec;
            private boolean hasLast = false, hasVel = false;
            private double lastX, lastY, lastHeadingDeg, lastT;
            private double vx = Double.NaN, vy = Double.NaN, omega = Double.NaN;

            /** @throws IllegalArgumentException if tauSec is negative or infinite (NaN is allowed = unset) */
            public VelocityEstimator(double tauSec) {
                if (!Double.isNaN(tauSec) && (Double.isInfinite(tauSec) || tauSec < 0)) {
                    throw new IllegalArgumentException("tauSec must be NaN (unset) or finite >= 0, got " + tauSec);
                }
                this.tauSec = tauSec;
            }

            /** True if the smoothing time constant is set (not NaN). */
            public boolean isConfigured() { return !Double.isNaN(tauSec); }

            /** Feed one pose sample. Call every loop. */
            public void update(double x, double y, double headingDeg, double nowSec) {
                if (!isConfigured()) return;
                if (!finite(x) || !finite(y) || !finite(headingDeg) || !finite(nowSec)) {
                    reset();
                    return;
                }
                if (!hasLast) {
                    store(x, y, headingDeg, nowSec);
                    return;
                }
                double dt = nowSec - lastT;
                if (!(dt > 0)) return; // same or earlier time: no new information
                double rawVx = (x - lastX) / dt;
                double rawVy = (y - lastY) / dt;
                double rawOmega = TurretAim.normalizeDeg(headingDeg - lastHeadingDeg) / dt;
                store(x, y, headingDeg, nowSec);
                if (!finite(rawVx) || !finite(rawVy) || !finite(rawOmega)) return;
                if (!hasVel) {
                    vx = rawVx;
                    vy = rawVy;
                    omega = rawOmega;
                    hasVel = true;
                    return;
                }
                double a = dt / (tauSec + dt); // tau = 0 -> a = 1 (no filtering)
                vx += a * (rawVx - vx);
                vy += a * (rawVy - vy);
                omega += a * (rawOmega - omega);
            }

            /** Forget everything: outputs are NaN until two good samples. */
            public void reset() {
                hasLast = false;
                hasVel = false;
                vx = vy = omega = Double.NaN;
            }

            /** Field-frame velocity, in/s. NaN until known. */
            public double getVelX() { return vx; }
            /** Smoothed field y velocity, inches per second (NaN until known). */
            public double getVelY() { return vy; }
            /** Angular velocity, deg/s, CCW positive. NaN until known. */
            public double getOmegaDps() { return omega; }
            /** hypot(vx, vy), in/s. NaN until known. */
            public double getSpeed() { return hasVel ? Math.hypot(vx, vy) : Double.NaN; }

            /** Remembers the last pose and its time. */
            private void store(double x, double y, double headingDeg, double nowSec) {
                lastX = x;
                lastY = y;
                lastHeadingDeg = headingDeg;
                lastT = nowSec;
                hasLast = true;
            }
        }

        /** True if v is neither NaN nor infinite. */
        static boolean finite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // FIELD CENTRIC MATH   (was Utils/FieldCentricMath.java)
    // ════════════════════════════════════════════════════════════════════════

    /**
     * Field-centric stick math for tuning/V2FieldCentricTest (TUNING ONLY; the match drivetrain stays
     * robot-centric). Pure logic, no hardware, unit-tested on a PC. NOT verified on the robot.
     *
     * Conventions (same as robot/Drivetrain.drive(y, x, rx)): y = forward, x = strafe right,
     * rx = turn right. Heading is in radians, counter-clockwise positive (seen from above), 0 = the
     * direction the robot faced when the heading was zeroed.
     *
     * The stick vector is rotated by the NEGATIVE of the heading (gm0 formula):
     *   rotX = x*cos(-h) - y*sin(-h)
     *   rotY = x*sin(-h) + y*cos(-h)
     * and the result goes into the existing robot-centric drive(rotY, rotX, rx).
     *
     * Safety: a heading, stick or scale that is not finite (NaN = unknown) gives ZERO motion, never a
     * guess.
     */
    public static final class FieldCentricMath {

        /** Not instantiable: static members only. */
        private FieldCentricMath() {}

        /**
         * Rotates the stick vector (x, y) by -headingRad.
         * @return {rotX, rotY}; {0, 0} if any input is NaN or infinite
         */
        public static double[] rotate(double x, double y, double headingRad) {
            if (!finite(x) || !finite(y) || !finite(headingRad)) return new double[]{0.0, 0.0};
            double c = Math.cos(-headingRad);
            double s = Math.sin(-headingRad);
            return new double[]{x * c - y * s, x * s + y * c};
        }

        /**
         * Field-centric command for Drivetrain.drive(y, x, rx), every value multiplied by scale.
         * @return {y, x, rx}; all 0 if the heading, a stick value or the scale is invalid
         */
        public static double[] fieldCentricCommand(double y, double x, double rx, double headingRad, double scale) {
            if (!finite(headingRad) || !finite(y) || !finite(x) || !finite(rx) || !validScale(scale)) {
                return new double[]{0.0, 0.0, 0.0};
            }
            double[] r = rotate(x, y, headingRad);
            return new double[]{r[1] * scale, r[0] * scale, rx * scale};
        }

        /**
         * Robot-centric command for Drivetrain.drive(y, x, rx) (the sticks as they are), scaled.
         * @return {y, x, rx}; all 0 if a stick value or the scale is invalid
         */
        public static double[] robotCentricCommand(double y, double x, double rx, double scale) {
            if (!finite(y) || !finite(x) || !finite(rx) || !validScale(scale)) return new double[]{0.0, 0.0, 0.0};
            return new double[]{y * scale, x * scale, rx * scale};
        }

        /**
         * Heading relative to a zero offset (the "zero heading" button stores the raw heading as the
         * offset; the hardware is never reset), wrapped to (-pi, pi]. NaN if either is not finite.
         */
        public static double zeroedHeadingRad(double rawRad, double offsetRad) {
            if (!finite(rawRad) || !finite(offsetRad)) return Double.NaN;
            return wrapRad(rawRad - offsetRad);
        }

        /** Wraps an angle to (-pi, pi]. NaN / infinite in = NaN out. */
        public static double wrapRad(double a) {
            if (!finite(a)) return Double.NaN;
            double w = a % (2 * Math.PI);           // (-2pi, 2pi)
            if (w <= -Math.PI) w += 2 * Math.PI;
            else if (w > Math.PI) w -= 2 * Math.PI;
            return w;
        }

        /** A usable power scale: finite and in (0, 1]. */
        public static boolean validScale(double s) {
            return finite(s) && s > 0.0 && s <= 1.0;
        }

        /** True if v is neither NaN nor infinite. */
        private static boolean finite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }
    }
}
