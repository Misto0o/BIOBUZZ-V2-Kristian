package org.firstinspires.ftc.teamcode.tuning.throwaway;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriftLogger.DriftStats.RunningStats;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriftLogger.DriftStats.WindowAverager;
import org.firstinspires.ftc.teamcode.Vision.Limelight;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * TUNING ONLY. Measures sensor drift while the robot stands COMPLETELY STILL. Nothing moves. Cross = restart.
 * Q = Pinpoint drift, R = Limelight noise: the numbers a drift filter would need (there is none yet).
 * The Limelight keeps polling after this OpMode ends.
 */
@TeleOp(name = "Tune: V2 Drift Logger", group = "Tuning")
public class V2DriftLogger extends OpMode {
    private static final double WINDOW_SEC = 1.0;
    /** One hour. */
    private static final int MAX_WINDOWS = 3600;

    private boolean pinpointOk = false;
    private String pinpointError = "";
    private boolean started = false;

    private final WindowAverager wx = new WindowAverager(WINDOW_SEC, MAX_WINDOWS);
    private final WindowAverager wy = new WindowAverager(WINDOW_SEC, MAX_WINDOWS);
    private final RunningStats mt2x = new RunningStats(), mt2y = new RunningStats();
    private final RunningStats mt1x = new RunningStats(), mt1y = new RunningStats();
    private long lastFrameStamp = Long.MIN_VALUE;
    private long stalenessMs = -1;
    private int frames = 0;
    private double startX = Double.NaN, startY = Double.NaN;
    private boolean lastCross = false;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        try {
            Pinpoint.INSTANCE.init(hardwareMap); // resets the pose: keep the robot still
            pinpointOk = true;
        } catch (RuntimeException e) {
            pinpointOk = false;
            pinpointError = String.valueOf(e.getMessage());
        }
        Limelight.INSTANCE.initialize(hardwareMap);
    }

    @Override
    public void init_loop() {
        lastCross = gamepad1.cross;
        telemetry.addLine("══ V2 DRIFT LOGGER (TUNING ONLY) ══  no actuator commands");
        telemetry.addLine("Keep the robot COMPLETELY STILL. Press Start to begin measuring. Cross = restart.");
        if (!pinpointOk) telemetry.addData("PINPOINT", "not configured (" + pinpointError + ")");
        telemetry.update();
    }

    @Override
    public void start() {
        started = true;
        restart();
    }

    @Override
    public void loop() {
        boolean cross = gamepad1.cross;
        if (cross && !lastCross) restart();
        lastCross = cross;

        double now = getRuntime();
        double x = Double.NaN, y = Double.NaN, heading = Double.NaN;
        if (pinpointOk) {
            Pinpoint.INSTANCE.periodic();
            x = Pinpoint.INSTANCE.getPosX();
            y = Pinpoint.INSTANCE.getPosY();
            heading = Pinpoint.INSTANCE.getHeading();
            if (Double.isNaN(startX)) {
                startX = x;
                startY = y;
            }
            wx.add(x, now);
            wy.add(y, now);
        }

        // Count each camera frame once.
        if (pinpointOk) Limelight.INSTANCE.setRobotOrientation(heading); // MegaTag 2 needs the yaw
        LLResult raw = Limelight.INSTANCE.getRawResult();
        if (raw != null) {
            stalenessMs = raw.getStaleness();
            long stamp = raw.getControlHubTimeStamp();
            if (stamp != lastFrameStamp) {
                lastFrameStamp = stamp;
                frames++;
                double[] mt2 = Limelight.INSTANCE.getMegaTagPose();
                if (mt2 != null) {
                    mt2x.add(mt2[0]);
                    mt2y.add(mt2[1]);
                }
                double[] mt1 = Limelight.INSTANCE.getMT1Pose();
                if (mt1 != null) {
                    mt1x.add(mt1[0]);
                    mt1y.add(mt1[1]);
                }
            }
        }
        show(x, y, heading);
    }

    private void restart() {
        wx.reset();
        wy.reset();
        mt2x.reset();
        mt2y.reset();
        mt1x.reset();
        mt1y.reset();
        frames = 0;
        startX = Double.NaN;
        startY = Double.NaN;
    }

    private static String f(double v, String fmt) {
        return (Double.isNaN(v) || Double.isInfinite(v)) ? "n/a" : String.format(Locale.US, fmt, v);
    }

    private void show(double x, double y, double heading) {
        telemetry.addLine("══ V2 DRIFT LOGGER (TUNING ONLY) ══  no actuator commands");
        telemetry.addLine("Robot COMPLETELY STILL. Cross = restart. Longer runs give better numbers.");
        telemetry.addData("Mode", started ? "MEASURING" : "INIT");

        telemetry.addLine("── Pinpoint (Q) ──");
        if (!pinpointOk) {
            telemetry.addData("PINPOINT", "not configured (" + pinpointError + ")");
        } else {
            double[] mx = wx.means(), my = wy.means();
            telemetry.addData("x / y / heading", f(x, "%.3f") + " / " + f(y, "%.3f") + " / " + f(heading, "%.2f"));
            telemetry.addData("Moved since start (in)", f(x - startX, "%+.3f") + " / " + f(y - startY, "%+.3f"));
            telemetry.addData("1 s windows", wx.windowCount() + (wx.isFull() ? " (full)" : "")
                    + "  (need " + (DriftStats.MIN_DIFFS_PER_LAG + 1) + "+)");
            for (int lag : DriftStats.LAGS) {
                telemetry.addData("lag " + lag + " s: sigma x / y",
                        f(DriftStats.lagSigmaCorrected(mx, WINDOW_SEC, lag), "%.5f") + " / "
                                + f(DriftStats.lagSigmaCorrected(my, WINDOW_SEC, lag), "%.5f"));
            }
        }

        telemetry.addLine("── Limelight (R) ──");
        telemetry.addData("Frames / staleness", frames + " / " + (stalenessMs < 0 ? "no result" : stalenessMs + " ms"));
        telemetry.addData("MT2 n, std x / y (in)", mt2x.count() + ", " + f(mt2x.stdDev(), "%.3f") + " / " + f(mt2y.stdDev(), "%.3f"));
        telemetry.addData("MT1 n, std x / y (in)", mt1x.count() + ", " + f(mt1x.stdDev(), "%.3f") + " / " + f(mt1y.stdDev(), "%.3f"));
        telemetry.addData("MT2 mean - Pinpoint (in)", f(mt2x.mean() - x, "%+.2f") + " / " + f(mt2y.mean() - y, "%+.2f"));
        if (frames == 0) telemetry.addLine("No camera frames: check the 'limelight' config, a visible tag and the pipeline.");
        telemetry.addLine("MT2 uses the Pinpoint heading sent each loop; whether that yaw matches the Limelight's");
        telemetry.addLine("field frame is UNVERIFIED (Limelight stage). MT1 does not depend on it.");

        telemetry.addLine("── Results to write down (Q from Pinpoint, R from MT2). No robot code uses them now ──");
        double sx = pinpointOk ? DriftStats.randomWalkSigma(wx.means(), WINDOW_SEC) : Double.NaN;
        double sy = pinpointOk ? DriftStats.randomWalkSigma(wy.means(), WINDOW_SEC) : Double.NaN;
        for (String line : DriftStats.pasteLines(sx, sy, mt2x.variance(), mt2y.variance())) telemetry.addLine(line);
        telemetry.addData("Uncorrected sigma x / y (comparison only)",
                f(pinpointOk ? DriftStats.randomWalkSigmaRaw(wx.means(), WINDOW_SEC) : Double.NaN, "%.5f") + " / "
                        + f(pinpointOk ? DriftStats.randomWalkSigmaRaw(wy.means(), WINDOW_SEC) : Double.NaN, "%.5f"));
        telemetry.addLine("P0, GATE, MAX_AGE_SEC, MAX_SPEED, MAX_OMEGA are NOT measured here: the team chooses them.");
        telemetry.update();
    }

    // ════════════════════════════════════════════════════════════════════════
    // DRIFT STATISTICS (unit-tested)
    // ════════════════════════════════════════════════════════════════════════

    public static final class DriftStats {
        private DriftStats() {}

        static boolean finite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }

        static boolean positive(double v) {
            return finite(v) && v > 0;
        }

        public static final class WindowAverager {
            private final double windowSec;
            private final int maxWindows;
            private final List<Double> means = new ArrayList<>();
            private double windowStart = Double.NaN;
            private double sum = 0;
            private int n = 0;

            public WindowAverager(double windowSec, int maxWindows) {
                if (!positive(windowSec)) throw new IllegalArgumentException("windowSec must be finite > 0");
                if (maxWindows <= 0) throw new IllegalArgumentException("maxWindows must be > 0");
                this.windowSec = windowSec;
                this.maxWindows = maxWindows;
            }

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

        /** In windows. */
        public static final int[] LAGS = { 1, 2, 4, 8 };
        public static final int MIN_DIFFS_PER_LAG = 8;

        /** Drift in units per sqrt(second), corrected for the window averaging. This is the value to paste. */
        public static double randomWalkSigma(double[] windowMeans, double windowSec) {
            return averageOverLags(windowMeans, windowSec, true);
        }

        /** Without the correction; reads low, for comparison only. */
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

        /** RMS of the differences between windows, divided by sqrt(time). */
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
         * Averaging over windows makes the drift read low by sqrt(1 - 1 / (3 * lag)).
         * Our own correction, checked by simulation in DriftStatsTest.
         */
        public static double windowAverageBias(int lag) {
            if (lag <= 0) return Double.NaN;
            return Math.sqrt(1.0 - 1.0 / (3.0 * lag));
        }

        public static double lagSigmaCorrected(double[] windowMeans, double windowSec, int lag) {
            return lagSigma(windowMeans, windowSec, lag) / windowAverageBias(lag);
        }

        /** Running mean and variance (Welford). */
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
            public double mean() { return n == 0 ? Double.NaN : mean; }
            public double variance() { return n < 2 ? Double.NaN : m2 / (n - 1); }
            public double stdDev() { return Math.sqrt(variance()); }
        }

        public static List<String> pasteLines(double sigmaX, double sigmaY, double rX, double rY) {
            List<String> out = new ArrayList<>();
            out.add("// Drift numbers (no drift filter is in the code now):");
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
    }}
