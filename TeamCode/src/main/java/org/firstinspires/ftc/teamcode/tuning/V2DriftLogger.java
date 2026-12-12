package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Utils.DriveLogic.DriftFilter;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.DriftFilter.RunningStats;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.DriftFilter.WindowAverager;
import org.firstinspires.ftc.teamcode.Vision.Limelight;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;

import java.util.Locale;

/**
 * TUNING ONLY. V2 drift logger (review run, Stream 2). Compiles; NOT verified on hardware.
 * Uses FTC Dashboard telemetry.
 *
 * Leave the robot COMPLETELY STILL and let it run. It measures the numbers the drift filter
 * (Utils/DriveLogic.DriftFilter) needs:
 *  - Q: the Pinpoint x / y are averaged over 1 s windows, and the random-walk size (inches per
 *    sqrt(second)) is estimated from the differences between windows at several lags
 *    (DriftFilter.randomWalkSigma).
 *  - R: the variance of the Limelight position readings (MegaTag 2 and MegaTag 1, each new camera
 *    frame counted once).
 * It prints the lines to paste into DriftFilter.V2Config.
 *
 * SENDS NO ACTUATOR COMMANDS: no motor, servo or CRServo is even looked up. It only calls the
 * unchanged Pinpoint.INSTANCE.init() / periodic() and read-only methods of Vision/Limelight.java
 * (initialize, setRobotOrientation, getRawResult, getMegaTagPose, getMT1Pose). Neither file is edited.
 * Limelight.initialize() starts the camera polling and Limelight.stop() is a no-op in that class,
 * so the camera keeps polling after this OpMode ends.
 *
 * Controls (gamepad 1): Cross = restart the measurement. Nothing else.
 */
@TeleOp(name = "Tune: V2 Drift Logger", group = "Tuning")
public class V2DriftLogger extends OpMode {

    /** Window length, seconds (the article's method averages over 1 s). */
    private static final double WINDOW_SEC = 1.0;
    /** Memory bound: one hour of windows. */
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
            Pinpoint.INSTANCE.init(hardwareMap); // unchanged robot code; resets pose and IMU: robot still
            pinpointOk = true;
        } catch (RuntimeException e) {
            pinpointOk = false;
            pinpointError = String.valueOf(e.getMessage());
        }
        Limelight.INSTANCE.initialize(hardwareMap); // never throws; a missing camera just gives no readings
    }

    @Override
    public void init_loop() {
        lastCross = gamepad1.cross;
        telemetry.addLine("══ V2 DRIFT LOGGER (TUNING ONLY) ══  no actuator commands");
        telemetry.addLine("Keep the robot COMPLETELY STILL. Press Start to begin measuring.");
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

        // Vision: count each camera frame once (the same result is returned until a new frame arrives).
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
                    + "  (need " + (DriftFilter.MIN_DIFFS_PER_LAG + 1) + "+)");
            for (int lag : DriftFilter.LAGS) {
                telemetry.addData("lag " + lag + " s: sigma x / y",
                        f(DriftFilter.lagSigmaCorrected(mx, WINDOW_SEC, lag), "%.5f") + " / "
                                + f(DriftFilter.lagSigmaCorrected(my, WINDOW_SEC, lag), "%.5f"));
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

        telemetry.addLine("── Lines to paste (Q from Pinpoint, R from MT2) ──");
        double sx = pinpointOk ? DriftFilter.randomWalkSigma(wx.means(), WINDOW_SEC) : Double.NaN;
        double sy = pinpointOk ? DriftFilter.randomWalkSigma(wy.means(), WINDOW_SEC) : Double.NaN;
        for (String line : DriftFilter.pasteLines(sx, sy, mt2x.variance(), mt2y.variance())) telemetry.addLine(line);
        telemetry.addData("Uncorrected sigma x / y (comparison only)",
                f(pinpointOk ? DriftFilter.randomWalkSigmaRaw(wx.means(), WINDOW_SEC) : Double.NaN, "%.5f") + " / "
                        + f(pinpointOk ? DriftFilter.randomWalkSigmaRaw(wy.means(), WINDOW_SEC) : Double.NaN, "%.5f"));
        telemetry.addLine("P0, GATE, MAX_AGE_SEC, MAX_SPEED, MAX_OMEGA are NOT measured here: the team chooses them.");
        telemetry.update();
    }
}
