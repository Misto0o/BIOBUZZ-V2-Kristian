package org.firstinspires.ftc.teamcode.tuning;

import android.graphics.Color;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.SensorPairCombiner;
import org.firstinspires.ftc.teamcode.Utils.ThresholdCapture;
import org.firstinspires.ftc.teamcode.robot.IntakeHardware.BallSensors;

/**
 * TUNING ONLY. V2 ball-sensor tuning (Stage E Part 3; 4 sensors in Stage E1), adapted from the
 * old Utils/SensorColor. Compiles; NOT verified on hardware.
 *
 * Shows distance, raw HSV and gain for all four REV Color Sensor V3, the combined (ANY / ALL)
 * result per position, lets you change each sensor's gain, and captures empty/ball distances per
 * position (both sensors of that position) to suggest that position's shared "ball present" threshold.
 * Gets ONLY the four sensors: no motor or servo, so nothing moves (also safe during init).
 * FTC Dashboard telemetry is used here only (TUNING ONLY); robot code doesn't use Dashboard.
 *
 * Controls (gamepad 1):
 *   Left bumper        select entry sensor A / B for gain
 *   Right bumper       select top sensor A / B for gain
 *   Cross / Triangle   selected entry sensor gain +0.1 / -0.1 per press (never below 1)
 *   Circle / Square    selected top sensor gain +0.1 / -0.1 per press (never below 1)
 *   Dpad up / down     hold: capture entry pair EMPTY / BALL
 *   Dpad left / right  hold: capture top pair EMPTY / BALL
 *   Options            clear all captures
 */
@TeleOp(name = "Tune: V2 Ball Sensors", group = "Tuning")
public class V2BallSensorTuning extends LinearOpMode {

    private static final float GAIN_STEP = 0.1f;
    private static final float GAIN_MIN = 1.0f;
    private static final String[] LABELS = { "ENTRY A", "ENTRY B", "TOP A", "TOP B" };

    private final RevColorSensorV3[] s = new RevColorSensorV3[BallSensors.COUNT];
    private final String[] err = { "", "", "", "" };
    private final double[] d = new double[BallSensors.COUNT];
    private final ThresholdCapture capEntry = new ThresholdCapture();
    private final ThresholdCapture capTop = new ThresholdCapture();
    private final float[] hsv = new float[3];

    private int entrySel = BallSensors.ENTRY_A, topSel = BallSensors.TOP_A;
    private boolean lastCross, lastTriangle, lastCircle, lastSquare, lastOptions, lastLb, lastRb;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Each sensor in its own try/catch: one missing sensor doesn't disable the others.
        for (int i = 0; i < BallSensors.COUNT; i++) {
            try {
                s[i] = hardwareMap.get(RevColorSensorV3.class, BallSensors.NAMES[i]);
            } catch (RuntimeException e) {
                err[i] = String.valueOf(e.getMessage());
            }
        }
        // Review R13: start from the gain the robot uses (BallSensors.init applies it the same way),
        // so the captured thresholds match V2TeleOp. NaN = keep each sensor's default gain.
        if (!Float.isNaN(BallSensors.GAIN)) {
            for (RevColorSensorV3 sensor : s) {
                if (sensor != null) sensor.setGain(BallSensors.GAIN);
            }
        }

        long lastNanos = System.nanoTime();
        while (!isStopRequested()) {
            long now = System.nanoTime();
            double loopMs = (now - lastNanos) / 1e6;
            lastNanos = now;

            handleGainButtons();

            for (int i = 0; i < BallSensors.COUNT; i++) d[i] = readDistance(s[i]);

            if (gamepad1.dpad_up)    addBoth(capEntry, true,  BallSensors.ENTRY_A, BallSensors.ENTRY_B);
            if (gamepad1.dpad_down)  addBoth(capEntry, false, BallSensors.ENTRY_A, BallSensors.ENTRY_B);
            if (gamepad1.dpad_left)  addBoth(capTop,   true,  BallSensors.TOP_A, BallSensors.TOP_B);
            if (gamepad1.dpad_right) addBoth(capTop,   false, BallSensors.TOP_A, BallSensors.TOP_B);
            if (gamepad1.options && !lastOptions) {
                capEntry.reset();
                capTop.reset();
            }
            lastOptions = gamepad1.options;

            telemetry.addLine("TUNING ONLY - moves nothing");
            telemetry.addLine("LB/RB: select entry/top sensor   X/Tri: entry gain +/-   O/Sq: top gain +/-");
            telemetry.addLine("Hold Dpad U/D: entry empty/ball   L/R: top empty/ball   Options: clear");
            telemetry.addData("Loop (ms)", "%.1f", loopMs);
            telemetry.addData("Gain selected", "entry %s, top %s", LABELS[entrySel], LABELS[topSel]);
            for (int i = 0; i < BallSensors.COUNT; i++) {
                addSensor(LABELS[i] + " " + BallSensors.NAMES[i], i);
            }
            addPosition("ENTRY", BallSensors.ENTRY_A, BallSensors.ENTRY_B,
                    BallSensors.SENSOR1_THRESHOLD_IN, capEntry);
            addPosition("TOP", BallSensors.TOP_A, BallSensors.TOP_B,
                    BallSensors.SENSOR2_THRESHOLD_IN, capTop);
            telemetry.update();
        }
    }

    private void handleGainButtons() {
        if (gamepad1.left_bumper && !lastLb) {
            entrySel = entrySel == BallSensors.ENTRY_A ? BallSensors.ENTRY_B : BallSensors.ENTRY_A;
        }
        if (gamepad1.right_bumper && !lastRb) {
            topSel = topSel == BallSensors.TOP_A ? BallSensors.TOP_B : BallSensors.TOP_A;
        }
        RevColorSensorV3 e = s[entrySel], t = s[topSel];
        if (e != null) {
            if (gamepad1.cross && !lastCross) e.setGain(e.getGain() + GAIN_STEP);
            if (gamepad1.triangle && !lastTriangle) e.setGain(Math.max(GAIN_MIN, e.getGain() - GAIN_STEP));
        }
        if (t != null) {
            if (gamepad1.circle && !lastCircle) t.setGain(t.getGain() + GAIN_STEP);
            if (gamepad1.square && !lastSquare) t.setGain(Math.max(GAIN_MIN, t.getGain() - GAIN_STEP));
        }
        lastLb = gamepad1.left_bumper;
        lastRb = gamepad1.right_bumper;
        lastCross = gamepad1.cross;
        lastTriangle = gamepad1.triangle;
        lastCircle = gamepad1.circle;
        lastSquare = gamepad1.square;
    }

    /** Adds both sensors' valid readings of one position to its capture. */
    private void addBoth(ThresholdCapture cap, boolean empty, int a, int b) {
        for (int i : new int[] { a, b }) {
            if (!SensorPairCombiner.isValid(d[i])) continue;
            if (empty) cap.addEmpty(d[i]);
            else       cap.addBall(d[i]);
        }
    }

    private static double readDistance(RevColorSensorV3 sensor) {
        return sensor == null ? Double.NaN : sensor.getDistance(DistanceUnit.INCH);
    }

    private void addSensor(String title, int i) {
        telemetry.addLine("-- " + title + " --");
        if (s[i] == null) {
            telemetry.addLine("not configured (" + err[i] + ")");
            return;
        }
        Color.colorToHSV(s[i].getNormalizedColors().toColor(), hsv);
        telemetry.addData("Distance (in, 0.25-6.0)", "%.2f", d[i]);
        telemetry.addData("Hue / Sat / Val", "%.1f / %.3f / %.3f", hsv[0], hsv[1], hsv[2]);
        telemetry.addData("Gain (copy to BallSensors.GAIN)", "%.2f", s[i].getGain());
    }

    private void addPosition(String title, int a, int b, double threshold, ThresholdCapture cap) {
        telemetry.addLine("== " + title + " PAIR ==");
        SensorPairCombiner.Result any = SensorPairCombiner.combine(d[a], d[b],
                SensorPairCombiner.Mode.ANY, BallSensors.IGNORE_INVALID);
        SensorPairCombiner.Result all = SensorPairCombiner.combine(d[a], d[b],
                SensorPairCombiner.Mode.ALL, BallSensors.IGNORE_INVALID);
        telemetry.addData("ANY", "%.2f in (%s)%s", any.distIn, any.status, presentText(any, threshold));
        telemetry.addData("ALL", "%.2f in (%s)%s", all.distIn, all.status, presentText(all, threshold));
        telemetry.addData("Robot uses", BallSensors.COMBINE_MODE);
        telemetry.addData("Empty min/max (n)", "%.2f / %.2f (%d)",
                cap.getEmptyMin(), cap.getEmptyMax(), cap.getEmptyCount());
        telemetry.addData("Ball min/max (n)", "%.2f / %.2f (%d)",
                cap.getBallMin(), cap.getBallMax(), cap.getBallCount());
        if (cap.hasOverlap()) {
            telemetry.addLine("OVERLAP: no clean threshold");
        } else {
            telemetry.addData("Suggested threshold (UNVERIFIED)", "%.2f in, margin %.2f",
                    cap.suggestThresholdIn(), cap.marginIn());
        }
    }

    private static String presentText(SensorPairCombiner.Result r, double threshold) {
        return Double.isNaN(threshold) ? ", threshold unset" : ", present " + r.present(threshold);
    }
}
