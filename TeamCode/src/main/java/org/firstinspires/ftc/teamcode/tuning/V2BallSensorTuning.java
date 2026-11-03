package org.firstinspires.ftc.teamcode.tuning;

import android.graphics.Color;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Utils.ThresholdCapture;
import org.firstinspires.ftc.teamcode.robot.IntakeHardware.BallSensors;

/**
 * TUNING ONLY. V2 ball-sensor tuning (Stage E Part 3), adapted from the old Utils/SensorColor.
 * Compiles; NOT verified on hardware.
 *
 * Shows distance, raw HSV and gain for both REV Color Sensor V3, lets you change the gain,
 * and captures empty/ball distances to suggest a "ball present" threshold.
 * Gets ONLY the two sensors: no motor or servo, so nothing moves (also safe during init).
 * FTC Dashboard telemetry is used here only (TUNING ONLY); robot code doesn't use Dashboard.
 *
 * Controls (gamepad 1):
 *   Cross / Triangle   sensor 1 gain +0.1 / -0.1 per press (never below 1)
 *   Circle / Square    sensor 2 gain +0.1 / -0.1 per press (never below 1)
 *   Dpad up / down     hold: capture sensor 1 EMPTY / BALL
 *   Dpad left / right  hold: capture sensor 2 EMPTY / BALL
 *   Options            clear all captures
 */
@TeleOp(name = "Tune: V2 Ball Sensors", group = "Tuning")
public class V2BallSensorTuning extends LinearOpMode {

    private static final float GAIN_STEP = 0.1f;
    private static final float GAIN_MIN = 1.0f;

    private RevColorSensorV3 s1, s2;
    private String err1 = "", err2 = "";
    private final ThresholdCapture cap1 = new ThresholdCapture();
    private final ThresholdCapture cap2 = new ThresholdCapture();
    private final float[] hsv = new float[3];

    private boolean lastCross, lastTriangle, lastCircle, lastSquare, lastOptions;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        try {
            s1 = hardwareMap.get(RevColorSensorV3.class, BallSensors.SENSOR1_NAME);
        } catch (RuntimeException e) {
            err1 = String.valueOf(e.getMessage());
        }
        try {
            s2 = hardwareMap.get(RevColorSensorV3.class, BallSensors.SENSOR2_NAME);
        } catch (RuntimeException e) {
            err2 = String.valueOf(e.getMessage());
        }

        long lastNanos = System.nanoTime();
        while (!isStopRequested()) {
            long now = System.nanoTime();
            double loopMs = (now - lastNanos) / 1e6;
            lastNanos = now;

            handleGainButtons();

            double d1 = readDistance(s1);
            double d2 = readDistance(s2);

            if (gamepad1.dpad_up)    cap1.addEmpty(d1);
            if (gamepad1.dpad_down)  cap1.addBall(d1);
            if (gamepad1.dpad_left)  cap2.addEmpty(d2);
            if (gamepad1.dpad_right) cap2.addBall(d2);
            if (gamepad1.options && !lastOptions) {
                cap1.reset();
                cap2.reset();
            }
            lastOptions = gamepad1.options;

            telemetry.addLine("TUNING ONLY - moves nothing");
            telemetry.addLine("X/Tri: S1 gain +/-   O/Sq: S2 gain +/-");
            telemetry.addLine("Hold Dpad U/D: S1 empty/ball   L/R: S2 empty/ball   Options: clear");
            telemetry.addData("Loop (ms)", "%.1f", loopMs);
            addSensor("SENSOR 1 (intake entry) " + BallSensors.SENSOR1_NAME,
                    s1, err1, d1, BallSensors.SENSOR1_THRESHOLD_IN, cap1);
            addSensor("SENSOR 2 (magazine top) " + BallSensors.SENSOR2_NAME,
                    s2, err2, d2, BallSensors.SENSOR2_THRESHOLD_IN, cap2);
            telemetry.update();
        }
    }

    private void handleGainButtons() {
        if (s1 != null) {
            if (gamepad1.cross && !lastCross) s1.setGain(s1.getGain() + GAIN_STEP);
            if (gamepad1.triangle && !lastTriangle) s1.setGain(Math.max(GAIN_MIN, s1.getGain() - GAIN_STEP));
        }
        if (s2 != null) {
            if (gamepad1.circle && !lastCircle) s2.setGain(s2.getGain() + GAIN_STEP);
            if (gamepad1.square && !lastSquare) s2.setGain(Math.max(GAIN_MIN, s2.getGain() - GAIN_STEP));
        }
        lastCross = gamepad1.cross;
        lastTriangle = gamepad1.triangle;
        lastCircle = gamepad1.circle;
        lastSquare = gamepad1.square;
    }

    private static double readDistance(RevColorSensorV3 s) {
        return s == null ? Double.NaN : s.getDistance(DistanceUnit.INCH);
    }

    private void addSensor(String title, RevColorSensorV3 s, String err, double dist,
                           double threshold, ThresholdCapture cap) {
        telemetry.addLine("-- " + title + " --");
        if (s == null) {
            telemetry.addLine("not configured (" + err + ")");
            return;
        }
        Color.colorToHSV(s.getNormalizedColors().toColor(), hsv);
        telemetry.addData("Distance (in, 0.25-6.0)", "%.2f", dist);
        telemetry.addData("Hue", "%.1f", hsv[0]);
        telemetry.addData("Saturation", "%.3f", hsv[1]);
        telemetry.addData("Value", "%.3f", hsv[2]);
        telemetry.addData("Gain (copy to BallSensors.GAIN)", "%.2f", s.getGain());
        telemetry.addData("Present w/ current constant",
                Double.isNaN(threshold) ? "threshold unset" : String.valueOf(dist <= threshold));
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
}
