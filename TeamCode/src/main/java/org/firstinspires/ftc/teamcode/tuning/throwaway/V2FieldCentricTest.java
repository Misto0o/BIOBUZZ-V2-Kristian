package org.firstinspires.ftc.teamcode.tuning.throwaway;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;

import java.util.Locale;

/**
 * TUNING ONLY. Compares field-centric with robot-centric driving. The match drive stays robot-centric.
 * Heading comes from the Pinpoint, or from the hub IMU if its mounting is set below. No heading = no field-centric motion.
 * Triangle = zero the heading, Cross = switch mode. Keep the robot still during INIT.
 */
@TeleOp(name = "Tune: V2 Field Centric", group = "Tuning")
public class V2FieldCentricTest extends OpMode {
    /** 0-1, slow on purpose. */
    public static final double POWER_SCALE = 0.3;

    /** UNVERIFIED. */
    public static final String IMU_NAME = "imu";
    /** How the hub is mounted. UNSET (null) = the IMU is not used. */
    public static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO = null;
    public static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB = null;

    private enum Source { PINPOINT, IMU, NONE }
    private enum Mode { FIELD, ROBOT }

    private boolean driveReady = false;
    private String driveStatus = "not initialized";
    private Source source = Source.NONE;
    private String sourceStatus = "";
    private IMU imu;
    private Mode mode = Mode.FIELD;

    private double offsetRad = 0.0;
    private double rawRad = Double.NaN;
    private double headingRad = Double.NaN;
    private boolean lastTriangle, lastCross;
    private double[] cmd = {0.0, 0.0, 0.0};

    @Override
    public void init() {
        try {
            Drivetrain.getInstance().init(hardwareMap);
            driveReady = true;
            driveStatus = "drivetrain ready (no power sent in init)";
        } catch (RuntimeException e) {
            driveReady = false;
            driveStatus = "DRIVETRAIN NOT CONFIGURED: " + e.getMessage() + " (nothing will move)";
        }

        String pinpointErr;
        try {
            Pinpoint.INSTANCE.init(hardwareMap);
            source = Source.PINPOINT;
            sourceStatus = "Pinpoint";
            pinpointErr = "";
        } catch (RuntimeException e) {
            pinpointErr = String.valueOf(e.getMessage());
        }

        if (source == Source.NONE) {
            if (IMU_LOGO == null || IMU_USB == null) {
                sourceStatus = "NONE: no Pinpoint (" + pinpointErr + ") and IMU orientation unset (IMU_LOGO / IMU_USB = null)";
            } else {
                try {
                    IMU m = hardwareMap.get(IMU.class, IMU_NAME);
                    m.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(IMU_LOGO, IMU_USB)));
                    imu = m;
                    source = Source.IMU;
                    sourceStatus = "Control Hub IMU (" + IMU_NAME + "), Pinpoint missing";
                } catch (RuntimeException e) {
                    sourceStatus = "NONE: no Pinpoint (" + pinpointErr + ") and IMU failed (" + e.getMessage() + ")";
                }
            }
        }
        if (!FieldCentricMath.validScale(POWER_SCALE)) {
            driveStatus += " | POWER_SCALE invalid (must be 0 < s <= 1): nothing will move";
        }
        show(false);
    }

    @Override
    public void init_loop() {
        // No drive() here (G403).
        readHeading();
        buttons();
        show(false);
    }

    @Override
    public void loop() {
        readHeading();
        buttons();

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        cmd = mode == Mode.FIELD
                ? FieldCentricMath.fieldCentricCommand(y, x, rx, headingRad, POWER_SCALE)
                : FieldCentricMath.robotCentricCommand(y, x, rx, POWER_SCALE);

        if (driveReady) {
            Drivetrain.getInstance().drive(cmd[0], cmd[1], cmd[2]);
        }
        show(true);
    }

    @Override
    public void stop() {
        if (driveReady) {
            Drivetrain.getInstance().drive(0, 0, 0);
        }
    }

    private void readHeading() {
        rawRad = Double.NaN;
        try {
            if (source == Source.PINPOINT) {
                Pinpoint.INSTANCE.periodic();
                rawRad = Math.toRadians(Pinpoint.INSTANCE.getHeading());
            } else if (source == Source.IMU && imu != null) {
                rawRad = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            }
        } catch (RuntimeException e) {
            rawRad = Double.NaN;
            sourceStatus = source + " read failed: " + e.getMessage();
        }
        headingRad = FieldCentricMath.zeroedHeadingRad(rawRad, offsetRad);
    }

    /** Also tracked in init_loop, so a press held through Start does not count twice. */
    private void buttons() {
        boolean tri = gamepad1.triangle, cross = gamepad1.cross;
        if (tri && !lastTriangle && !Double.isNaN(rawRad) && !Double.isInfinite(rawRad)) {
            offsetRad = rawRad;   // offset only, the hardware is not reset
            headingRad = FieldCentricMath.zeroedHeadingRad(rawRad, offsetRad);
        }
        if (cross && !lastCross) {
            mode = (mode == Mode.FIELD) ? Mode.ROBOT : Mode.FIELD;
        }
        lastTriangle = tri;
        lastCross = cross;
    }

    private void show(boolean running) {
        telemetry.addLine("== V2 FIELD CENTRIC TEST (TUNING ONLY, drivetrain only) ==");
        telemetry.addData("State", running ? "RUNNING" : "INIT (nothing moves)");
        telemetry.addData("Drive", driveStatus);
        telemetry.addData("Mode", mode == Mode.FIELD ? "FIELD-centric" : "ROBOT-centric");
        if (mode == Mode.FIELD && Double.isNaN(headingRad)) {
            telemetry.addLine("FIELD-CENTRIC REFUSED: no heading source, zero motion. Cross = robot-centric.");
        }
        telemetry.addData("Heading source", source + (sourceStatus.isEmpty() ? "" : " - " + sourceStatus));
        telemetry.addData("Heading (deg, zeroed)", Double.isNaN(headingRad) ? "NaN (unknown)"
                : String.format(Locale.US, "%.1f", Math.toDegrees(headingRad)));
        telemetry.addData("Heading offset (deg)", String.format(Locale.US, "%.1f", Math.toDegrees(offsetRad)));
        telemetry.addData("Scale", POWER_SCALE);
        telemetry.addData("drive(y, x, rx)", String.format(Locale.US, "%.2f, %.2f, %.2f", cmd[0], cmd[1], cmd[2]));
        telemetry.addLine("Left stick = drive / strafe   Right stick X = turn");
        telemetry.addLine("Triangle = zero heading (face 'forward' first)   Cross = toggle field / robot");
        telemetry.addLine("Driver Station STOP is the real stop.");
        telemetry.update();
    }

    // ════════════════════════════════════════════════════════════════════════
    // FIELD-CENTRIC MATH (unit-tested)
    // ════════════════════════════════════════════════════════════════════════

    /** Turns the stick vector by minus the heading (radians, CCW positive). Any invalid input = no motion. */
    public static final class FieldCentricMath {
        private FieldCentricMath() {}

        /** Returns {rotX, rotY}. */
        public static double[] rotate(double x, double y, double headingRad) {
            if (!finite(x) || !finite(y) || !finite(headingRad)) return new double[]{0.0, 0.0};
            double c = Math.cos(-headingRad);
            double s = Math.sin(-headingRad);
            return new double[]{x * c - y * s, x * s + y * c};
        }

        /** Returns {y, x, rx} for Drivetrain.drive(). */
        public static double[] fieldCentricCommand(double y, double x, double rx, double headingRad, double scale) {
            if (!finite(headingRad) || !finite(y) || !finite(x) || !finite(rx) || !validScale(scale)) {
                return new double[]{0.0, 0.0, 0.0};
            }
            double[] r = rotate(x, y, headingRad);
            return new double[]{r[1] * scale, r[0] * scale, rx * scale};
        }

        /** Returns {y, x, rx} for Drivetrain.drive(). */
        public static double[] robotCentricCommand(double y, double x, double rx, double scale) {
            if (!finite(y) || !finite(x) || !finite(rx) || !validScale(scale)) return new double[]{0.0, 0.0, 0.0};
            return new double[]{y * scale, x * scale, rx * scale};
        }

        public static double zeroedHeadingRad(double rawRad, double offsetRad) {
            if (!finite(rawRad) || !finite(offsetRad)) return Double.NaN;
            return wrapRad(rawRad - offsetRad);
        }

        /** To (-pi, pi]. */
        public static double wrapRad(double a) {
            if (!finite(a)) return Double.NaN;
            double w = a % (2 * Math.PI);
            if (w <= -Math.PI) w += 2 * Math.PI;
            else if (w > Math.PI) w -= 2 * Math.PI;
            return w;
        }

        public static boolean validScale(double s) {
            return finite(s) && s > 0.0 && s <= 1.0;
        }

        private static boolean finite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }
    }}
