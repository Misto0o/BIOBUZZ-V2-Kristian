package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.FieldCentricMath;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;

import java.util.Locale;

/**
 * TUNING ONLY. "Tune: V2 Field Centric": compares robot-centric and field-centric driving.
 * DRIVETRAIN ONLY (plus a heading source). The match drivetrain stays robot-centric; this is NOT
 * wired into V2TeleOp. Compiles; rotation math unit-tested (Utils/DriveLogic.FieldCentricMath); NOT verified
 * on the robot. Plain Driver Station telemetry, no FTC Dashboard.
 *
 * How: the stick vector is rotated by -heading (Utils/DriveLogic.FieldCentricMath), then the EXISTING
 * robot-centric Drivetrain.drive(y, x, rx) is called. Drivetrain is not changed.
 *
 * Heading source: the Pinpoint (robot/Pinpoint, protected, public API only) if it is present;
 * otherwise the Control Hub IMU, but only if IMU_LOGO and IMU_USB are set (null = unset). With no
 * source, field-centric REFUSES to run (zero motion) and says so; robot-centric still works.
 *
 * Gamepad 1: left stick = drive / strafe, right stick X = turn (as V2DriveOnly).
 *   Triangle = zero the heading (stores an offset; the hardware is never reset by this button).
 *   Cross    = toggle ROBOT-centric / FIELD-centric.
 *
 * G403: init only gets hardware (Drivetrain.init sends no power; Pinpoint.init resets its own
 * position and IMU, so keep the robot still during INIT). drive() is called only in loop(), after
 * Start. Stop sends drive(0, 0, 0).
 */
@TeleOp(name = "Tune: V2 Field Centric", group = "Tuning")
public class V2FieldCentricTest extends OpMode {

    /** Stick scale 0-1 for this test. A UI choice to keep it slow, NOT a measured robot value. */
    public static final double POWER_SCALE = 0.3;

    /** Control Hub IMU config name. UNVERIFIED (the SDK default name; not in V2ConfigCheck's list). */
    public static final String IMU_NAME = "imu";
    /**
     * Control Hub mounting on V2: UNVERIFIED and UNSET (null). While either is null the IMU is not
     * used, and without the Pinpoint field-centric refuses to run.
     */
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
        // G403: no drive() here. Heading and buttons only.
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

    // ── Helpers ──────────────────────────────────────────────────────────────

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

    /** Edge-detected in init_loop too, so a press held through Start does not count twice. */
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
        telemetry.addLine("Triangle = zero heading (face 'forward' first)   Cross = toggle field / robot");
        telemetry.addLine("Driver Station STOP is the real stop.");
        telemetry.update();
    }
}
