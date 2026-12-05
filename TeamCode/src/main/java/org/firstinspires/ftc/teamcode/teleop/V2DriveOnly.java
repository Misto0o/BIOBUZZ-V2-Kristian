package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;

/**
 * V2 Drive Only: the first drive test on the V2 robot. Starts ONLY robot/Drivetrain, nothing else
 * (no odometry, turret, intake, shooter, wedge or sensors), so the drive can be checked alone.
 *
 * Robot-centric, gamepad 1: left stick = drive / strafe, right stick X = turn. The same stick mapping
 * as V2TeleOp. Every input is multiplied by FIRST_TEST_SCALE before Drivetrain.drive().
 *
 * Init: Drivetrain.init() only (gets the 4 motors, sets BRAKE and directions, sends no power, G403).
 * If it throws (e.g. a motor name is missing from the configuration), the error is shown and the
 * OpMode idles: no drive() call is ever made. Stop: drive(0, 0, 0) when init succeeded.
 * Plain Driver Station telemetry only, no FTC Dashboard.
 */
@TeleOp(name = "V2 Drive Only", group = "V2")
public class V2DriveOnly extends OpMode {

    /**
     * Stick scale for the first drive tests, 0-1. A UI choice to keep first tests slow, NOT a measured
     * robot value. Raise it (up to 1.0) once the B.1 checks in BUILD_DAY_CHECKLIST.md pass.
     */
    public static final double FIRST_TEST_SCALE = 0.3;

    private boolean driveReady = false;
    private String status = "not initialized";

    @Override
    public void init() {
        try {
            Drivetrain.getInstance().init(hardwareMap);
            driveReady = true;
            status = "drivetrain ready (no power sent in init)";
        } catch (RuntimeException e) {
            driveReady = false;
            status = "DRIVETRAIN NOT CONFIGURED: " + e.getMessage() + " (idle, nothing will move)";
        }
        telemetry.addData("Status", status);
        telemetry.addData("Scale", FIRST_TEST_SCALE);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        // Nothing is commanded in init (G403). Telemetry only.
        telemetry.addData("Status", status);
        telemetry.addData("Scale", FIRST_TEST_SCALE);
        telemetry.update();
    }

    @Override
    public void loop() {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        if (driveReady) {
            Drivetrain.getInstance().drive(y * FIRST_TEST_SCALE, x * FIRST_TEST_SCALE, rx * FIRST_TEST_SCALE);
        }

        telemetry.addData("Status", driveReady ? "driving" : status);
        telemetry.addData("Scale", FIRST_TEST_SCALE);
        telemetry.addData("Stick drive (y)", "%.2f", y);
        telemetry.addData("Stick strafe (x)", "%.2f", x);
        telemetry.addData("Stick turn (rx)", "%.2f", rx);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (driveReady) {
            Drivetrain.getInstance().drive(0, 0, 0);
        }
    }
}
