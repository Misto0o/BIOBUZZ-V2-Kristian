package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;

/** First drive test: only the drivetrain, robot-centric. Nothing moves in init (G403). */
@TeleOp(name = "V2 Drive Only", group = "V2")
public class V2DriveOnly extends OpMode {
    /** Stick scale, 0-1. Lower it for a slow first test. */
    public static final double FIRST_TEST_SCALE = 1;

    public static final String[] BUTTONS = { "Left stick = drive / strafe   Right stick X = turn", "No other buttons" };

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
        for (String b : BUTTONS) telemetry.addLine(b);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        telemetry.addData("Status", status);
        telemetry.addData("Scale", FIRST_TEST_SCALE);
        for (String b : BUTTONS) telemetry.addLine(b);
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
        for (String b : BUTTONS) telemetry.addLine(b);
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
