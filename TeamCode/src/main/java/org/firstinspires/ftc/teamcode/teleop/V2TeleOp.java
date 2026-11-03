package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;

/**
 * V2 TeleOp skeleton: robot-centric drive + Pinpoint odometry only.
 * Turret and Limelight are intentionally NOT initialized (hardware does not match V2 yet).
 * No actuator moves during init (G403).
 */
@TeleOp(name = "V2 TeleOp", group = "V2")
public class V2TeleOp extends OpMode {

    // Alliance-corner reset poses (DPad Up while running). Proven on RI5W/DECODE; confirm on BIOBUZZ field.
    private static final Pose2D BLUE_CORNER = new Pose2D(DistanceUnit.INCH, 135.5, 9, AngleUnit.DEGREES, 0);
    private static final Pose2D RED_CORNER  = new Pose2D(DistanceUnit.INCH, 8.5,   9, AngleUnit.DEGREES, 180);

    private enum Mode { INTAKE, SHOOT }

    private Aliance alliance = Aliance.BLUE;
    private Mode mode = Mode.INTAKE;
    private boolean lastToggle = false;
    private boolean lastReset = false;

    @Override
    public void init() {
        // Only gets hardware and sets BRAKE/directions; no power is applied.
        Drivetrain.getInstance().init(hardwareMap);
        // Resets pose to 0,0,0 and recalibrates the IMU. Robot must be still.
        Pinpoint.INSTANCE.init(hardwareMap);
        // TODO: set real start pose for V2 (currently 0,0,0 from Pinpoint reset)
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_up)   alliance = Aliance.BLUE;
        if (gamepad1.dpad_down) alliance = Aliance.RED;
        // Track DPad Up here so a press held through Start doesn't trigger a corner reset.
        lastReset = gamepad1.dpad_up;

        Pinpoint.INSTANCE.periodic(); // sensor read only

        telemetry.addLine("Dpad UP = Blue, Dpad DOWN = Red");
        telemetry.addData("Alliance", alliance);
        addPoseTelemetry();
        telemetry.update();
    }

    @Override
    public void loop() {
        Pinpoint.INSTANCE.periodic();

        // Corner reset with edge detection: once per DPad Up press.
        boolean resetPressed = gamepad1.dpad_up;
        if (resetPressed && !lastReset) {
            Pinpoint.INSTANCE.updatePosition(alliance == Aliance.BLUE ? BLUE_CORNER : RED_CORNER);
        }
        lastReset = resetPressed;

        Drivetrain.getInstance().drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        // Mode toggle with edge detection: flips once per press.
        boolean togglePressed = gamepad1.right_bumper;
        if (togglePressed && !lastToggle) {
            mode = (mode == Mode.INTAKE) ? Mode.SHOOT : Mode.INTAKE;
        }
        lastToggle = togglePressed;

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Mode", mode);
        addPoseTelemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        Drivetrain.getInstance().drive(0, 0, 0);
    }

    private void addPoseTelemetry() {
        telemetry.addData("X (in)", "%.2f", Pinpoint.INSTANCE.getPosX());
        telemetry.addData("Y (in)", "%.2f", Pinpoint.INSTANCE.getPosY());
        telemetry.addData("Heading (deg, -180..180)", "%.1f", Pinpoint.INSTANCE.getHeading());
    }
}
