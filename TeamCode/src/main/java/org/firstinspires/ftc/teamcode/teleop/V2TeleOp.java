package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.Utils.HiveTargets;
import org.firstinspires.ftc.teamcode.Utils.RobotMode;
import org.firstinspires.ftc.teamcode.Utils.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.Utils.TurretTargetSelector;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;
import org.firstinspires.ftc.teamcode.robot.TurretServos;

/**
 * V2 TeleOp: robot-centric drive + Pinpoint odometry + V2 turret (TurretServos).
 * The old robot/Turret and Vision/Limelight are intentionally NOT initialized.
 * No actuator moves during init (G403). The turret is NOT verified on hardware, and with
 * the UNVERIFIED placeholders below it cannot move; telemetry shows why (the status).
 */
@TeleOp(name = "V2 TeleOp", group = "V2")
public class V2TeleOp extends OpMode {

    // Alliance-corner reset poses (DPad Up while running). Proven on RI5W/DECODE; confirm on BIOBUZZ field.
    private static final Pose2D BLUE_CORNER = new Pose2D(DistanceUnit.INCH, 135.5, 9, AngleUnit.DEGREES, 0);
    private static final Pose2D RED_CORNER  = new Pose2D(DistanceUnit.INCH, 8.5,   9, AngleUnit.DEGREES, 180);

    // ── Turret placeholders (ALL UNVERIFIED) ──
    // Turret pivot offset from the Pinpoint tracking point, inches (forward +, left +). NaN = unset.
    private static final double PIVOT_FORWARD_IN = Double.NaN; // UNVERIFIED
    private static final double PIVOT_LEFT_IN    = Double.NaN; // UNVERIFIED
    // Which CELL (0 or 1) of each alliance's HIVE is up at the start. UNVERIFIED placeholder.
    private static final int INITIAL_UP_CELL_BLUE = 0; // UNVERIFIED
    private static final int INITIAL_UP_CELL_RED  = 0; // UNVERIFIED
    // Turret limits: TurretServos.MIN_DEG / MAX_DEG (NaN, UNVERIFIED). Kept there, not duplicated.
    // The 4 HIVE CELL target coordinates are UNSET (UNVERIFIED). When measured, add here in init():
    //   hive.setTarget(Aliance.BLUE, 0, x, y); hive.setTarget(Aliance.BLUE, 1, x, y);
    //   hive.setTarget(Aliance.RED,  0, x, y); hive.setTarget(Aliance.RED,  1, x, y);

    private Aliance alliance = Aliance.BLUE;
    private RobotMode mode = RobotMode.INTAKE;
    private boolean lastToggle = false;
    private boolean lastReset = false;
    private boolean lastCellToggle = false;

    private HiveTargets hive;
    private boolean turretOk = false;
    private String turretError = "";
    private TurretTargetSelector.Result turretResult = null;

    @Override
    public void init() {
        // Only gets hardware and sets BRAKE/directions; no power is applied.
        Drivetrain.getInstance().init(hardwareMap);
        // Resets pose to 0,0,0 and recalibrates the IMU. Robot must be still.
        Pinpoint.INSTANCE.init(hardwareMap);
        // TODO: set real start pose for V2 (currently 0,0,0 from Pinpoint reset)

        // Gets servos/encoder and sets directions only; no power (G403).
        // A missing hardware config must not stop the OpMode: drive still works.
        try {
            TurretServos.INSTANCE.init(hardwareMap);
            turretOk = true;
        } catch (RuntimeException e) {
            turretOk = false;
            turretError = String.valueOf(e.getMessage());
        }

        hive = new HiveTargets(INITIAL_UP_CELL_BLUE, INITIAL_UP_CELL_RED);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_up)   alliance = Aliance.BLUE;
        if (gamepad1.dpad_down) alliance = Aliance.RED;
        // Track buttons here so a press held through Start doesn't trigger an action.
        lastReset = gamepad1.dpad_up;
        lastCellToggle = gamepad1.left_bumper;

        Pinpoint.INSTANCE.periodic(); // sensor read only

        // Hold Cross: turret is physically at HOME_ANGLE_DEG now. Reads the encoder; moves nothing.
        // periodic() is NOT called during init, because it sends power (even if 0).
        if (turretOk && gamepad1.cross) {
            TurretServos.INSTANCE.home(TurretEncoderTracker.HOME_ANGLE_DEG);
        }

        telemetry.addLine("Dpad UP = Blue, Dpad DOWN = Red");
        telemetry.addLine("Hold CROSS = home turret (turret at home angle)");
        telemetry.addData("Alliance", alliance);
        addPoseTelemetry();
        addTurretTelemetry();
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
            mode = (mode == RobotMode.INTAKE) ? RobotMode.SHOOT : RobotMode.INTAKE;
        }
        lastToggle = togglePressed;

        // Up CELL toggle for our alliance with edge detection: once per press.
        boolean cellPressed = gamepad1.left_bumper;
        if (cellPressed && !lastCellToggle) {
            hive.toggle(alliance);
        }
        lastCellToggle = cellPressed;

        if (turretOk) {
            TurretServos t = TurretServos.INSTANCE;
            turretResult = TurretTargetSelector.select(mode,
                    Pinpoint.INSTANCE.getPosX(), Pinpoint.INSTANCE.getPosY(), Pinpoint.INSTANCE.getHeading(),
                    alliance, hive,
                    PIVOT_FORWARD_IN, PIVOT_LEFT_IN,
                    TurretServos.MIN_DEG, TurretServos.MAX_DEG,
                    t.getAngleDeg(), t.isHomed());
            t.setTargetDeg(turretResult.targetDeg); // NaN = no target = 0 power
            t.periodic();
        }

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Mode", mode);
        addPoseTelemetry();
        addTurretTelemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        Drivetrain.getInstance().drive(0, 0, 0);
        if (turretOk) TurretServos.INSTANCE.stop();
    }

    private void addPoseTelemetry() {
        telemetry.addData("X (in)", "%.2f", Pinpoint.INSTANCE.getPosX());
        telemetry.addData("Y (in)", "%.2f", Pinpoint.INSTANCE.getPosY());
        telemetry.addData("Heading (deg, -180..180)", "%.1f", Pinpoint.INSTANCE.getHeading());
    }

    private void addTurretTelemetry() {
        if (!turretOk) {
            telemetry.addLine("TURRET: not configured (" + turretError + ")");
            return;
        }
        TurretServos t = TurretServos.INSTANCE;
        telemetry.addData("Turret homed", t.isHomed());
        telemetry.addData("Turret angle (deg)", "%.1f", t.getAngleDeg());
        telemetry.addData("Turret target (deg)", "%.1f",
                turretResult == null ? Double.NaN : turretResult.targetDeg);
        telemetry.addData("Turret status", turretResult == null ? "-" : turretResult.status);
        telemetry.addData("Up CELL", hive.getUpCell(alliance));
        telemetry.addData("Turret power", "%.2f", t.getLastPower());
    }
}
