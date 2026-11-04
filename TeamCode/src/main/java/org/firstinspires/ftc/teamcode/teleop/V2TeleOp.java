package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.Utils.TurretAiming.HiveTargets;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.SensorPairCombiner;
import org.firstinspires.ftc.teamcode.Utils.RobotMode;
import org.firstinspires.ftc.teamcode.Utils.TurretControl.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.Utils.TurretAiming.TurretTargetSelector;
import org.firstinspires.ftc.teamcode.robot.IntakeHardware.BallSensors;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.IntakeHardware.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;
import org.firstinspires.ftc.teamcode.robot.IntakeHardware.TransferMotor;
import org.firstinspires.ftc.teamcode.robot.TurretHardware.TurretServos;

/**
 * V2 TeleOp: robot-centric drive + Pinpoint odometry + V2 turret (TurretServos)
 * + intake / transfer / gate / ball sensors (Stage E Part 4; 4 ball sensors in Stage E1).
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

    // ── Intake / transfer / gate placeholders (ALL UNVERIFIED) ──
    // Sensor thresholds live in BallSensors; transfer power in TransferMotor; gate positions in Gate.
    private static final double PRESENT_DEBOUNCE_SEC = Double.NaN; // UNVERIFIED; NaN = unset
    private static final double ABSENT_DEBOUNCE_SEC  = Double.NaN; // UNVERIFIED; NaN = unset
    private static final double EMPTY_DEBOUNCE_SEC   = Double.NaN; // UNVERIFIED; NaN = unset
    private static final double RUN_ON_SEC           = 0.0;        // UNVERIFIED (team default 0)
    private static final double GATE_OPEN_DELAY_SEC  = 0.0;        // UNVERIFIED
    private static final boolean REQUIRE_SHOOTER_READY   = false;  // shooter is a later stage
    private static final boolean TRANSFER_WAITS_FOR_GATE = true;
    private static final double TRIGGER_PRESSED = 0.3;

    private Aliance alliance = Aliance.BLUE;
    private RobotMode mode = RobotMode.INTAKE;
    private boolean lastToggle = false;
    private boolean lastReset = false;
    private boolean lastCellToggle = false;

    private HiveTargets hive;
    private boolean turretOk = false;
    private String turretError = "";
    private TurretTargetSelector.Result turretResult = null;

    private boolean intakeOk = false, transferOk = false, gateOk = false, sensorsOk = false;
    private String intakeError = "", transferError = "", gateError = "", sensorsError = "";
    private IntakeTransferController itc;
    private IntakeTransferController.Output itcOut = null;
    private boolean lastCountReset = false;
    private long lastLoopNanos = 0; // telemetry only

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

        // Intake path: each part separately, so a missing one never blocks driving or the others.
        // Intake and transfer send power 0 only; the gate sends NO position (G403).
        try {
            Intake.INSTANCE.init(hardwareMap);
            intakeOk = true;
        } catch (RuntimeException e) {
            intakeOk = false;
            intakeError = String.valueOf(e.getMessage());
        }
        try {
            TransferMotor.INSTANCE.init(hardwareMap);
            transferOk = true;
        } catch (RuntimeException e) {
            transferOk = false;
            transferError = String.valueOf(e.getMessage());
        }
        try {
            Gate.INSTANCE.init(hardwareMap);
            gateOk = true;
        } catch (RuntimeException e) {
            gateOk = false;
            gateError = String.valueOf(e.getMessage());
        }
        try {
            BallSensors.INSTANCE.init(hardwareMap); // a missing sensor just reads NaN
            sensorsOk = true;
        } catch (RuntimeException e) {
            sensorsOk = false;
            sensorsError = String.valueOf(e.getMessage());
        }

        IntakeTransferController.Config c = new IntakeTransferController.Config();
        c.sensor1ThresholdIn = BallSensors.SENSOR1_THRESHOLD_IN;
        c.sensor2ThresholdIn = BallSensors.SENSOR2_THRESHOLD_IN;
        c.presentDebounceSec = PRESENT_DEBOUNCE_SEC;
        c.absentDebounceSec = ABSENT_DEBOUNCE_SEC;
        c.emptyDebounceSec = EMPTY_DEBOUNCE_SEC;
        c.runOnSec = RUN_ON_SEC;
        c.gateOpenDelaySec = GATE_OPEN_DELAY_SEC;
        c.requireShooterReady = REQUIRE_SHOOTER_READY;
        c.transferWaitsForGate = TRANSFER_WAITS_FOR_GATE;
        itc = new IntakeTransferController(c);
        itcOut = null;
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_up)   alliance = Aliance.BLUE;
        if (gamepad1.dpad_down) alliance = Aliance.RED;
        // Track buttons here so a press held through Start doesn't trigger an action.
        lastReset = gamepad1.dpad_up;
        lastCellToggle = gamepad1.left_bumper;
        lastCountReset = gamepad1.triangle;

        Pinpoint.INSTANCE.periodic(); // sensor read only
        // Ball sensors: reads only. No intake / transfer / gate calls during init (G403).
        if (sensorsOk) BallSensors.INSTANCE.update();

        // periodic() is NOT called during init, because it sends power (even if 0).
        if (turretOk) {
            // 1. Track the encoder every init loop, no power, so a hand-moved turret keeps its turn count.
            TurretServos.INSTANCE.observe();
            // 2. Hold Cross: turret is physically at HOME_ANGLE_DEG now. Reads the encoder; moves nothing.
            if (gamepad1.cross) {
                TurretServos.INSTANCE.home(TurretEncoderTracker.HOME_ANGLE_DEG);
            }
        }

        telemetry.addLine("Dpad UP = Blue, Dpad DOWN = Red");
        telemetry.addLine("Hold CROSS = home turret (turret at home angle)");
        telemetry.addData("Alliance", alliance);
        addPoseTelemetry();
        addTurretTelemetry();
        addIntakeTelemetry();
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

        // Ball count reset with edge detection: once per Triangle press.
        boolean countResetPressed = gamepad1.triangle;
        if (countResetPressed && !lastCountReset) {
            itc.resetCount();
        }
        lastCountReset = countResetPressed;

        // Intake / transfer / gate. The controller may switch SHOOT -> INTAKE when the magazine empties.
        if (sensorsOk) BallSensors.INSTANCE.update();
        IntakeTransferController.Inputs in = new IntakeTransferController.Inputs();
        in.mode = mode;
        in.nowSec = getRuntime();
        // Each position's two sensors combined into one distance (SensorPairCombiner, Stage E1).
        in.sensor1DistIn = sensorsOk ? BallSensors.INSTANCE.getEntry().distIn : Double.NaN;
        in.sensor2DistIn = sensorsOk ? BallSensors.INSTANCE.getTop().distIn : Double.NaN;
        in.gateConfigured = gateOk && Gate.INSTANCE.isConfigured();
        in.shooterReady = false; // no shooter yet (later stage)
        in.manualIntake = gamepad1.right_trigger > TRIGGER_PRESSED;
        in.intakeReverse = gamepad1.left_trigger > TRIGGER_PRESSED;
        in.transferReverse = gamepad1.circle;
        in.feed = gamepad1.square;
        itcOut = itc.update(in);
        mode = itcOut.requestedMode;

        if (intakeOk) {
            if (itcOut.intakePower > 0)      Intake.INSTANCE.on();
            else if (itcOut.intakePower < 0) Intake.INSTANCE.reverse();
            else                             Intake.INSTANCE.idle();
        }
        if (transferOk) TransferMotor.INSTANCE.setDir(itcOut.transferDir);
        // First gate command goes out here, on the first loop after Start (never in init, G403).
        if (gateOk) Gate.INSTANCE.command(itcOut.gate);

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

        long nowNanos = System.nanoTime();
        double loopMs = lastLoopNanos == 0 ? Double.NaN : (nowNanos - lastLoopNanos) / 1e6;
        lastLoopNanos = nowNanos;

        telemetry.addData("Loop (ms)", "%.1f", loopMs); // check on the robot with all 4 ball sensors
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Mode", mode);
        addPoseTelemetry();
        addTurretTelemetry();
        addIntakeTelemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        Drivetrain.getInstance().drive(0, 0, 0);
        if (turretOk) TurretServos.INSTANCE.stop();
        if (intakeOk) Intake.INSTANCE.idle();
        if (transferOk) TransferMotor.INSTANCE.stop();
        // Gate: no command on stop.
    }

    private void addIntakeTelemetry() {
        if (itcOut != null) {
            telemetry.addData("Intake status", itcOut.status);
            telemetry.addData("Balls", "%d / 4", itcOut.count);
        } else {
            telemetry.addData("Balls", "%d / 4", itc.getCount());
        }
        if (intakeOk) {
            telemetry.addData("Intake power", itcOut == null ? "0 (init)" : String.valueOf(itcOut.intakePower));
        } else {
            telemetry.addLine("INTAKE: not configured (" + intakeError + ")");
        }
        if (!transferOk) {
            telemetry.addLine("TRANSFER: not configured (" + transferError + ")");
        } else if (!TransferMotor.isPowerSet()) {
            telemetry.addData("Transfer power", "0 (POWER unset)");
        } else {
            telemetry.addData("Transfer power", "%.2f", TransferMotor.INSTANCE.getLastPower());
        }
        if (!gateOk) {
            telemetry.addLine("GATE: not configured (" + gateError + ")");
        } else if (!Gate.INSTANCE.isConfigured()) {
            telemetry.addData("Gate", "nothing sent (positions unset)");
        } else {
            telemetry.addData("Gate", Gate.INSTANCE.getLastCommand() == null
                    ? "no command yet" : String.valueOf(Gate.INSTANCE.getLastCommand()));
        }
        if (!sensorsOk) {
            telemetry.addLine("BALL SENSORS: not configured (" + sensorsError + ")");
        } else {
            BallSensors b = BallSensors.INSTANCE;
            for (int i = 0; i < BallSensors.COUNT; i++) {
                telemetry.addData(SENSOR_LABELS[i] + " (in)", b.isPresent(i)
                        ? String.format("%.2f", b.getDistanceIn(i)) : "missing (" + b.getError(i) + ")");
            }
            addCombinedTelemetry("Entry", b.getEntry(), BallSensors.SENSOR1_THRESHOLD_IN);
            addCombinedTelemetry("Top", b.getTop(), BallSensors.SENSOR2_THRESHOLD_IN);
        }
    }

    private static final String[] SENSOR_LABELS = { "Entry A", "Entry B", "Top A", "Top B" };

    private void addCombinedTelemetry(String label, SensorPairCombiner.Result r, double thresholdIn) {
        telemetry.addData(label + " combined (" + BallSensors.COMBINE_MODE + ")", "%.2f in, %s, present %s",
                r.distIn, r.status, Double.isNaN(thresholdIn) ? "threshold unset" : String.valueOf(r.present(thresholdIn)));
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
