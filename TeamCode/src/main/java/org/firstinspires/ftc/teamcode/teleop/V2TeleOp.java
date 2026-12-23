// ════════════════════════════════════════════════════════════════════════
// V2 TELEOP: the match OpMode.
// Each loop: drive, buttons, intake + shooter, turret, wedge, screen.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.Utils.Automation;
import org.firstinspires.ftc.teamcode.Utils.Automation.BallCounter;
import org.firstinspires.ftc.teamcode.Utils.Automation.IntakeTransferController;
import org.firstinspires.ftc.teamcode.Utils.Automation.RobotMode;
import org.firstinspires.ftc.teamcode.Utils.Automation.ShootSequence;
import org.firstinspires.ftc.teamcode.Utils.Automation.UnjamHold;
import org.firstinspires.ftc.teamcode.Utils.BrushlandColorSensor;
import org.firstinspires.ftc.teamcode.Utils.DistanceSensor;
import org.firstinspires.ftc.teamcode.Utils.Leds.LedStatus;
import org.firstinspires.ftc.teamcode.Utils.Leds.PrismLeds;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge.WedgeLogic;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge.WedgeLogic.WedgeState;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Hood;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.HoodSelector;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.ShotTables;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretServos;
import org.firstinspires.ftc.teamcode.robot.V2Turret.HiveTargets;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretAim;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretTargetSelector;
import org.firstinspires.ftc.teamcode.robot.V2Turret;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.robot.Transfer;

import java.util.Locale;

/**
 * Nothing moves in init (G403). A missing part shows on the screen and never stops driving.
 * NaN settings mean "do not move that part". NOT verified on the robot.
 */
@TeleOp(name = "V2 TeleOp", group = "V2")
public class V2TeleOp extends OpMode {
    // ════════════════════════════════════════════════════════════════════════
    // SETTINGS
    // ════════════════════════════════════════════════════════════════════════

    public static final String[] BUTTONS = {
            "Left stick = drive / strafe   Right stick X = turn (full speed)",
            "Triangle = INTAKE on (stays on)   Circle = KILL all mechanisms (drive still works)",
            "Square = shoot mode, wait for READY, then hold Square = FIRE",
            "Dpad up = wedge DOWN (deployed)   Dpad down = wedge UP (stowed)",
            "Right bumper = shoot mode on / off   Left bumper = switch up CELL",
            "Hold Cross = fire override (shoot mode only)",
            "Hold Left trigger = UNJAM: intake + transfer reverse, gate closed (release = back to before)",
            "Options = reset position at our corner   Share = ball count to 0",
    };
    public static final String[] INIT_BUTTONS = {
            "INIT: Dpad up = BLUE, Dpad down = RED",
            "INIT: hold Cross = home turret (turret facing forward, toward the intake)",
    };

    // From the old robot; confirm on the BIOBUZZ field.
    private static final Pose2D BLUE_CORNER = new Pose2D(DistanceUnit.INCH, 135.5, 9, AngleUnit.DEGREES, 0);
    private static final Pose2D RED_CORNER  = new Pose2D(DistanceUnit.INCH, 8.5,   9, AngleUnit.DEGREES, 180);

    private static final double TRIGGER_PRESSED = 0.3;

    /** Seconds, used only without flywheels. */
    public static final double FAKE_REV_SECONDS = 2.0;

    // UNVERIFIED. EMPTY_DEBOUNCE_SEC must stay NaN: a number makes shoot mode fire without Square.
    private static final double EMPTY_DEBOUNCE_SEC       = Double.NaN;
    private static final double RUN_ON_SEC               = 0.0;
    private static final double GATE_OPEN_DELAY_SEC      = 0.0;
    private static final double TRANSFER_START_DELAY_SEC = 0.0;
    /** Only applied when the flywheels are fitted. */
    private static final boolean REQUIRE_SHOOTER_READY   = true;
    /** No flywheels: true = feed after the fake spin-up, false = never feed. */
    private static final boolean FEED_WITHOUT_SHOOTER    = true;
    private static final boolean TRANSFER_WAITS_FOR_GATE = true;

    // UNVERIFIED; find with Tune: V2 Shooter Data.
    private static final double FLYWHEEL_BANG_BAND_TPS  = Double.NaN; // NaN = flywheel off
    private static final double FLYWHEEL_READY_TOL_TPS  = Double.NaN; // NaN = never READY
    private static final double FLYWHEEL_DROP_TOL_TPS   = Double.NaN; // NaN = never READY
    private static final double FLYWHEEL_READY_HOLD_SEC = Double.NaN; // NaN = never READY
    private static final double FLYWHEEL_FALLBACK_TPS   = Double.NaN; // distance unknown; NaN = off
    private static final double FLYWHEEL_MAX_TPS        = Double.NaN; // hard cutoff; NaN = flywheel off

    // ════════════════════════════════════════════════════════════════════════
    // STATE
    // ════════════════════════════════════════════════════════════════════════

    private boolean started = false;
    private String loopError = "";
    private long lastLoopNanos = 0;
    private double loopMs = Double.NaN;

    private Aliance alliance = Aliance.BLUE;
    private final HiveTargets hive = HiveTargets.createV2(); // UNSET, UNVERIFIED

    private boolean driveOk = false, pinpointOk = false;
    private String driveError = "", pinpointError = "";

    private boolean intakeOk = false, transferOk = false, gateOk = false;
    private String intakeError = "", transferError = "", gateError = "", countError = "";
    private IntakeTransferController itc;
    private IntakeTransferController.Output itcOut = null;
    private final ShootSequence sequence = new ShootSequence(FAKE_REV_SECONDS);
    private final UnjamHold unjamHold = new UnjamHold();
    private boolean unjam = false;
    private RobotMode mode = RobotMode.INTAKE;

    private boolean shooterOk = false, flywheelFitted = false;
    private String shooterError = "";
    private DistanceTable hoodTable;
    private FlywheelController flywheel;
    private HoodSelector hoodSelector;
    private FlywheelController.Output flyOut = null;
    private HoodSelector.Result hoodResult = null;
    private double shotDistanceIn = Double.NaN;
    private boolean shooterReady = false;

    private boolean turretOk = false;
    private String turretError = "";
    private TurretTargetSelector.Result turretResult = null;

    private boolean wedgeOk = false;
    private String wedgeError = "";
    private WedgeState wedgeState = WedgeState.UNKNOWN;
    private WedgeLogic.Output wedgeOut = null;

    private final PrismLeds leds = new PrismLeds();
    private final LedStatus.Selector ledSelector = new LedStatus.Selector();

    private boolean lTriangle, lCircle, lSquare, lUp, lDown, lRb, lLb, lOptions, lShare;

    // ════════════════════════════════════════════════════════════════════════
    // INIT: nothing moves (G403)
    // ════════════════════════════════════════════════════════════════════════

    @Override
    public void init() {
        initDrive();
        initIntakePath();
        initShooter();
        initController();
        try {
            TurretServos.INSTANCE.init(hardwareMap);
            turretOk = true;
        } catch (RuntimeException e) {
            turretError = String.valueOf(e.getMessage());
        }
        try {
            FlowerWedge.INSTANCE.init(hardwareMap);
            wedgeOk = true;
        } catch (RuntimeException e) {
            wedgeError = String.valueOf(e.getMessage());
        }
        try {
            leds.init(hardwareMap);
        } catch (RuntimeException e) {
        }
    }

    /** The Pinpoint resets to 0,0,0 here, so keep the robot still. */
    private void initDrive() {
        try {
            Drivetrain.getInstance().init(hardwareMap);
            driveOk = true;
        } catch (RuntimeException e) {
            driveError = String.valueOf(e.getMessage());
        }
        // TODO: set the real start pose for V2 (0,0,0 after the reset)
        try {
            Pinpoint.INSTANCE.init(hardwareMap);
            pinpointOk = true;
        } catch (RuntimeException e) {
            pinpointError = String.valueOf(e.getMessage());
        }
    }

    private void initIntakePath() {
        try {
            Intake.INSTANCE.init(hardwareMap);
            intakeOk = true;
        } catch (RuntimeException e) {
            intakeError = String.valueOf(e.getMessage());
        }
        try {
            Transfer.INSTANCE.init(hardwareMap);
            transferOk = true;
        } catch (RuntimeException e) {
            transferError = String.valueOf(e.getMessage());
        }
        try {
            Gate.INSTANCE.init(hardwareMap);
            gateOk = true;
        } catch (RuntimeException e) {
            gateError = String.valueOf(e.getMessage());
        }
        DistanceSensor.INSTANCE.init(hardwareMap);
        BrushlandColorSensor.INSTANCE.init(hardwareMap);
    }

    /** A bad constant disables only the shooter. */
    private void initShooter() {
        try {
            Flywheel.INSTANCE.init(hardwareMap);
            Hood.INSTANCE.init(hardwareMap);
            DistanceTable speedTable = new DistanceTable();
            hoodTable = new DistanceTable();
            ShotTables.loadSpeed(speedTable);
            ShotTables.loadHood(hoodTable);
            FlywheelController.Config c = new FlywheelController.Config();
            c.bangBandTps = FLYWHEEL_BANG_BAND_TPS;
            c.readyTolTps = FLYWHEEL_READY_TOL_TPS;
            c.dropTolTps = FLYWHEEL_DROP_TOL_TPS;
            c.readyHoldSec = FLYWHEEL_READY_HOLD_SEC;
            c.fallbackTps = FLYWHEEL_FALLBACK_TPS;
            c.maxTps = FLYWHEEL_MAX_TPS;
            c.mismatchTps = Flywheel.MISMATCH_TPS;
            c.mismatchHoldSec = Flywheel.MISMATCH_HOLD_SEC;
            c.minSpinupTps = Flywheel.MIN_SPINUP_TPS;
            c.spinupTimeoutSec = Flywheel.SPINUP_TIMEOUT_SEC;
            flywheel = new FlywheelController(c, speedTable);
            hoodSelector = new HoodSelector(Hood.MIN_POS, Hood.MAX_POS);
            shooterOk = true;
        } catch (RuntimeException e) {
            shooterError = String.valueOf(e.getMessage());
        }
        flywheelFitted = shooterOk && Flywheel.INSTANCE.isConfigured();
    }

    private void initController() {
        IntakeTransferController.Config c = new IntakeTransferController.Config();
        c.digitalCounter = Automation.counterConfig();
        c.emptyDebounceSec = EMPTY_DEBOUNCE_SEC;
        c.runOnSec = RUN_ON_SEC;
        c.gateOpenDelaySec = GATE_OPEN_DELAY_SEC;
        c.requireShooterReady = Automation.requireShooterReady(
                REQUIRE_SHOOTER_READY, flywheelFitted, FEED_WITHOUT_SHOOTER);
        c.transferWaitsForGate = TRANSFER_WAITS_FOR_GATE;
        c.transferStartDelaySec = TRANSFER_START_DELAY_SEC;
        c.transferFullPower = Transfer.POWER;
        c.transferLowPower = Transfer.INTAKE_TRANSFER_POWER;
        try {
            itc = new IntakeTransferController(c);
        } catch (IllegalArgumentException e) {
            // Bad constant: no ball count and no transfer, but driving works.
            c.digitalCounter = new BallCounter.Config();
            c.transferFullPower = Double.NaN;
            c.transferLowPower = Double.NaN;
            countError = "BAD CONSTANT (no count, transfer 0): " + e.getMessage();
            itc = new IntakeTransferController(c);
        }
    }

    /** Sends nothing to a motor or servo (G403). */
    @Override
    public void init_loop() {
        if (gamepad1.dpad_up)   alliance = Aliance.BLUE;
        if (gamepad1.dpad_down) alliance = Aliance.RED;
        edges(); // tracked here so a press held through Start does not count

        updatePose();
        readBallSensors();
        if (shooterOk) Flywheel.INSTANCE.update();
        if (turretOk) {
            // Follows a turret moved by hand. No power.
            TurretServos.INSTANCE.observe();
            if (gamepad1.cross) TurretServos.INSTANCE.home(TurretEncoderTracker.HOME_ANGLE_DEG);
        }
        show();
    }

    @Override
    public void start() {
        started = true;
    }

    // ════════════════════════════════════════════════════════════════════════
    // LOOP
    // ════════════════════════════════════════════════════════════════════════

    @Override
    public void loop() {
        // Drive first, so nothing else can stop it.
        driveStep();
        updatePose();

        boolean[] e = edges();
        double now = getRuntime();
        if (e[7] && pinpointOk) Pinpoint.INSTANCE.updatePosition(alliance == Aliance.BLUE ? BLUE_CORNER : RED_CORNER);
        if (e[6]) hive.toggle(alliance);
        if (e[8]) itc.resetCount();
        if (e[5]) sequence.toggleShootMode(now);
        sequence.update(now, e[0], e[1], e[2], gamepad1.square, flywheelFitted ? shooterReady : null);
        unjam = unjamHold.update(gamepad1.left_trigger > TRIGGER_PRESSED, e[1]);

        // Each guarded, so one fault does not stop the others.
        try {
            mechanismStep(now);
        } catch (RuntimeException ex) {
            loopError = "intake / shooter: " + ex.getMessage();
            stopMechanisms();
        }
        try {
            turretStep();
        } catch (RuntimeException ex) {
            loopError = "turret: " + ex.getMessage();
            stopTurret(); // CR servos keep their last power
        }
        try {
            wedgeStep(e[3], e[4]);
        } catch (RuntimeException ex) {
            loopError = "wedge: " + ex.getMessage();
        }

        long nanos = System.nanoTime();
        loopMs = lastLoopNanos == 0 ? Double.NaN : (nanos - lastLoopNanos) / 1e6;
        lastLoopNanos = nanos;
        show();
    }

    private void driveStep() {
        if (!driveOk) return;
        try {
            Drivetrain.getInstance().drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        } catch (RuntimeException ex) {
            loopError = "drive: " + ex.getMessage();
        }
    }

    private void mechanismStep(double now) {
        readBallSensors();
        mode = sequence.mode();
        boolean run = sequence.getState() != ShootSequence.State.IDLE;

        double tps1 = Double.NaN, tps2 = Double.NaN;
        shotDistanceIn = TurretAim.distanceToUpCellIn(poseX(), poseY(), poseHeading(),
                TurretServos.PIVOT_FORWARD_IN, TurretServos.PIVOT_LEFT_IN, hive, alliance);
        if (shooterOk) {
            Flywheel.INSTANCE.update();
            tps1 = Flywheel.INSTANCE.getVelocity1Tps(); // both encoders, never the average
            tps2 = Flywheel.INSTANCE.getVelocity2Tps();
        }

        IntakeTransferController.Inputs in = new IntakeTransferController.Inputs();
        DistanceSensor.INSTANCE.fill(in.digital);
        BrushlandColorSensor.INSTANCE.fill(in.digital);
        in.gateConfigured = gateOk && Gate.INSTANCE.isConfigured();
        in.manualIntake = run;                                             // latched on until Circle
        in.feed = sequence.getState() == ShootSequence.State.FIRING;       // Square held once READY
        in.fireOverride = gamepad1.cross;                                  // SHOOT only
        in.unjam = unjam;                                                  // the sequence state is kept
        Automation.CycleResult cycle = Automation.cycleStep(mode, now, shotDistanceIn, tps1, tps2, in, itc,
                shooterOk ? flywheel : null, shooterOk ? hoodSelector : null, shooterOk ? hoodTable : null);
        itcOut = cycle.intake;
        flyOut = cycle.flywheel;
        hoodResult = cycle.hood;
        if (cycle.mode == RobotMode.INTAKE) sequence.shootEnded(); // the magazine is empty
        mode = cycle.mode;
        if (cycle.shooterReady && !shooterReady) gamepad1.rumbleBlips(1);
        shooterReady = cycle.shooterReady;

        if (run || unjam) {
            if (intakeOk) {
                if (itcOut.intakePower > 0)      Intake.INSTANCE.on();
                else if (itcOut.intakePower < 0) Intake.INSTANCE.reverse();
                else                             Intake.INSTANCE.idle();
            }
            if (transferOk) Transfer.INSTANCE.apply(itcOut);
        } else {
            if (intakeOk) Intake.INSTANCE.idle();
            if (transferOk) Transfer.INSTANCE.stop();
        }
        if (gateOk) Gate.INSTANCE.apply(itcOut);

        if (shooterOk) {
            Flywheel.INSTANCE.setPower(cycle.flywheelPower);
            Hood.INSTANCE.command(hoodResult.position);
        }
    }

    /** Tracks our up CELL in intake and shoot mode, flywheel on or off. No target after Circle. */
    private void turretStep() {
        if (!turretOk) return;
        TurretServos t = TurretServos.INSTANCE;
        turretResult = TurretTargetSelector.select(poseX(), poseY(), poseHeading(), alliance, hive,
                TurretServos.PIVOT_FORWARD_IN, TurretServos.PIVOT_LEFT_IN,
                TurretServos.MIN_DEG, TurretServos.MAX_DEG, t.getAngleDeg(), t.isHomed());
        t.setTargetDeg(sequence.isKilled() ? Double.NaN : turretResult.targetDeg); // NaN = power 0
        t.periodic();
    }

    /** Dpad up = DOWN (deployed), Dpad down = UP (stowed). */
    private void wedgeStep(boolean upEdge, boolean downEdge) {
        if (upEdge && !downEdge) wedgeState = WedgeState.DOWN;
        else if (downEdge && !upEdge) wedgeState = WedgeState.UP;
        wedgeOut = FlowerWedge.outputFor(wedgeState);
        if (wedgeOk) FlowerWedge.INSTANCE.command(wedgeOut);
    }

    // ════════════════════════════════════════════════════════════════════════
    // STOP
    // ════════════════════════════════════════════════════════════════════════

    @Override
    public void stop() {
        try {
            if (driveOk) Drivetrain.getInstance().drive(0, 0, 0);
        } catch (RuntimeException e) {
            // keep stopping the rest
        }
        stopMechanisms();
        stopTurret();
        try {
            leds.off();
        } catch (RuntimeException e) {
            // never block stop
        }
    }

    private void stopTurret() {
        try {
            if (turretOk) TurretServos.INSTANCE.stop();
        } catch (RuntimeException e) {
            loopError = "turret stop: " + e.getMessage();
        }
    }

    /** Servos hold their last position. */
    private void stopMechanisms() {
        try {
            if (intakeOk) Intake.INSTANCE.idle();
        } catch (RuntimeException e) {
            loopError = "intake stop: " + e.getMessage();
        }
        try {
            if (transferOk) Transfer.INSTANCE.stop();
        } catch (RuntimeException e) {
            loopError = "transfer stop: " + e.getMessage();
        }
        try {
            if (shooterOk) Flywheel.INSTANCE.stop();
        } catch (RuntimeException e) {
            loopError = "flywheel stop: " + e.getMessage();
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // HELPERS
    // ════════════════════════════════════════════════════════════════════════

    /**
     * True on the loop a button goes down:
     * Triangle, Circle, Square, Dpad up, Dpad down, Right bumper, Left bumper, Options, Share.
     */
    private boolean[] edges() {
        boolean t = gamepad1.triangle, c = gamepad1.circle, s = gamepad1.square;
        boolean u = gamepad1.dpad_up, d = gamepad1.dpad_down, r = gamepad1.right_bumper, l = gamepad1.left_bumper;
        boolean o = gamepad1.options, h = gamepad1.share;
        boolean[] e = { t && !lTriangle, c && !lCircle, s && !lSquare, u && !lUp, d && !lDown,
                r && !lRb, l && !lLb, o && !lOptions, h && !lShare };
        lTriangle = t; lCircle = c; lSquare = s; lUp = u; lDown = d; lRb = r; lLb = l; lOptions = o; lShare = h;
        return e;
    }

    private void updatePose() {
        if (!pinpointOk) return;
        try {
            Pinpoint.INSTANCE.periodic();
        } catch (RuntimeException e) {
            pinpointOk = false;
            pinpointError = "read failed: " + e.getMessage();
        }
    }

    // NaN without a Pinpoint, so nothing aims with a made-up position.
    private double poseX() { return pinpointOk ? Pinpoint.INSTANCE.getPosX() : Double.NaN; }
    private double poseY() { return pinpointOk ? Pinpoint.INSTANCE.getPosY() : Double.NaN; }
    private double poseHeading() { return pinpointOk ? Pinpoint.INSTANCE.getHeading() : Double.NaN; }

    private void readBallSensors() {
        DistanceSensor.INSTANCE.update();
        BrushlandColorSensor.INSTANCE.update();
    }

    private void updateLeds() {
        if (!leds.isConfigured()) {
            telemetry.addData("LEDs", leds.describe());
            return;
        }
        try {
            LedStatus.Inputs li = new LedStatus.Inputs();
            li.mode = mode;
            li.ballCount = itc.isCountAvailable() ? ballCount() : 0;
            li.shooterReady = shooterReady;
            li.fireOverride = itcOut != null && itcOut.status == IntakeTransferController.Status.FIRE_OVERRIDE;
            li.fault = LedStatus.isFault(turretOk ? TurretServos.INSTANCE.getGuardStatus() : null,
                    flyOut == null ? null : flyOut.status) || itc.isEntryStuck();
            li.alliance = alliance;
            li.hardwareNotConfigured = !(turretOk && intakeOk && transferOk && gateOk && wedgeOk && flywheelFitted
                    && DistanceSensor.INSTANCE.isPresent() && BrushlandColorSensor.INSTANCE.found() > 0);
            leds.show(ledSelector.update(li, getRuntime()));
        } catch (RuntimeException e) {
            // LEDs must never stop the loop
        }
        telemetry.addData("LEDs", leds.describe());
    }

    private int ballCount() { return itcOut != null ? itcOut.count : itc.getCount(); }

    // ════════════════════════════════════════════════════════════════════════
    // SCREEN
    // ════════════════════════════════════════════════════════════════════════

    private void show() {
        if (turretOk && !TurretServos.INSTANCE.isHomed()) {
            telemetry.addLine("*** TURRET NOT HOMED — HOLD CROSS ***"
                    + (started ? " (INIT only: restart the OpMode)" : ""));
        }
        telemetry.addData("State", !started ? "INIT (nothing moves)" : sequence.getState() + stateNote());
        telemetry.addData("Alliance / up CELL", alliance + " / " + hive.getUpCell(alliance));
        if (!loopError.isEmpty()) telemetry.addData("LAST ERROR", loopError);
        for (String b : started ? BUTTONS : INIT_BUTTONS) telemetry.addLine(b);
        showDrive();
        showIntakePath();
        showWedge();
        showShooter();
        showTurret();
        updateLeds();
        telemetry.update();
    }

    private String stateNote() {
        switch (sequence.getState()) {
            case REVVING:
                if (flywheelFitted) return " (waiting for the flywheels)";
                double left = sequence.revRemainingSec(getRuntime());
                return Double.isNaN(left) ? " (never READY)" : String.format(Locale.US, " (fake rev, %.1f s left)", left);
            case READY:
                return " (hold Square to fire)";
            default:
                return sequence.isKilled() ? " (KILLED)" : "";
        }
    }

    private void showDrive() {
        if (!driveOk) telemetry.addLine("DRIVE: not configured (" + driveError + ")");
        if (!pinpointOk) {
            telemetry.addLine("PINPOINT: not configured (" + pinpointError + "): no aiming");
        } else {
            telemetry.addData("X / Y / heading", "%.1f / %.1f / %.1f", poseX(), poseY(), poseHeading());
        }
        if (started) telemetry.addData("Loop (ms)", "%.1f", loopMs);
    }

    private void showIntakePath() {
        if (!countError.isEmpty()) telemetry.addLine(countError);
        if (itcOut != null) {
            telemetry.addData("Intake status", itcOut.status);
            telemetry.addData("Gate / transfer", "%s / %s %.2f", itcOut.gate, itcOut.transferLevel,
                    transferOk ? Transfer.INSTANCE.getLastPower() : 0.0);
        }
        if (itcOut != null && itcOut.status == IntakeTransferController.Status.UNJAM) {
            telemetry.addLine("*** UNJAM: intake and transfer in reverse, gate closed ***");
        }
        if (itc.isCountAvailable()) {
            telemetry.addData("Balls", "%d / %d", ballCount(), BallCounter.MAX_BALLS);
        } else {
            telemetry.addData("Balls", "UNAVAILABLE (entry beam missing, times unset or stuck)");
        }
        if (itc.isEntryStuck()) telemetry.addLine("ENTRY BEAM STUCK BLOCKED: counting stopped until it clears");
        if (itc.isCountResetWarning()) telemetry.addLine(IntakeTransferController.COUNT_RESET_WARNING);
        if (!intakeOk) telemetry.addLine("INTAKE: not configured (" + intakeError + ")");
        if (!transferOk) {
            telemetry.addLine("TRANSFER: not configured (" + transferError + ")");
        } else {
            if (!Transfer.isPowerSet()) telemetry.addLine("FULL TRANSFER POWER NOT SET (Transfer.POWER): 0 while firing");
            if (Double.isNaN(Transfer.INTAKE_TRANSFER_POWER)) {
                telemetry.addLine("LOW TRANSFER POWER NOT SET (Transfer.INTAKE_TRANSFER_POWER): 0 while intaking");
            }
        }
        if (!gateOk) {
            telemetry.addLine("GATE: not configured (" + gateError + "): firing blocked");
        } else if (!Gate.INSTANCE.isConfigured()) {
            telemetry.addLine("FIRING BLOCKED: set gate open position (Gate.OPEN_POS)");
        }
        telemetry.addData("Entry beam", DistanceSensor.INSTANCE.describe());
        telemetry.addData("Exit sensors (- = not fitted)", BrushlandColorSensor.INSTANCE.describe());
    }

    private void showWedge() {
        if (!wedgeOk) {
            telemetry.addLine("WEDGE: not configured (" + wedgeError + ")");
        } else {
            telemetry.addData("Wedge", wedgeState == WedgeState.UNKNOWN ? "nothing sent yet"
                    : wedgeState + " sent (" + (wedgeOut == null ? "-" : wedgeOut.status) + ")");
        }
    }

    private void showShooter() {
        if (itcOut != null && itcOut.status == IntakeTransferController.Status.FIRE_OVERRIDE) {
            telemetry.addLine(itcOut.transferLevel == IntakeTransferController.TransferLevel.FULL
                    ? "*** OVERRIDE: firing ***" : "*** OVERRIDE: gate cannot open, transfer held at low ***");
        }
        if (!shooterOk) {
            telemetry.addLine("SHOOTER: error (" + shooterError + ")");
            return;
        }
        Flywheel f = Flywheel.INSTANCE;
        if (!flywheelFitted) {
            telemetry.addLine("FLYWHEELS: not configured, " + (FEED_WITHOUT_SHOOTER ? "using the fake rev" : "feed blocked")
                    + " (" + f.getError() + ")");
        } else {
            telemetry.addData("Flywheel", "%s%s, power %.2f", flyOut == null ? "-" : flyOut.status,
                    flyOut != null && flyOut.usingFallback ? " (fallback)" : "", f.getLastPower());
            telemetry.addData("Flywheel target / 1 / 2 (tps)", "%.0f / %.0f / %.0f",
                    flyOut == null ? Double.NaN : flyOut.targetTps, f.getVelocity1Tps(), f.getVelocity2Tps());
            if (f.isMismatch()) telemetry.addLine("FLYWHEEL ENCODER MISMATCH: never READY");
            if (Double.isNaN(FLYWHEEL_MAX_TPS)) telemetry.addLine("FLYWHEEL_MAX_TPS UNSET: flywheel off");
            if (Double.isNaN(Flywheel.MISMATCH_TPS)) telemetry.addLine("MISMATCH_TPS UNSET: never READY");
            if (Double.isNaN(Flywheel.MIN_SPINUP_TPS) || Double.isNaN(Flywheel.SPINUP_TIMEOUT_SEC)) {
                telemetry.addLine("SPIN-UP CHECK UNSET (MIN_SPINUP_TPS / SPINUP_TIMEOUT_SEC): flywheel off");
            }
            if (flyOut != null && flyOut.status == FlywheelController.Status.ENCODER_DEAD) {
                telemetry.addLine("FLYWHEEL ENCODERS DEAD: power 0 until you leave shoot mode");
            }
        }
        telemetry.addData("Shot distance (in)", Double.isNaN(shotDistanceIn)
                ? "unknown (no position, target or pivot)" : String.format(Locale.US, "%.1f", shotDistanceIn));
        Hood h = Hood.INSTANCE;
        telemetry.addData("Hood", !h.isPresent() ? "not configured (" + h.getError() + ")"
                : !h.isConfigured() ? "limits unset: nothing sent"
                : (hoodResult == null ? "-" : hoodResult.status) + String.format(Locale.US, ", sent %.3f", h.getLastPosition()));
    }

    private void showTurret() {
        if (!turretOk) {
            telemetry.addLine("TURRET: not configured (" + turretError + ")");
            return;
        }
        TurretServos t = TurretServos.INSTANCE;
        telemetry.addData("Turret", "%s, homed %s, power %.2f",
                turretResult == null ? "-" : turretResult.status, t.isHomed(), t.getLastPower());
        telemetry.addData("Turret angle / target (deg)", "%.1f / %.1f", t.getAngleDeg(),
                turretResult == null ? Double.NaN : turretResult.targetDeg);
        V2Turret.GuardStatus g = t.getGuardStatus();
        if (g == V2Turret.GuardStatus.THRESHOLDS_UNSET) {
            telemetry.addLine("TURRET GUARD UNSET (TurretServos RUNAWAY_* / STALL_*): power 0");
        } else if (g != null && g != V2Turret.GuardStatus.OK) {
            telemetry.addLine("TURRET " + g + ": power 0. Check the encoder, restart the OpMode and hold Cross in init");
        }
    }
}
