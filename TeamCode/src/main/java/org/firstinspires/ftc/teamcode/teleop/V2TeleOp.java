package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.HiveTargets;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.BallCounter;
import org.firstinspires.ftc.teamcode.robot.Leds.LedStatus;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.HoodSelector;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.ShotTables;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretAim;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretTargetSelector;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic.WedgeToggle;
import org.firstinspires.ftc.teamcode.robot.Intake.Wedge;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.BallSensors;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;
import org.firstinspires.ftc.teamcode.robot.Leds.PrismLeds;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.TransferMotor;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Hood;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.TurretServos;

/**
 * V2 TeleOp: robot-centric drive + Pinpoint odometry + V2 turret (TurretServos)
 * + intake / transfer / gate / ball sensors (Stage E Part 4; digital entry beam + exit sensors since the
 *   ball-count rework: counted by IntakeLogic.BallCounter, no I2C reads in the loop)
 * + shooter flywheel and hood (Stage F Part 4): the flywheel runs only in SHOOT, and the gate /
 * transfer wait for the flywheel to be READY (when the flywheel is configured).
 * + flower wedge toggle (Stage H): Dpad right, both modes, nothing sent until the first press.
 * + status LEDs (goBILDA Prism, optional): from signals already in the loop; missing = no change.
 * The old robot/Turret and Vision/Limelight are intentionally NOT initialized.
 * No actuator moves during init (G403). The turret is NOT verified on hardware, and with
 * the UNVERIFIED placeholders below it cannot move; telemetry shows why (the status).
 */
@TeleOp(name = "V2 TeleOp", group = "V2")
public class V2TeleOp extends OpMode {

    // Alliance-corner reset poses (DPad Up while running). Proven on RI5W/DECODE; confirm on BIOBUZZ field.
    private static final Pose2D BLUE_CORNER = new Pose2D(DistanceUnit.INCH, 135.5, 9, AngleUnit.DEGREES, 0);
    private static final Pose2D RED_CORNER  = new Pose2D(DistanceUnit.INCH, 8.5,   9, AngleUnit.DEGREES, 180);

    // ── Turret / target placeholders (ALL UNVERIFIED) ──
    // Pivot offset: TurretServos.PIVOT_FORWARD_IN / PIVOT_LEFT_IN. Turret limits: TurretServos.MIN_DEG /
    // MAX_DEG. HIVE CELL points and initial up CELLs: HiveTargets.createV2() in Utils/TurretLogic.TurretAiming.
    // Shared there with the shooter tuning OpMode (Stage F5), not duplicated here.

    // ── Intake / transfer / gate placeholders (ALL UNVERIFIED) ──
    // Ball-count times (debounces, stuck, merge, drift fix) live in BallSensors; transfer FULL power
    // (POWER) and LOW power (INTAKE_TRANSFER_POWER) in TransferMotor; gate positions in Gate.
    // Gate / transfer sequence + interlock: IntakeTransferController (Utils/IntakeLogic).
    private static final double EMPTY_DEBOUNCE_SEC   = Double.NaN; // UNVERIFIED; NaN = unset
    private static final double RUN_ON_SEC           = 0.0;        // UNVERIFIED (team default 0)
    private static final double GATE_OPEN_DELAY_SEC  = 0.0;        // UNVERIFIED
    private static final double TRANSFER_START_DELAY_SEC = 0.0;     // UNVERIFIED; after the gate opens
    // Gate / transfer wait for flywheel READY. Only applied when the flywheel is configured (Stage F).
    private static final boolean REQUIRE_SHOOTER_READY   = true;
    // Shooter motors missing from the config: true = feed without waiting (current behavior),
    // false = fail-closed. UNVERIFIED; flip to false once the robot is wired (Stage F5).
    private static final boolean FEED_WITHOUT_SHOOTER    = true;
    private static final boolean TRANSFER_WAITS_FOR_GATE = true;
    private static final double TRIGGER_PRESSED = 0.3;

    // ── Shooter placeholders (ALL UNVERIFIED; find with "Tune: V2 Shooter Data") ──
    // Motor names/directions and hood limits live in robot/ShooterHardware; tables in ShotTables.
    private static final double FLYWHEEL_BANG_BAND_TPS  = Double.NaN; // UNVERIFIED; NaN = flywheel off
    private static final double FLYWHEEL_READY_TOL_TPS  = Double.NaN; // UNVERIFIED; NaN = never READY
    private static final double FLYWHEEL_DROP_TOL_TPS   = Double.NaN; // UNVERIFIED; NaN = never READY
    private static final double FLYWHEEL_READY_HOLD_SEC = Double.NaN; // UNVERIFIED; NaN = never READY
    private static final double FLYWHEEL_FALLBACK_TPS   = Double.NaN; // UNVERIFIED; unknown distance, NaN = off
    // Hard overspeed cutoff on EITHER encoder (review Fix 2). Above every table / fallback speed.
    // Encoder mismatch limit: Flywheel.MISMATCH_TPS (NaN = runs, never READY).
    private static final double FLYWHEEL_MAX_TPS        = Double.NaN; // UNVERIFIED; NaN = flywheel refuses to run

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

    private boolean shooterOk = false;
    private String shooterError = "";
    private DistanceTable speedTable, hoodTable;
    private FlywheelController flywheel;
    private HoodSelector hoodSelector;
    private FlywheelController.Output flyOut = null;
    private HoodSelector.Result hoodResult = null;
    private double shotDistanceIn = Double.NaN;
    private boolean wasShooterReady = false;

    // ── Flower wedge (Stage H). Toggle button: drivers decide; change only WEDGE_BUTTON_LABEL + wedgeButton(). ──
    private static final String WEDGE_BUTTON_LABEL = "Dpad right";
    private boolean wedgeButton() { return gamepad1.dpad_right; }
    private boolean wedgeOk = false;
    private String wedgeError = "";
    private final WedgeToggle wedgeToggle = new WedgeToggle(Wedge.FIRST_PRESS_STATE);
    private WedgeLogic.Output wedgeOut = null;

    // ── Status LEDs (Prism). Optional: if missing, nothing below runs and the robot behaves as before. ──
    private final PrismLeds leds = new PrismLeds();
    private final LedStatus.Selector ledSelector = new LedStatus.Selector();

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

        hive = HiveTargets.createV2(); // shared V2 targets (UNSET, UNVERIFIED)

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
            BallSensors.INSTANCE.init(hardwareMap); // never throws: a missing sensor is skipped
            sensorsOk = true;
        } catch (RuntimeException e) {
            sensorsOk = false;
            sensorsError = String.valueOf(e.getMessage());
        }

        // Shooter: the flywheel sends power 0 only, the hood sends NO position (G403). Anything that
        // goes wrong here (missing config, bad constant) disables the shooter only; driving still works.
        try {
            Flywheel.INSTANCE.init(hardwareMap); // never throws for a missing motor
            Hood.INSTANCE.init(hardwareMap);     // never throws for a missing servo
            speedTable = new DistanceTable();
            hoodTable = new DistanceTable();
            ShotTables.loadSpeed(speedTable);
            ShotTables.loadHood(hoodTable);
            FlywheelController.Config fc = new FlywheelController.Config();
            fc.bangBandTps = FLYWHEEL_BANG_BAND_TPS;
            fc.readyTolTps = FLYWHEEL_READY_TOL_TPS;
            fc.dropTolTps = FLYWHEEL_DROP_TOL_TPS;
            fc.readyHoldSec = FLYWHEEL_READY_HOLD_SEC;
            fc.fallbackTps = FLYWHEEL_FALLBACK_TPS;
            fc.maxTps = FLYWHEEL_MAX_TPS;
            fc.mismatchTps = Flywheel.MISMATCH_TPS;
            fc.mismatchHoldSec = Flywheel.MISMATCH_HOLD_SEC;   // review Run 4
            fc.minSpinupTps = Flywheel.MIN_SPINUP_TPS;         // review Run 4
            fc.spinupTimeoutSec = Flywheel.SPINUP_TIMEOUT_SEC; // review Run 4
            flywheel = new FlywheelController(fc, speedTable);
            hoodSelector = new HoodSelector(Hood.MIN_POS, Hood.MAX_POS);
            shooterOk = true;
        } catch (RuntimeException e) {
            shooterOk = false;
            shooterError = String.valueOf(e.getMessage());
        }
        boolean flywheelConfigured = shooterOk && Flywheel.INSTANCE.isConfigured();

        // Wedge: gets both servos, sends NO position (G403). Missing = wedge disabled; driving still works.
        try {
            Wedge.INSTANCE.init(hardwareMap);
            wedgeOk = true;
        } catch (RuntimeException e) {
            wedgeOk = false;
            wedgeError = String.valueOf(e.getMessage());
        }

        // Status LEDs: never throws (missing = NOT_CONFIGURED); guarded anyway so driving can't be blocked.
        try {
            leds.init(hardwareMap);
        } catch (RuntimeException e) {
            // leds stays NOT_CONFIGURED
        }

        IntakeTransferController.Config c = new IntakeTransferController.Config();
        // Digital counting (entry beam + exit sensors); the distance thresholds are no longer used.
        c.digitalCounter = BallSensors.counterConfig();
        c.emptyDebounceSec = EMPTY_DEBOUNCE_SEC;
        c.runOnSec = RUN_ON_SEC;
        c.gateOpenDelaySec = GATE_OPEN_DELAY_SEC;
        // Without a configured flywheel: FEED_WITHOUT_SHOOTER true keeps the no-shooter behavior (gate
        // doesn't wait); false = fail-closed (shooterReady is never true, so SHOOT never feeds;
        // the fire override still works).
        c.requireShooterReady = ShooterLogicV2.requireShooterReady(
                REQUIRE_SHOOTER_READY, flywheelConfigured, FEED_WITHOUT_SHOOTER); // unit-tested (Run 3)
        c.transferWaitsForGate = TRANSFER_WAITS_FOR_GATE;
        c.transferStartDelaySec = TRANSFER_START_DELAY_SEC;
        c.transferFullPower = TransferMotor.POWER;
        c.transferLowPower = TransferMotor.INTAKE_TRANSFER_POWER;
        try {
            itc = new IntakeTransferController(c);
        } catch (IllegalArgumentException e) {
            // A bad BallSensors time or transfer power must not stop the OpMode: count "unavailable"
            // (all NaN) and transfer powers unset (transfer sends 0); drive works.
            c.digitalCounter = new BallCounter.Config();
            c.transferFullPower = Double.NaN;
            c.transferLowPower = Double.NaN;
            sensorsError = "bad ball-count or transfer-power constant: " + e.getMessage();
            sensorsOk = false;
            transferError = "bad transfer-power constant (transfer sends 0): " + e.getMessage();
            itc = new IntakeTransferController(c);
        }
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
        wedgeToggle.update(wedgeButton(), false); // tracked only; no state change, no command (G403)

        Pinpoint.INSTANCE.periodic(); // sensor read only
        // Ball sensors: reads only. No intake / transfer / gate calls during init (G403).
        readBallSensors();
        // Flywheel: reads speeds only (no setPower). Hood: no command until Start (G403).
        if (shooterOk) Flywheel.INSTANCE.update();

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
        addShooterTelemetry();
        addIntakeTelemetry();
        addWedgeTelemetry();
        updateLeds(); // LEDs are not an actuator (may update in init)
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

        // Wedge toggle (Stage H), both INTAKE and SHOOT. UNKNOWN until the first press: nothing sent.
        wedgeOut = Wedge.outputFor(wedgeToggle.update(wedgeButton(), true));
        if (wedgeOk) Wedge.INSTANCE.command(wedgeOut); // sends only when OK and changed

        // Shooter + intake / transfer / gate, in one shared step (ShooterLogic.cycleStep, Stage F5):
        // flywheel decision -> shooterReady -> intake controller (may switch SHOOT -> INTAKE when the
        // magazine empties) -> flywheel power 0 unless still SHOOT -> hood with the final mode.
        readBallSensors();
        // Both encoder readings go to the controller (review Fix 2), never the average.
        double tps1 = Double.NaN, tps2 = Double.NaN;
        if (shooterOk) {
            shotDistanceIn = TurretAim.distanceToUpCellIn(Pinpoint.INSTANCE.getPosX(), Pinpoint.INSTANCE.getPosY(),
                    Pinpoint.INSTANCE.getHeading(), TurretServos.PIVOT_FORWARD_IN, TurretServos.PIVOT_LEFT_IN,
                    hive, alliance);
            Flywheel.INSTANCE.update();
            tps1 = Flywheel.INSTANCE.getVelocity1Tps();
            tps2 = Flywheel.INSTANCE.getVelocity2Tps();
        }
        IntakeTransferController.Inputs in = new IntakeTransferController.Inputs();
        // Digital entry beam + exit sensors (ball-count rework). Missing = unavailable (never zero).
        try {
            if (sensorsOk) BallSensors.INSTANCE.fill(in.digital);
        } catch (RuntimeException e) {
            sensorsOk = false;
            sensorsError = "fill failed: " + e.getMessage();
        }
        in.gateConfigured = gateOk && Gate.INSTANCE.isConfigured();
        in.manualIntake = gamepad1.right_trigger > TRIGGER_PRESSED;
        in.intakeReverse = gamepad1.left_trigger > TRIGGER_PRESSED;
        in.transferReverse = gamepad1.circle;
        in.feed = gamepad1.square;
        in.fireOverride = gamepad1.cross; // Stage F5: held manual fire override (SHOOT only)
        ShooterLogicV2.CycleResult cycle = ShooterLogicV2.cycleStep(mode, getRuntime(), shotDistanceIn, tps1, tps2,
                in, itc, shooterOk ? flywheel : null, shooterOk ? hoodSelector : null, shooterOk ? hoodTable : null);
        itcOut = cycle.intake;
        flyOut = cycle.flywheel;
        hoodResult = cycle.hood;
        mode = cycle.mode;
        if (cycle.shooterReady && !wasShooterReady) gamepad1.rumbleBlips(1); // READY feedback (old robot)
        wasShooterReady = cycle.shooterReady;

        if (intakeOk) {
            if (itcOut.intakePower > 0)      Intake.INSTANCE.on();
            else if (itcOut.intakePower < 0) Intake.INSTANCE.reverse();
            else                             Intake.INSTANCE.idle();
        }
        // Transfer and gate both come from the SAME controller output, already interlocked
        // (transfer above INTAKE_TRANSFER_POWER only with the gate commanded open this loop).
        if (transferOk) TransferMotor.INSTANCE.apply(itcOut);
        // First gate command goes out here, on the first loop after Start (never in init, G403).
        // With CLOSED_POS set (0.0) the gate now moves to closed on that first loop.
        if (gateOk) Gate.INSTANCE.apply(itcOut);

        if (shooterOk) {
            // Flywheel only in SHOOT (cycleStep gives 0 on the loop the controller switched to INTAKE).
            Flywheel.INSTANCE.setPower(cycle.flywheelPower);
            // Hood: first command after Start; NaN (not SHOOT, no distance, no table, limits unset) = nothing.
            Hood.INSTANCE.command(hoodResult.position);
        }

        if (turretOk) {
            TurretServos t = TurretServos.INSTANCE;
            turretResult = TurretTargetSelector.select(mode,
                    Pinpoint.INSTANCE.getPosX(), Pinpoint.INSTANCE.getPosY(), Pinpoint.INSTANCE.getHeading(),
                    alliance, hive,
                    TurretServos.PIVOT_FORWARD_IN, TurretServos.PIVOT_LEFT_IN,
                    TurretServos.MIN_DEG, TurretServos.MAX_DEG,
                    t.getAngleDeg(), t.isHomed());
            t.setTargetDeg(turretResult.targetDeg); // NaN = no target = 0 power
            t.periodic();
        }

        long nowNanos = System.nanoTime();
        double loopMs = lastLoopNanos == 0 ? Double.NaN : (nowNanos - lastLoopNanos) / 1e6;
        lastLoopNanos = nowNanos;

        telemetry.addData("Loop (ms)", "%.1f", loopMs); // check on the robot with every sensor fitted
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Mode", mode);
        addPoseTelemetry();
        addTurretTelemetry();
        addShooterTelemetry();
        addIntakeTelemetry();
        addWedgeTelemetry();
        updateLeds();
        telemetry.update();
    }

    /** Digital reads only (no I2C). Guarded: a sensor problem never blocks driving. */
    private void readBallSensors() {
        if (!sensorsOk) return;
        try {
            BallSensors.INSTANCE.update();
        } catch (RuntimeException e) {
            sensorsOk = false;
            sensorsError = "read failed: " + e.getMessage();
        }
    }

    @Override
    public void stop() {
        Drivetrain.getInstance().drive(0, 0, 0);
        if (turretOk) TurretServos.INSTANCE.stop();
        if (shooterOk) Flywheel.INSTANCE.stop();
        // Hood: no command on stop.
        if (intakeOk) Intake.INSTANCE.idle();
        if (transferOk) TransferMotor.INSTANCE.stop();
        // Gate: no command on stop.
        // Wedge: no command on stop.
        try {
            leds.off(); // black; does nothing if the Prism is missing
        } catch (RuntimeException e) {
            // never block stop
        }
    }

    /** Status LEDs from signals already in the loop (no new sensor or I2C reads). Prism missing = nothing. */
    private void updateLeds() {
        if (!leds.isConfigured()) {
            telemetry.addData("LEDs", leds.describe());
            return;
        }
        try {
            LedStatus.Inputs li = new LedStatus.Inputs();
            li.mode = mode;
            // Count "unavailable" shows as 0 balls; the missing sensor shows as NOT_CONFIGURED below.
            li.ballCount = itc.isCountAvailable() ? (itcOut != null ? itcOut.count : itc.getCount()) : 0;
            li.shooterReady = flyOut != null && flyOut.ready;
            li.fireOverride = itcOut != null && itcOut.status == IntakeTransferController.Status.FIRE_OVERRIDE;
            li.fault = LedStatus.isFault(turretOk ? TurretServos.INSTANCE.getGuardStatus() : null,
                    flyOut == null ? null : flyOut.status)
                    || itc.isEntryStuck(); // entry beam blocked too long: entry counting stopped
            li.alliance = alliance;
            boolean ballSensorsFound = sensorsOk && BallSensors.INSTANCE.isEntryPresent()
                    && BallSensors.INSTANCE.exitsFound() > 0;
            li.hardwareNotConfigured = !(turretOk && intakeOk && transferOk && gateOk && ballSensorsFound && wedgeOk
                    && shooterOk && Flywheel.INSTANCE.isConfigured());
            leds.show(ledSelector.update(li, getRuntime())); // sends only on change
        } catch (RuntimeException e) {
            // LEDs must never stop the loop
        }
        telemetry.addData("LEDs", leds.describe());
    }

    private void addWedgeTelemetry() {
        if (!wedgeOk) {
            telemetry.addLine("WEDGE: not configured (" + wedgeError + ")");
            return;
        }
        if (!Wedge.positionsSet()) telemetry.addLine("WEDGE POSITIONS UNSET: nothing sent");
        WedgeLogic.WedgeState s = wedgeToggle.getState();
        telemetry.addData("Wedge (" + WEDGE_BUTTON_LABEL + ")", s == WedgeLogic.WedgeState.UNKNOWN
                ? "UNKNOWN (no command until first press)"
                : s + " (assumed, " + (wedgeOut == null ? "-" : wedgeOut.status) + ")");
        telemetry.addData("Wedge sent left / right", "%.3f / %.3f",
                Wedge.INSTANCE.getLastLeft(), Wedge.INSTANCE.getLastRight());
    }

    private void addIntakeTelemetry() {
        if (itcOut != null) {
            telemetry.addData("Intake status", itcOut.status);
            telemetry.addData("Fire condition / gate / transfer", "%s / %s / %s %.2f",
                    itcOut.fireCondition, itcOut.gate, itcOut.transferLevel, itcOut.transferPower);
        }
        if (itc.isCountAvailable()) {
            telemetry.addData("Balls", "%d / 4", itcOut != null ? itcOut.count : itc.getCount());
        } else {
            telemetry.addData("Balls", "UNAVAILABLE (entry beam missing, times unset or stuck): manual intake only");
        }
        if (itc.isEntryStuck()) telemetry.addLine("ENTRY BEAM STUCK BLOCKED: entry counting stopped until it clears");
        // Review R5: after Triangle, until the magazine is confirmed empty (EMPTIED).
        if (itc.isCountResetWarning()) telemetry.addLine(IntakeTransferController.COUNT_RESET_WARNING);
        if (intakeOk) {
            telemetry.addData("Intake power", itcOut == null ? "0 (init)" : String.valueOf(itcOut.intakePower));
        } else {
            telemetry.addLine("INTAKE: not configured (" + intakeError + ")");
        }
        if (!transferOk) {
            telemetry.addLine("TRANSFER: not configured (" + transferError + ")");
        } else {
            telemetry.addData("Transfer power sent", "%.2f%s%s", TransferMotor.INSTANCE.getLastPower(),
                    TransferMotor.isPowerSet() ? "" : "  (POWER unset: never full)",
                    Double.isNaN(TransferMotor.INTAKE_TRANSFER_POWER) ? "  (INTAKE_TRANSFER_POWER unset: low = 0)" : "");
        }
        if (!gateOk) {
            telemetry.addLine("GATE: not configured (" + gateError + ")");
        } else if (!Gate.INSTANCE.canClose()) {
            telemetry.addData("Gate", "nothing sent (CLOSED_POS unset)");
        } else if (!Gate.INSTANCE.isConfigured()) {
            telemetry.addData("Gate", "closed only: OPEN_POS unset, firing blocked ("
                    + (Gate.INSTANCE.getLastCommand() == null ? "no command yet" : "sent " + Gate.INSTANCE.getLastCommand()) + ")");
        } else {
            telemetry.addData("Gate", Gate.INSTANCE.getLastCommand() == null
                    ? "no command yet" : String.valueOf(Gate.INSTANCE.getLastCommand()));
        }
        if (!sensorsOk) {
            telemetry.addLine("BALL SENSORS: not configured (" + sensorsError + ")");
        } else {
            BallSensors b = BallSensors.INSTANCE;
            telemetry.addData("Entry beam (" + BallSensors.ENTRY_NAME + ")", !b.isEntryPresent()
                    ? "missing (" + b.getEntryError() + ")"
                    : (BallCounter.detected(b.getEntryPinHigh(), BallSensors.ENTRY_ACTIVE_LOW) ? "BLOCKED" : "clear"));
            StringBuilder ex = new StringBuilder();
            for (int i = 0; i < BallSensors.EXIT_COUNT; i++) {
                if (ex.length() > 0) ex.append("  ");
                ex.append(i + 1).append(':').append(!b.isExitPresent(i) ? "-"
                        : (BallCounter.detected(b.getExitPinHigh(i), BallSensors.EXIT_ACTIVE_LOW) ? "BALL" : "no"));
            }
            telemetry.addData("Exit sensors (- = not fitted)", ex.toString());
        }
    }

    private void addShooterTelemetry() {
        if (itcOut != null && itcOut.status == IntakeTransferController.Status.FIRE_OVERRIDE) {
            telemetry.addLine(itcOut.transferLevel == IntakeTransferController.TransferLevel.FULL
                    ? "*** OVERRIDE: firing (gate open, transfer full) ***"
                    : "*** OVERRIDE: gate cannot open (OPEN_POS unset): transfer held at low ***");
        }
        boolean flywheelConfigured = shooterOk && Flywheel.INSTANCE.isConfigured();
        if (!flywheelConfigured) {
            telemetry.addLine("SHOOTER NOT CONFIGURED: " + (FEED_WITHOUT_SHOOTER
                    ? "feeding without shooter (FEED_WITHOUT_SHOOTER)" : "feed blocked (FEED_WITHOUT_SHOOTER false)"));
        }
        if (!shooterOk) {
            telemetry.addLine("SHOOTER: error (" + shooterError + ")");
            return;
        }
        Flywheel f = Flywheel.INSTANCE;
        if (!f.isConfigured()) {
            telemetry.addLine("FLYWHEEL: not configured (" + f.getError() + ")");
        } else {
            telemetry.addData("Flywheel status", flyOut == null ? "- (init)"
                    : flyOut.status + (flyOut.usingFallback ? " (fallback)" : ""));
            telemetry.addData("Flywheel target / faster (tps)", "%.0f / %.0f",
                    flyOut == null ? Double.NaN : flyOut.targetTps, f.getFasterTps());
            telemetry.addData("Flywheel motor 1 / 2 (tps)", "%.0f / %.0f", f.getVelocity1Tps(), f.getVelocity2Tps());
            if (f.isMismatch()) telemetry.addLine(Double.isNaN(Flywheel.MISMATCH_HOLD_SEC)
                    ? "FLYWHEEL ENCODER MISMATCH: never READY (MISMATCH_HOLD_SEC unset: no power cut)"
                    : "FLYWHEEL ENCODER MISMATCH: power 0 if it lasts MISMATCH_HOLD_SEC");
            if (Double.isNaN(FLYWHEEL_MAX_TPS)) telemetry.addLine("FLYWHEEL_MAX_TPS UNSET: flywheel off");
            if (Double.isNaN(Flywheel.MISMATCH_TPS)) telemetry.addLine("MISMATCH_TPS UNSET: never READY");
            if (Double.isNaN(Flywheel.MIN_SPINUP_TPS) || Double.isNaN(Flywheel.SPINUP_TIMEOUT_SEC)) {
                telemetry.addLine("SPIN-UP CHECK UNSET (MIN_SPINUP_TPS / SPINUP_TIMEOUT_SEC): flywheel off");
            }
            if (flyOut != null && flyOut.status == FlywheelController.Status.ENCODER_DEAD) {
                telemetry.addLine("FLYWHEEL ENCODERS DEAD: power 0 until you leave SHOOT");
            }
            telemetry.addData("Flywheel RPM", "%.0f", f.getRpm());
            telemetry.addData("Flywheel power", "%.2f", f.getLastPower());
            telemetry.addData("Shooter ready (to gate)", flyOut != null && flyOut.ready);
        }
        telemetry.addData("Shot distance (in)", Double.isNaN(shotDistanceIn)
                ? "NaN (no target / pivot unset)" : String.format("%.1f", shotDistanceIn));
        Hood h = Hood.INSTANCE;
        if (!h.isPresent()) {
            telemetry.addLine("HOOD: not configured (" + h.getError() + ")");
        } else if (!h.isConfigured()) {
            telemetry.addData("Hood", "limits unset: nothing sent");
        } else {
            telemetry.addData("Hood", "%s, sent %.3f",
                    hoodResult == null ? "- (init)" : String.valueOf(hoodResult.status), h.getLastPosition());
        }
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
        // Review Fix 3: runaway / stale guard. Anything but OK = power 0; a trip latches until re-homed.
        TurretControl.GuardStatus g = t.getGuardStatus();
        if (g == TurretControl.GuardStatus.THRESHOLDS_UNSET) {
            telemetry.addLine("TURRET GUARD UNSET (TurretServos RUNAWAY_* / STALL_*): power 0");
        } else if (g != null && g != TurretControl.GuardStatus.OK) {
            telemetry.addLine("TURRET " + g + ": power 0 until re-homed. Check the encoder, then restart the OpMode and hold Cross in init");
        } else {
            telemetry.addData("Turret guard", g);
        }
    }
}
