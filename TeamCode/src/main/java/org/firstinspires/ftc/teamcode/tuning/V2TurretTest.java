package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretController;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.robot.V2Turret;
import org.firstinspires.ftc.teamcode.tuning.TurretTools.DirectionStatus;
import org.firstinspires.ftc.teamcode.tuning.TurretTools.DirectionTest;
import org.firstinspires.ftc.teamcode.tuning.TurretTools.HoldButton;
import org.firstinspires.ftc.teamcode.tuning.TurretTools.JogRamp;
import org.firstinspires.ftc.teamcode.tuning.TurretTools.LimitGuard;
import org.firstinspires.ftc.teamcode.tuning.TurretTools.Result;
import org.firstinspires.ftc.teamcode.robot.V2Turret.RunawayDetector;
import org.firstinspires.ftc.teamcode.tuning.TurretTools.StepResponse;
import org.firstinspires.ftc.teamcode.robot.V2Turret.AnalogTurretEncoder;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretServos;

import java.util.Arrays;
import java.util.Locale;

/**
 * TUNING ONLY. Finds the turret limits, encoder sign, servo directions and PD gains, and prints lines to paste.
 * KEEP IN SYNC: init() copies the wiring in V2Turret.TurretServos.init().
 * JOG and GAINS give power only when homed, with limits, thresholds and the direction test done.
 * Homing again clears the limits and the direction test. Right stick button = power 0.
 */
@Config
@TeleOp(name = "Tune: V2 Turret Test", group = "Tuning")
public class V2TurretTest extends OpMode {
    // Dashboard settings. NaN = unset = power 0.
    public static double MAX_JOG_POWER = Double.NaN;
    /** Power per second. */
    public static double JOG_RAMP_PER_SEC = Double.NaN;
    public static double JOG_DEADBAND = Double.NaN;
    /** Degrees kept from each limit. */
    public static double LIMIT_MARGIN_DEG = Double.NaN;
    /** Degrees. */
    public static double WARN_MARGIN_DEG = Double.NaN;
    /** Degrees moved against the power; must exceed normal overshoot. */
    public static double RUNAWAY_OPPOSITE_DEG = Double.NaN;
    /** Degrees the error may grow; must exceed normal overshoot. */
    public static double RUNAWAY_ERROR_GROWTH_DEG = Double.NaN;
    public static double DIR_TEST_POWER = Double.NaN;
    public static double DIR_TEST_SEC = Double.NaN;
    public static double DIR_TEST_MAX_DEG = Double.NaN;
    /** Less movement than this = NO_MOVEMENT. Must be < DIR_TEST_MAX_DEG. */
    public static double DIR_TEST_MIN_MOVE_DEG = Double.NaN;
    public static double TARGET_STEP_DEG = Double.NaN;
    public static double KP_STEP = Double.NaN;
    public static double KD_STEP = Double.NaN;
    public static double MAX_POWER_STEP = Double.NaN;
    /** How long to hold Cross to home. */
    public static double HOME_HOLD_SEC = 1.0;

    // Start from TurretServos; changed by buttons or Dashboard.
    public static double kP = TurretServos.KP;
    public static double kD = TurretServos.KD;
    public static double maxPower = TurretServos.MAX_POWER;
    /** Turret angle off a protractor, for the ratio check: 270 = forward, CCW positive. */
    public static double protractorDeg = Double.NaN;

    public static final String[] BUTTONS = {
            "Sticks = drive (always)   Options = next mode   Right stick BUTTON = turret power 0 + HAND",
            "HAND: hold Cross = home, Dpad left / right = record LEFT / RIGHT limit, Share = clear limits",
            "JOG: hold Left trigger = turn left (CCW), hold Right trigger = turn right (CW)",
            "DIR TEST: Triangle = both servos, Square = selected servo, Dpad left / right = select, Circle = abort",
            "GAINS: Dpad up / down = target, Triangle / Cross = kP, Circle / Square = kD, RB / LB = max power",
    };

    private boolean driveOk = false;
    private String driveError = "";

    private enum Mode { HAND, JOG, DIR_TEST, GAINS }

    private static final double HOME_DEG = TurretEncoderTracker.HOME_ANGLE_DEG;

    private CRServo[] servos;
    private AnalogTurretEncoder encoder;
    private String hwError = "";
    private TurretEncoderTracker tracker;

    private Mode mode = Mode.HAND;
    private boolean started = false;
    private String status = "";
    private double rawDeg = Double.NaN;
    private double unwrappedAtHome = Double.NaN;
    private double leftLimit = Double.NaN;
    private double rightLimit = Double.NaN;

    private final HoldButton homeHold = new HoldButton();
    private final JogRamp ramp = new JogRamp();
    private final RunawayDetector runaway = new RunawayDetector();
    private final DirectionTest dirTest = new DirectionTest();
    private DirectionStatus dirStatus;
    private int dirTestServo = -1;   // -1 = all servos
    private int selectedServo = 0;
    private final StepResponse stepResp = new StepResponse();

    private TurretController controller;
    private String ctlError = "";
    private double builtKp = Double.NaN, builtKd = Double.NaN, builtMaxP = Double.NaN;
    private double targetDeg = Double.NaN;

    private double[] sent;
    private double lastSentPower = 0.0;
    private long lastNanos = 0;
    private double loopMs = 0;

    // Read every loop, so a mode change never sees an old press.
    private boolean pOptions, pRsb, pDl, pDr, pDu, pDd, pShare, pTri, pCross, pCircle, pSquare, pLb, pRb;
    private boolean lOptions, lRsb, lDl, lDr, lDu, lDd, lShare, lTri, lCross, lCircle, lSquare, lLb, lRb;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        try {
            Drivetrain.getInstance().init(hardwareMap);
            driveOk = true;
        } catch (RuntimeException e) {
            driveError = String.valueOf(e.getMessage());
        }
        int n = TurretServos.SERVO_NAMES.length;
        try {
            // KEEP IN SYNC with TurretServos.init().
            CRServo[] s = new CRServo[n];
            for (int i = 0; i < n; i++) {
                s[i] = hardwareMap.get(CRServo.class, TurretServos.SERVO_NAMES[i]);
                s[i].setDirection(TurretServos.SERVO_DIRECTIONS[i]);
            }
            encoder = new AnalogTurretEncoder(hardwareMap.get(AnalogInput.class, TurretServos.ENCODER_NAME));
            servos = s;
        } catch (RuntimeException e) {
            servos = null;
            encoder = null;
            hwError = String.valueOf(e.getMessage());
        }
        tracker = new TurretEncoderTracker(TurretServos.RATIO, TurretServos.ENCODER_SIGN);
        dirStatus = new DirectionStatus(n);
        sent = new double[n];
        rebuildControllerIfNeeded();
        // No setPower here (G403).
    }

    @Override
    public void init_loop() {
        double dt = dt();
        readButtons();
        if (encoder != null) {
            readEncoder();
            handleHome(dt);
            handleLimitButtons();
        }
        showTelemetry();
    }

    @Override
    public void start() {
        started = true;
        goToMode(Mode.HAND);
    }

    @Override
    public void loop() {
        // Drive first, so nothing else can stop it.
        if (driveOk) Drivetrain.getInstance().drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        double dt = dt();
        readButtons();
        if (servos == null || encoder == null) {
            showTelemetry();
            return;
        }
        readEncoder();
        double angle = tracker.getTurretAngleDeg();
        LimitGuard guard = guard();

        if (pRsb) {
            goToMode(Mode.HAND);
            status = "STOP button: power 0, HAND mode";
        } else if (pOptions) {
            goToMode(Mode.values()[(mode.ordinal() + 1) % Mode.values().length]);
        }

        if (mode == Mode.JOG || mode == Mode.GAINS) {
            double t = (mode == Mode.GAINS) ? guard.clampTarget(targetDeg) : Double.NaN;
            runaway.update(angle, t, lastSentPower, RUNAWAY_OPPOSITE_DEG, RUNAWAY_ERROR_GROWTH_DEG);
        }

        Arrays.fill(sent, 0.0);
        switch (mode) {
            case HAND:
                handleHome(dt);
                handleLimitButtons();
                break;
            case JOG:
                Arrays.fill(sent, jog(angle, guard, dt));
                break;
            case DIR_TEST:
                dirTestLoop(angle, guard, dt);
                break;
            case GAINS:
                Arrays.fill(sent, gains(angle, guard, dt));
                break;
        }
        if (mode != Mode.HAND) homeHold.update(false, dt, HOME_HOLD_SEC);

        sendPowers();
        lastSentPower = (mode == Mode.JOG || mode == Mode.GAINS) ? sent[0] : 0.0;
        showTelemetry();
    }

    @Override
    public void stop() {
        if (driveOk) Drivetrain.getInstance().drive(0, 0, 0);
        if (servos != null) {
            Arrays.fill(sent, 0.0);
            sendPowers();
        }
    }

    private void goToMode(Mode m) {
        dirTest.abort();
        ramp.reset();
        runaway.reset();
        if (controller != null) controller.reset();
        lastSentPower = 0.0;
        mode = m;
        status = "";
        if (m == Mode.GAINS) {
            double angle = tracker.getTurretAngleDeg();
            targetDeg = guard().clampTarget(angle);
            stepResp.begin(angle, targetDeg);
        }
    }

    /** Null if power is allowed, otherwise why not. */
    private String poweredBlockReason(double angle, LimitGuard guard) {
        if (!started) return "NOT STARTED";
        if (!tracker.isHomed()) return "NOT HOMED (HAND mode: hold Cross)";
        if (!V2Turret.finite(angle)) return "ANGLE LOST (encoder reading invalid)";
        if (!guard.isSet()) return "LIMITS UNSET (record LEFT + RIGHT, set LIMIT_MARGIN_DEG)";
        if (!dirStatus.allPassed()) return "DIRECTION NOT VERIFIED (run DIR TEST)";
        if (!RunawayDetector.thresholdsValid(RUNAWAY_OPPOSITE_DEG, RUNAWAY_ERROR_GROWTH_DEG)) {
            return "RUNAWAY THRESHOLDS UNSET (RUNAWAY_OPPOSITE_DEG, RUNAWAY_ERROR_GROWTH_DEG)";
        }
        if (runaway.isTripped()) return "RUNAWAY (" + runaway.getReason() + "): power 0. Options or R-stick to reset";
        return null;
    }

    private double jog(double angle, LimitGuard guard, double dt) {
        String block = poweredBlockReason(angle, guard);
        if (block == null && !JogRamp.settingsValid(MAX_JOG_POWER, JOG_RAMP_PER_SEC, JOG_DEADBAND)) {
            block = "JOG DISABLED (set MAX_JOG_POWER, JOG_RAMP_PER_SEC, JOG_DEADBAND)";
        }
        if (block != null) {
            ramp.reset();
            status = block;
            return 0.0;
        }
        // Left trigger = CCW from above = positive power.
        double raw = ramp.update(gamepad1.left_trigger - gamepad1.right_trigger, MAX_JOG_POWER, JOG_RAMP_PER_SEC, JOG_DEADBAND, dt);
        double p = guard.guard(angle, raw);
        if (p == 0.0 && raw != 0.0) {
            ramp.reset();
            status = "AT LIMIT: jog toward it blocked";
        } else {
            status = guard.nearLimit(angle, WARN_MARGIN_DEG) ? "WARNING: NEAR LIMIT" : "jogging";
        }
        return p;
    }

    private void dirTestLoop(double angle, LimitGuard guard, double dt) {
        int n = sent.length;
        if (!dirTest.isRunning()) {
            if (pDl) selectedServo = (selectedServo + n - 1) % n;
            if (pDr) selectedServo = (selectedServo + 1) % n;
            if (pTri) {
                dirTestServo = -1;
                Result r = dirTest.start(angle, guard, DIR_TEST_POWER, DIR_TEST_SEC,
                        DIR_TEST_MAX_DEG, DIR_TEST_MIN_MOVE_DEG);
                status = startMessage(r, "ALL-SERVO test");
            } else if (pSquare) {
                if (!dirStatus.canTestServo()) {
                    status = "Per-servo test needs the ALL-SERVO test to pass first";
                } else {
                    dirTestServo = selectedServo;
                    Result r = dirTest.start(angle, guard, DIR_TEST_POWER, DIR_TEST_SEC,
                            DIR_TEST_MAX_DEG, DIR_TEST_MIN_MOVE_DEG);
                    status = startMessage(r, "servo " + selectedServo + " test");
                }
            }
        } else if (pCircle) {
            dirTest.abort();
            status = "Test aborted (nothing recorded)";
        }

        boolean wasRunning = dirTest.isRunning();
        double p = dirTest.update(angle, dt);
        if (wasRunning && !dirTest.isRunning()) {
            Result r = dirTest.getResult();
            if (dirTestServo < 0) dirStatus.recordAll(r);
            else dirStatus.recordServo(dirTestServo, r);
            status = (dirTestServo < 0 ? "ALL-SERVO" : "Servo " + dirTestServo) + " test: " + r
                    + String.format(Locale.US, " (moved %.2f°)", dirTest.getMovedDeg());
            gamepad1.rumbleBlips(r == Result.INCREASED ? 2 : 1);
        }
        if (dirTestServo < 0) Arrays.fill(sent, p);
        else sent[dirTestServo] = p;
    }

    private static String startMessage(Result r, String what) {
        switch (r) {
            case RUNNING: return what + " running";
            case INVALID_SETTINGS: return what + " NOT started: set limits + LIMIT_MARGIN_DEG and DIR_TEST_* (MIN_MOVE < MAX)";
            case ABORTED_ANGLE_LOST: return what + " NOT started: not homed / encoder invalid";
            case ABORTED_NEAR_LIMIT: return what + " NOT started: turret inside the margin of a limit; move it toward the middle by hand";
            default: return what + ": " + r;
        }
    }

    private double gains(double angle, LimitGuard guard, double dt) {
        kP = TurretTools.adjust(kP, KP_STEP, (pTri ? 1 : 0) - (pCross ? 1 : 0), 0.0, Double.MAX_VALUE);
        kD = TurretTools.adjust(kD, KD_STEP, (pCircle ? 1 : 0) - (pSquare ? 1 : 0), 0.0, Double.MAX_VALUE);
        maxPower = TurretTools.adjust(maxPower, MAX_POWER_STEP, (pRb ? 1 : 0) - (pLb ? 1 : 0), 0.0, 1.0);
        rebuildControllerIfNeeded();

        int tDir = (pDu ? 1 : 0) - (pDd ? 1 : 0);
        if (tDir != 0 && V2Turret.finite(TARGET_STEP_DEG) && TARGET_STEP_DEG > 0) {
            double base = V2Turret.finite(targetDeg) ? targetDeg : angle;
            double t = guard.clampTarget(base + tDir * TARGET_STEP_DEG);
            if (V2Turret.finite(t) && t != targetDeg) {
                targetDeg = t;
                stepResp.begin(angle, targetDeg);
            }
        }
        stepResp.update(angle);

        String block = poweredBlockReason(angle, guard);
        if (block == null && controller == null) block = "INVALID GAINS: " + ctlError;
        if (block == null && !V2Turret.finite(targetDeg)) block = "NO TARGET (Options to re-enter GAINS)";
        if (block != null) {
            if (controller != null) controller.reset();
            status = block;
            return 0.0;
        }
        double p = controller.calculate(tracker.isHomed(), angle, targetDeg,
                guard.safeMin(), guard.safeMax(), dt);
        status = guard.nearLimit(angle, WARN_MARGIN_DEG) ? "WARNING: NEAR LIMIT" : "controller running";
        return p;
    }

    private void rebuildControllerIfNeeded() {
        if (Double.compare(kP, builtKp) == 0 && Double.compare(kD, builtKd) == 0
                && Double.compare(maxPower, builtMaxP) == 0) return;
        builtKp = kP;
        builtKd = kD;
        builtMaxP = maxPower;
        try {
            controller = new TurretController(kP, kD, maxPower);
            ctlError = "";
        } catch (IllegalArgumentException e) {
            controller = null;
            ctlError = String.valueOf(e.getMessage());
        }
    }

    private void handleHome(double dt) {
        if (!homeHold.update(gamepad1.cross, dt, HOME_HOLD_SEC)) return;
        if (started && servos != null) {
            Arrays.fill(sent, 0.0);
            sendPowers();
        }
        if (!tracker.lastReadingValid()) {
            status = "HOME FAILED: encoder reading invalid";
            return;
        }
        tracker.setHome(HOME_DEG);
        unwrappedAtHome = tracker.getUnwrappedEncoderDeg();
        leftLimit = Double.NaN;
        rightLimit = Double.NaN;
        dirStatus.clear();
        runaway.reset();
        status = "HOMED at " + HOME_DEG + "°: limits and direction result cleared";
        gamepad1.rumbleBlips(2);
    }

    private void handleLimitButtons() {
        double angle = tracker.getTurretAngleDeg();
        if (pDl || pDr) {
            if (!tracker.isHomed() || !V2Turret.finite(angle)) {
                status = "Home first (hold Cross), then record limits";
            } else if (pDl) {
                leftLimit = angle;
                status = "LEFT limit recorded";
                gamepad1.rumbleBlips(1);
            } else {
                rightLimit = angle;
                status = "RIGHT limit recorded";
                gamepad1.rumbleBlips(1);
            }
        }
        if (pShare) {
            leftLimit = Double.NaN;
            rightLimit = Double.NaN;
            status = "Limits cleared";
        }
    }

    private LimitGuard guard() {
        return LimitGuard.of(leftLimit, rightLimit, LIMIT_MARGIN_DEG);
    }

    private void readEncoder() {
        rawDeg = encoder.readRawDegrees();
        tracker.update(rawDeg);
    }

    private void sendPowers() {
        for (int i = 0; i < servos.length; i++) servos[i].setPower(sent[i]);
    }

    private double dt() {
        long now = System.nanoTime();
        double dt = (lastNanos == 0) ? 0.0 : (now - lastNanos) / 1e9;
        lastNanos = now;
        loopMs = dt * 1000.0;
        return dt;
    }

    private void readButtons() {
        boolean options = gamepad1.options, rsb = gamepad1.right_stick_button;
        boolean dl = gamepad1.dpad_left, dr = gamepad1.dpad_right, du = gamepad1.dpad_up, dd = gamepad1.dpad_down;
        boolean share = gamepad1.share, tri = gamepad1.triangle, cross = gamepad1.cross;
        boolean circle = gamepad1.circle, square = gamepad1.square, lb = gamepad1.left_bumper, rb = gamepad1.right_bumper;
        pOptions = options && !lOptions; lOptions = options;
        pRsb = rsb && !lRsb; lRsb = rsb;
        pDl = dl && !lDl; lDl = dl;
        pDr = dr && !lDr; lDr = dr;
        pDu = du && !lDu; lDu = du;
        pDd = dd && !lDd; lDd = dd;
        pShare = share && !lShare; lShare = share;
        pTri = tri && !lTri; lTri = tri;
        pCross = cross && !lCross; lCross = cross;
        pCircle = circle && !lCircle; lCircle = circle;
        pSquare = square && !lSquare; lSquare = square;
        pLb = lb && !lLb; lLb = lb;
        pRb = rb && !lRb; lRb = rb;
    }

    private static String deg(double v) {
        return V2Turret.finite(v) ? String.format(Locale.US, "%.2f°", v) : "unset/NaN";
    }

    private void showTelemetry() {
        telemetry.addLine("══ V2 TURRET TEST (TUNING ONLY) ══");
        for (String b : BUTTONS) telemetry.addLine(b);
        if (!driveOk) telemetry.addData("DRIVE", "not configured (" + driveError + ")");
        if (servos == null || encoder == null) {
            telemetry.addData("TURRET", "not configured (" + hwError + ")");
            telemetry.update();
            return;
        }
        double angle = tracker.getTurretAngleDeg();
        LimitGuard guard = guard();

        telemetry.addData("Mode", (started ? mode.toString() : "INIT (no power)")
                + (started ? "   [Options = next mode]" : ""));
        telemetry.addData("Status", status);
        telemetry.addData("Direction", dirStatus.allPassed() ? "VERIFIED this session" : "DIRECTION NOT VERIFIED");
        telemetry.addData("Runaway", runaway.isTripped() ? "RUNAWAY (" + runaway.getReason() + ")"
                : String.format(Locale.US, "ok (opposite %.2f°)", runaway.getOppositeDeg()));
        telemetry.addLine("Driver Station STOP = real stop. R-stick button = power 0 + HAND.");

        telemetry.addLine("── Encoder / angle ──");
        telemetry.addData("Raw encoder", deg(rawDeg) + (tracker.lastReadingValid() ? "" : "  INVALID"));
        telemetry.addData("Unwrapped encoder total", deg(tracker.getUnwrappedEncoderDeg()));
        telemetry.addData("Homed", tracker.isHomed());
        telemetry.addData("Turret angle", deg(angle));
        StringBuilder pw = new StringBuilder();
        for (int i = 0; i < sent.length; i++) pw.append(String.format(Locale.US, i == 0 ? "%.3f" : " / %.3f", sent[i]));
        telemetry.addData("Power sent", pw.toString());
        telemetry.addData("Ratio in use", String.format(Locale.US, "%.4f (sign %+d)", tracker.getRatio(), tracker.getSign()));
        telemetry.addData("Loop", String.format(Locale.US, "%.1f ms", loopMs));

        telemetry.addLine("── Limits (HAND: Dpad ← LEFT, Dpad → RIGHT, Share clear) ──");
        telemetry.addData("LEFT (CCW from above)", deg(leftLimit));
        telemetry.addData("RIGHT (CW from above)", deg(rightLimit));
        telemetry.addData("Safe min / max", deg(guard.safeMin()) + " / " + deg(guard.safeMax()));
        if (LimitGuard.leftBelowRight(leftLimit, rightLimit)) {
            telemetry.addLine("WARNING: LEFT < RIGHT: CCW should increase the angle. ENCODER_SIGN may be wrong.");
        }
        if (guard.nearLimit(angle, WARN_MARGIN_DEG)) telemetry.addLine("WARNING: NEAR LIMIT");

        telemetry.addLine("── Ratio check (compare with a protractor) ──");
        double encSinceHome = tracker.isHomed() ? tracker.getUnwrappedEncoderDeg() - unwrappedAtHome : Double.NaN;
        telemetry.addData("Turret moved since home", deg(tracker.isHomed() ? angle - HOME_DEG : Double.NaN));
        telemetry.addData("Encoder moved since home", deg(encSinceHome));
        telemetry.addData("protractorDeg (Dashboard)", deg(protractorDeg));
        double measured = TurretTools.measuredRatio(encSinceHome, protractorDeg, HOME_DEG);
        telemetry.addData("Measured ratio", (V2Turret.finite(measured)
                ? String.format(Locale.US, "%.3f", measured) : "n/a") + "  (expected "
                + String.format(Locale.US, "%.3f", TurretEncoderTracker.DEFAULT_RATIO) + ")");

        telemetry.addLine("── Direction tests (DIR TEST: △ all servos, □ selected servo, ←/→ select, ○ abort) ──");
        telemetry.addData("All servos", dirStatus.getAll() + ": " + dirStatus.adviceAll());
        for (int i = 0; i < dirStatus.servoCount(); i++) {
            telemetry.addData("Servo " + i + " " + TurretServos.SERVO_NAMES[i]
                            + (i == selectedServo ? " <" : ""),
                    dirStatus.getServo(i) + ": " + dirStatus.adviceServo(i));
        }
        if (dirTest.isRunning()) {
            telemetry.addData("Test running", String.format(Locale.US, "moved %.2f° in %.2f s",
                    dirTest.getMovedDeg(), dirTest.getElapsedSec()));
        }

        telemetry.addLine("── Gains (GAINS: ↑/↓ target, △/✕ kP, ○/□ kD, RB/LB maxPower) ──");
        telemetry.addData("kP / kD / maxPower", String.format(Locale.US, "%s / %s / %s",
                TurretTools.javaNumber(kP), TurretTools.javaNumber(kD), TurretTools.javaNumber(maxPower))
                + (controller == null ? "  INVALID: " + ctlError : ""));
        telemetry.addData("Target", deg(targetDeg));
        telemetry.addData("Error", deg(stepResp.getErrorDeg()));
        telemetry.addData("Overshoot", deg(stepResp.getOvershootDeg()));

        telemetry.addLine("── Lines to paste ──");
        boolean[] fwd = new boolean[TurretServos.SERVO_DIRECTIONS.length];
        for (int i = 0; i < fwd.length; i++) {
            fwd[i] = TurretServos.SERVO_DIRECTIONS[i] == DcMotorSimple.Direction.FORWARD;
        }
        boolean[] suggested = fwd.length == dirStatus.servoCount() ? dirStatus.suggestedForward(fwd) : fwd;
        for (String line : TurretTools.pasteLines(guard.safeMin(), guard.safeMax(), HOME_DEG,
                TurretServos.ENCODER_SIGN, suggested, kP, kD, maxPower)) {
            telemetry.addLine(line);
        }
        telemetry.addLine("(MIN/MAX = recorded limits minus LIMIT_MARGIN_DEG; directions include this session's suggested flips)");

        if (!started || mode == Mode.HAND) {
            telemetry.addLine("HAND: power 0. Hold ✕ " + HOME_HOLD_SEC + " s at home (facing forward, toward the intake) to home.");
        }
        telemetry.update();
    }
}
