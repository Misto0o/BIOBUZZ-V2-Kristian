package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.CoastTimer;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.PairResult;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.ProtectedNames;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.JogRamp;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.TransferMotor;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Hood;

import java.util.Locale;

/**
 * TUNING ONLY. V2 mechanism tester (Stage J): intake, transfer, gate, hood, flywheel, one at a
 * time. Compiles; NOT verified on hardware. Uses FTC Dashboard.
 *
 * BYPASSES THE WRAPPERS for intake, transfer, gate and hood (gets the motor / servo by name),
 * because the wrappers can't run at a capped power or send unset positions. The flywheel uses
 * Shooter.ShooterHardware.Flywheel. Wiring copied: intake = RUN_WITHOUT_ENCODER, no direction (as
 * robot/Intake); transfer = TransferMotor.DIRECTION + RUN_WITHOUT_ENCODER (as TransferMotor.init).
 *
 * Safety: init sends no motor power except Flywheel.init()'s power 0 (as every OpMode), and no
 * servo position. Every cap is NaN (= disabled) until set. Motors: held button only, ramped up,
 * 0 on release. Servos: nothing until a start position is typed, then one STEP per press.
 * Flywheel: powered only after the no-power encoder check passes this session, with a speed cap.
 * Options switches mechanism only while no control button is held. DS STOP is the real stop.
 *
 * SEQUENCE (12/2026 gate / transfer sequence): runs the REAL IntakeTransferController (same
 * interlock as V2TeleOp) to try the gate open position and INTAKE_TRANSFER_POWER in small steps.
 * Hold RB = INTAKE (intake + transfer LOW, gate closed); hold LB = SHOOT (gate closed);
 * hold LB + Cross = fire (fire override: gate open + transfer FULL in the same loop). Release =
 * motors 0 and the gate back to closed. FULL here = MOTOR_POWER_CAP; LOW is capped to it.
 * Dpad up/down = LOW trial +/- SEQ_POWER_STEP; Dpad right/left = gate open trial +/- SERVO_STEP.
 * Nothing moves in INIT; MOTOR_POWER_CAP NaN = disabled.
 */
@Config
@TeleOp(name = "Tune: V2 Mechanism Test", group = "Tuning")
public class V2MechanismTest extends OpMode {

    // ── Dashboard (TUNING ONLY). NaN = unset = disabled. ──
    public static double MOTOR_POWER_CAP = Double.NaN;
    public static double MOTOR_RAMP_PER_SEC = Double.NaN;
    /** Gate / hood: logical position the servo is PHYSICALLY at now. NaN = send nothing. */
    public static double GATE_START_POS = Double.NaN;
    public static double HOOD_START_POS = Double.NaN;
    /** Servo step per press. UI choice (slow), not a robot measurement. */
    public static double SERVO_STEP = 0.01;
    public static double FLYWHEEL_POWER_CAP = Double.NaN;
    public static double FLYWHEEL_RAMP_PER_SEC = Double.NaN;
    /** Power goes to 0 above this speed, ticks/s. */
    public static double FLYWHEEL_SPEED_CAP_TPS = Double.NaN;
    /** Hand-spin encoder check: both must read at least this, ticks/s. */
    public static double MIN_CHECK_TPS = Double.NaN;
    /** Coast timer runs while |speed| is above this after power-off, ticks/s. */
    public static double COAST_THRESHOLD_TPS = Double.NaN;
    /** SEQUENCE: LOW transfer power step per press. UI choice (small), not a robot value. */
    public static double SEQ_POWER_STEP = 0.02;

    private enum Mech { INTAKE, TRANSFER, GATE, HOOD, FLYWHEEL, SEQUENCE }
    private enum Verdict { NOT_RUN, RIGHT_WAY, WRONG_WAY }

    private Mech mech = Mech.INTAKE;
    private boolean started = false;

    private DcMotor intake, transfer;
    private Servo gate, hood;
    private String intakeErr = "", transferErr = "", gateErr = "", hoodErr = "";

    private final JogRamp ramp = new JogRamp();
    private final Verdict[] verdict = { Verdict.NOT_RUN, Verdict.NOT_RUN };   // intake, transfer
    private final double[] testedCap = { Double.NaN, Double.NaN };
    private final boolean[] ranForward = { false, false };

    private double gateBase = Double.NaN, hoodBase = Double.NaN;
    private double gateSent = Double.NaN, hoodSent = Double.NaN;
    private double gateOpen = Double.NaN, gateClosed = Double.NaN, hoodMax = Double.NaN, hoodMin = Double.NaN;

    private boolean encoderCheckPassed = false;
    private PairResult lastDecisive = PairResult.UNSET;
    private boolean speedCapHit = false;
    private double maxDiffTps = 0.0;
    private final CoastTimer coast = new CoastTimer();
    private double coastSec = Double.NaN;

    private String status = "";
    private long lastNanos = 0;
    private boolean lOpt, lUp, lDown, lTri, lCross, lLeft, lRight;

    // ── SEQUENCE state (trial values live here, never in the robot constants) ──
    private double seqLow = Double.isNaN(TransferMotor.INTAKE_TRANSFER_POWER) ? 0.0 : TransferMotor.INTAKE_TRANSFER_POWER;
    private double seqOpen = Gate.OPEN_POS;              // NaN = unset = gate never opens (firing blocked)
    private IntakeTransferController seqCtl;
    private double seqBuiltCap = Double.NaN, seqBuiltLow = Double.NaN;
    private IntakeTransferController.Output seqOut;
    private String seqMode = "idle";
    private GateCommand seqGateSent = null;
    private double seqGatePosSent = Double.NaN, seqIntakePower = 0.0, seqTransferPower = 0.0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, ProtectedNames.INTAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // as robot/Intake; no power
            intake = m;
        } catch (RuntimeException e) {
            intakeErr = String.valueOf(e.getMessage());
        }
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, TransferMotor.NAME);
            m.setDirection(TransferMotor.DIRECTION);        // as TransferMotor.init; no power
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transfer = m;
        } catch (RuntimeException e) {
            transferErr = String.valueOf(e.getMessage());
        }
        try {
            gate = hardwareMap.get(Servo.class, Gate.NAME); // no position
        } catch (RuntimeException e) {
            gateErr = String.valueOf(e.getMessage());
        }
        try {
            hood = hardwareMap.get(Servo.class, Hood.NAME); // no position
        } catch (RuntimeException e) {
            hoodErr = String.valueOf(e.getMessage());
        }
        Flywheel.INSTANCE.init(hardwareMap); // power 0 only, as every OpMode; never throws
    }

    @Override
    public void init_loop() {
        edgesAndHeld();
        // Flywheel encoder check needs no power, so it already works in init.
        flywheelEncoderCheck();
        show();
    }

    @Override
    public void start() {
        started = true;
    }

    @Override
    public void loop() {
        double dt = dt();
        boolean[] e = edgesAndHeld();
        boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
        boolean held = BringUpLogic.anyPressed(rb, lb, gamepad1.dpad_up, gamepad1.dpad_down,
                gamepad1.triangle, gamepad1.cross, gamepad1.dpad_left, gamepad1.dpad_right);

        if (e[0]) {
            if (held) {
                status = "Release all buttons to switch mechanism";
            } else {
                stopMotors();
                mech = Mech.values()[(mech.ordinal() + 1) % Mech.values().length];
                status = "";
            }
        }

        switch (mech) {
            case INTAKE:   motorMode(0, intake, rb, lb, e, dt); break;
            case TRANSFER: motorMode(1, transfer, rb, lb, e, dt); break;
            case GATE:     gateMode(e); break;
            case HOOD:     hoodMode(e); break;
            case FLYWHEEL: flywheelMode(rb, dt); break;
            case SEQUENCE: sequenceMode(rb, lb, gamepad1.cross, e); break;
        }
        coastSec = coast.update(Flywheel.INSTANCE.getLastPower(), Flywheel.INSTANCE.getFasterTps(), // Fix 2
                COAST_THRESHOLD_TPS, dt);
        show();
    }

    @Override
    public void stop() {
        stopMotors();
    }

    // ── Motors (intake, transfer) ────────────────────────────────────────────

    private void motorMode(int i, DcMotor m, boolean rb, boolean lb, boolean[] e, double dt) {
        if (m == null) return;
        int dir = BringUpLogic.singlePressed(rb, lb); // 0 = RB forward, 1 = LB reverse
        double stick = dir == 0 ? 1.0 : dir == 1 ? -1.0 : 0.0;
        double p = ramp.update(stick, MOTOR_POWER_CAP, MOTOR_RAMP_PER_SEC, 0.0, dt);
        m.setPower(p);
        if (p > 0) {
            ranForward[i] = true;
            testedCap[i] = MOTOR_POWER_CAP;
        }
        if (stick == 0.0 && ranForward[i]) {
            if (e[3]) verdict[i] = Verdict.RIGHT_WAY;
            if (e[4]) verdict[i] = Verdict.WRONG_WAY;
        }
    }

    // ── Servos (gate, hood) ──────────────────────────────────────────────────

    private void gateMode(boolean[] e) {
        if (gate == null) return;
        if (Double.isNaN(gateBase) && WedgeLogic.validPosition(GATE_START_POS)) gateBase = GATE_START_POS;
        if (Double.isNaN(gateBase)) return;
        gateBase = WedgeLogic.step(gateBase, SERVO_STEP, (e[1] ? 1 : 0) - (e[2] ? 1 : 0));
        if (gateBase != gateSent) {
            gate.setPosition(gateBase);
            gateSent = gateBase;
        }
        if (e[3]) gateOpen = gateBase;
        if (e[4]) gateClosed = gateBase;
    }

    private void hoodMode(boolean[] e) {
        if (hood == null) return;
        if (Double.isNaN(hoodBase) && WedgeLogic.validPosition(HOOD_START_POS)) hoodBase = HOOD_START_POS;
        if (Double.isNaN(hoodBase)) return;
        hoodBase = WedgeLogic.step(hoodBase, SERVO_STEP, (e[1] ? 1 : 0) - (e[2] ? 1 : 0));
        if (hoodBase != hoodSent) {
            hood.setPosition(hoodBase);
            hoodSent = hoodBase;
        }
        if (e[3]) hoodMax = hoodBase;
        if (e[4]) hoodMin = hoodBase;
    }

    // ── Sequence (gate + transfer + intake through the real controller) ─────

    private static boolean capValid() {
        return !Double.isNaN(MOTOR_POWER_CAP) && MOTOR_POWER_CAP >= 0.0 && MOTOR_POWER_CAP <= 1.0;
    }

    private void sequenceMode(boolean rb, boolean lb, boolean cross, boolean[] e) {
        double cap = capValid() ? MOTOR_POWER_CAP : 0.0;
        // Small stepped trial values (any time; they only act while RB / LB is held).
        double powerStep = (Double.isNaN(SEQ_POWER_STEP) || SEQ_POWER_STEP <= 0) ? 0.0 : SEQ_POWER_STEP;
        seqLow += ((e[1] ? 1 : 0) - (e[2] ? 1 : 0)) * powerStep;
        seqLow = Math.max(0.0, Math.min(cap, seqLow));
        int openStep = (e[6] ? 1 : 0) - (e[5] ? 1 : 0);
        if (openStep != 0) {
            double base = WedgeLogic.validPosition(seqOpen) ? seqOpen
                    : WedgeLogic.validPosition(gateOpen) ? gateOpen : Gate.CLOSED_POS;
            if (WedgeLogic.validPosition(base)) seqOpen = WedgeLogic.step(base, SERVO_STEP, openStep);
        }

        if (seqCtl == null || cap != seqBuiltCap || seqLow != seqBuiltLow) {
            IntakeTransferController.Config c = new IntakeTransferController.Config(); // manual path, no waits
            c.transferFullPower = cap;
            c.transferLowPower = seqLow;
            seqCtl = new IntakeTransferController(c);
            seqBuiltCap = cap;
            seqBuiltLow = seqLow;
        }

        int one = BringUpLogic.singlePressed(rb, lb); // 0 = RB only, 1 = LB only, else neither / both
        if (one != 0 && one != 1) {
            // Hold-to-run: released (or both) = motors 0 and the gate back to closed.
            seqMode = "idle";
            seqOut = null;
            seqIntakePower = 0.0;
            seqTransferPower = 0.0;
            if (intake != null) intake.setPower(0.0);
            if (transfer != null) transfer.setPower(0.0);
            if (seqGateSent == GateCommand.OPEN) sendSeqGate(GateCommand.CLOSED);
            return;
        }
        IntakeTransferController.Inputs in = new IntakeTransferController.Inputs();
        in.mode = one == 0 ? RobotMode.INTAKE : RobotMode.SHOOT;
        in.nowSec = getRuntime();
        in.manualIntake = one == 0;
        in.fireOverride = one == 1 && cross;
        in.gateConfigured = gate != null && WedgeLogic.validPosition(seqOpen) && WedgeLogic.validPosition(Gate.CLOSED_POS);
        seqOut = seqCtl.update(in);
        seqMode = String.valueOf(in.mode);
        // Everything below comes from the one interlocked output.
        seqIntakePower = intake == null ? 0.0 : seqOut.intakePower * cap;
        seqTransferPower = transfer == null ? 0.0 : seqOut.transferPower;
        if (intake != null) intake.setPower(seqIntakePower);
        if (transfer != null) transfer.setPower(seqTransferPower);
        sendSeqGate(seqOut.gate);
    }

    /** Sends the gate position for cmd when it (or the trial open position) changed; NaN = nothing. */
    private void sendSeqGate(GateCommand cmd) {
        if (gate == null) return;
        double pos = Gate.positionFor(cmd, seqOpen, Gate.CLOSED_POS);
        if (Double.isNaN(pos) || (cmd == seqGateSent && pos == seqGatePosSent)) return;
        gate.setPosition(pos);
        seqGateSent = cmd;
        seqGatePosSent = pos;
    }

    // ── Flywheel ─────────────────────────────────────────────────────────────

    private void flywheelEncoderCheck() {
        Flywheel f = Flywheel.INSTANCE;
        f.update();
        // Signed readings: getVelocity1Tps() / 2Tps() are absolute values and would hide a wrong direction.
        PairResult r = BringUpLogic.encoderPair(f.getSignedVelocity1Tps(), f.getSignedVelocity2Tps(), MIN_CHECK_TPS);
        if (r == PairResult.PASS || r == PairResult.BOTH_NEGATIVE
                || r == PairResult.MOTOR1_NEGATIVE || r == PairResult.MOTOR2_NEGATIVE) {
            lastDecisive = r;
        }
        // Passing needs a no-power reading.
        if (r == PairResult.PASS && f.getLastPower() == 0.0) encoderCheckPassed = true;
    }

    private void flywheelMode(boolean rb, double dt) {
        Flywheel f = Flywheel.INSTANCE;
        if (!f.isConfigured()) return;
        if (f.getLastPower() == 0.0) flywheelEncoderCheck();
        else f.update();

        double p = 0.0;
        if (!encoderCheckPassed) {
            ramp.reset();
            status = "Flywheel locked: pass the no-power encoder check first (spin it by hand)";
        } else if (rb) {
            double want = ramp.update(1.0, FLYWHEEL_POWER_CAP, FLYWHEEL_RAMP_PER_SEC, 0.0, dt);
            // Cap on the FASTER encoder (review Fix 2): a dead encoder can't hide the real speed.
            if (BringUpLogic.speedAllowed(f.getFasterTps(), FLYWHEEL_SPEED_CAP_TPS)) {
                p = want;
                speedCapHit = false;
            } else {
                ramp.reset();
                speedCapHit = true;
            }
            double v1 = f.getVelocity1Tps(), v2 = f.getVelocity2Tps();
            if (!Double.isNaN(v1) && !Double.isNaN(v2)) maxDiffTps = Math.max(maxDiffTps, Math.abs(v1 - v2));
        } else {
            ramp.reset();
        }
        f.setPower(p);
    }

    // ── Helpers ──────────────────────────────────────────────────────────────

    private void stopMotors() {
        ramp.reset();
        if (intake != null) intake.setPower(0.0);
        if (transfer != null) transfer.setPower(0.0);
        Flywheel.INSTANCE.setPower(0.0);
    }

    /** Edges: [0] Options, [1] Dpad up, [2] Dpad down, [3] Triangle, [4] Cross, [5] Dpad left, [6] Dpad right. */
    private boolean[] edgesAndHeld() {
        boolean o = gamepad1.options, u = gamepad1.dpad_up, d = gamepad1.dpad_down,
                t = gamepad1.triangle, c = gamepad1.cross, l = gamepad1.dpad_left, r = gamepad1.dpad_right;
        boolean[] e = { o && !lOpt, u && !lUp, d && !lDown, t && !lTri, c && !lCross, l && !lLeft, r && !lRight };
        lOpt = o; lUp = u; lDown = d; lTri = t; lCross = c; lLeft = l; lRight = r;
        return e;
    }

    private double dt() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0.0 : (now - lastNanos) / 1e9;
        lastNanos = now;
        return dt;
    }

    private static String n3(double v) { return BringUpLogic.num3(v); }

    private void show() {
        telemetry.addLine("══ V2 MECHANISM TEST (TUNING ONLY) ══  bypasses the robot wrappers");
        telemetry.addLine(">>> MECHANISM: " + mech + " <<<   [Options = next, all buttons released]");
        telemetry.addData("Mode", started ? "RUNNING" : "INIT (nothing moves)");
        if (!status.isEmpty()) telemetry.addData("Status", status);
        switch (mech) {
            case INTAKE:   showMotor(0, intake, intakeErr, "intake (robot/Intake, protected)"); break;
            case TRANSFER: showMotor(1, transfer, transferErr, "transfer (TransferMotor)"); break;
            case GATE:     showServo("gate", gate, gateErr, GATE_START_POS, gateSent, "OPEN_POS", gateOpen, "CLOSED_POS", gateClosed, "Gate"); break;
            case HOOD:     showServo("hood", hood, hoodErr, HOOD_START_POS, hoodSent, "MAX_POS", hoodMax, "MIN_POS", hoodMin, "Hood"); break;
            case FLYWHEEL: showFlywheel(); break;
            case SEQUENCE: showSequence(); break;
        }
        telemetry.addLine("Driver Station STOP is the real stop.");
        telemetry.update();
    }

    private void showMotor(int i, DcMotor m, String err, String label) {
        if (m == null) {
            telemetry.addData(label, "not configured (" + err + ")");
            return;
        }
        telemetry.addData(label, String.format(Locale.US, "power %.2f, cap %s, ramp %s", m.getPower(),
                n3(MOTOR_POWER_CAP), n3(MOTOR_RAMP_PER_SEC)));
        if (!JogRamp.settingsValid(MOTOR_POWER_CAP, MOTOR_RAMP_PER_SEC, 0.0)) {
            telemetry.addLine("DISABLED: set MOTOR_POWER_CAP and MOTOR_RAMP_PER_SEC");
        }
        telemetry.addLine("Hold RB = forward, LB = reverse. After a forward run: △ = moved balls the RIGHT way, ✕ = WRONG way");
        telemetry.addData("Result", verdict[i] + (Double.isNaN(testedCap[i]) ? "" : " at cap " + n3(testedCap[i])));
        if (i == 1) {
            String dir = String.valueOf(TransferMotor.DIRECTION);
            String suggested = verdict[1] == Verdict.WRONG_WAY ? BringUpLogic.flipDirection(dir) : dir;
            telemetry.addLine("── Paste into robot/IntakeHardware.java, TransferMotor ──");
            telemetry.addLine("public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction." + suggested + ";");
            telemetry.addLine("public static final double POWER = "
                    + (verdict[1] == Verdict.RIGHT_WAY ? n3(testedCap[1]) : "Double.NaN") + ";  // the cap you tested");
        } else {
            telemetry.addLine("── Result (robot/Intake.java is protected: ask before editing) ──");
            if (verdict[0] == Verdict.RIGHT_WAY) {
                telemetry.addLine("Intake: + power pulls balls IN at cap " + n3(testedCap[0]) + ". Intake.java uses 1.0 / -1.0.");
            } else if (verdict[0] == Verdict.WRONG_WAY) {
                telemetry.addLine("Intake: + power runs the WRONG way. Intake.java sets no direction: fixing it means editing a protected file.");
            }
        }
    }

    private void showServo(String label, Servo s, String err, double startPos, double sent,
                           String aName, double a, String bName, double b, String cls) {
        if (s == null) {
            telemetry.addData(label, "not configured (" + err + ")");
            return;
        }
        telemetry.addLine("WARNING: never force it past its stop (servo stall, R502). Small steps.");
        telemetry.addData("start pos (Dashboard)", n3(startPos) + (Double.isNaN(sent) ? "  (type it = the physical position; nothing sent yet)" : ""));
        telemetry.addData("sent", n3(sent));
        telemetry.addLine("Dpad ↑/↓ = ± SERVO_STEP (" + n3(SERVO_STEP) + ")  △ = record " + aName + "  ✕ = record " + bName);
        telemetry.addLine("── Paste into robot/" + (cls.equals("Gate") ? "IntakeHardware" : "ShooterHardware") + ".java, " + cls + " ──");
        telemetry.addLine("public static final double " + aName + " = " + n3(a) + ";");
        telemetry.addLine("public static final double " + bName + " = " + n3(b) + ";");
    }

    private void showSequence() {
        telemetry.addLine("Hold RB = INTAKE, hold LB = SHOOT, LB + ✕ = FIRE. Release = stop + gate closed.");
        telemetry.addLine("Dpad ↑/↓ = LOW ± " + n3(SEQ_POWER_STEP) + "   Dpad →/← = gate open ± " + n3(SERVO_STEP));
        if (!capValid()) telemetry.addLine("DISABLED: set MOTOR_POWER_CAP (motors send 0)");
        if (gate == null) telemetry.addData("gate", "not configured (" + gateErr + "): firing blocked");
        else if (!WedgeLogic.validPosition(seqOpen)) telemetry.addLine("Gate open position unset: firing blocked (Dpad → to step it)");
        if (transfer == null) telemetry.addData("transfer", "not configured (" + transferErr + ")");
        if (intake == null) telemetry.addData("intake", "not configured (" + intakeErr + ")");
        telemetry.addData("Mode", seqMode);
        telemetry.addData("Fire condition", seqOut != null && seqOut.fireCondition);
        telemetry.addData("Status", seqOut == null ? "-" : String.valueOf(seqOut.status));
        telemetry.addData("Gate command", (seqGateSent == null ? "none sent" : seqGateSent + " at " + n3(seqGatePosSent))
                + (seqOut == null ? "" : "  (this loop: " + seqOut.gate + ")"));
        telemetry.addData("Transfer power", String.format(Locale.US, "%.2f  (%s)", seqTransferPower,
                seqOut == null ? "-" : String.valueOf(seqOut.transferLevel)));
        telemetry.addData("Intake power", String.format(Locale.US, "%.2f", seqIntakePower));
        telemetry.addData("Trial LOW / FULL (= cap)", n3(seqLow) + " / " + n3(MOTOR_POWER_CAP));
        telemetry.addData("Trial gate open / closed", n3(seqOpen) + " / " + n3(Gate.CLOSED_POS));
        telemetry.addLine("── Paste into robot/IntakeHardware.java (first the gate, then the low power) ──");
        telemetry.addLine("Gate: public static final double OPEN_POS = " + n3(seqOpen) + ";");
        telemetry.addLine("TransferMotor: public static final double INTAKE_TRANSFER_POWER = " + n3(seqLow) + ";");
    }

    private void showFlywheel() {
        Flywheel f = Flywheel.INSTANCE;
        if (!f.isConfigured()) {
            telemetry.addData("flywheel", "not configured (" + f.getError() + ")");
            return;
        }
        telemetry.addLine("!!! KEEP CLEAR: the flywheel coasts after release (FLOAT) !!!");
        PairResult live = BringUpLogic.encoderPair(f.getSignedVelocity1Tps(), f.getSignedVelocity2Tps(), MIN_CHECK_TPS);
        telemetry.addData("Step 1 (no power, spin by hand the shooting way)", live + ": " + BringUpLogic.encoderPairAdvice(live));
        telemetry.addData("Encoder check", encoderCheckPassed ? "PASSED this session" : "NOT PASSED (flywheel locked)");
        telemetry.addData("motor 1 / 2 (tps, signed)", String.format(Locale.US, "%+.0f / %+.0f", f.getSignedVelocity1Tps(), f.getSignedVelocity2Tps()));
        telemetry.addData("power", String.format(Locale.US, "%.2f (cap %s, ramp %s, speed cap %s tps)", f.getLastPower(),
                n3(FLYWHEEL_POWER_CAP), n3(FLYWHEEL_RAMP_PER_SEC), n3(FLYWHEEL_SPEED_CAP_TPS)));
        if (speedCapHit) telemetry.addLine("SPEED CAP / NO READING: power 0");
        telemetry.addLine("Step 2 (after the check passes): hold RB to spin up.");
        telemetry.addData("Time since power-off (above COAST_THRESHOLD_TPS)", Double.isNaN(COAST_THRESHOLD_TPS)
                ? "threshold unset" : (Double.isNaN(coastSec) ? "-" : String.format(Locale.US, "%.1f s", coastSec)));
        telemetry.addData("Largest |motor1 - motor2| while powered", String.format(Locale.US,
                "%.0f tps (data for MISMATCH_TPS, not a recommendation)", maxDiffTps));
        String d1 = String.valueOf(Flywheel.MOTOR1_DIRECTION), d2 = String.valueOf(Flywheel.MOTOR2_DIRECTION);
        if (lastDecisive == PairResult.BOTH_NEGATIVE || lastDecisive == PairResult.MOTOR1_NEGATIVE) d1 = BringUpLogic.flipDirection(d1);
        if (lastDecisive == PairResult.BOTH_NEGATIVE || lastDecisive == PairResult.MOTOR2_NEGATIVE) d2 = BringUpLogic.flipDirection(d2);
        telemetry.addLine("── Paste into robot/ShooterHardware.java, Flywheel (from the last hand-spin result) ──");
        telemetry.addLine("public static final DcMotorSimple.Direction MOTOR1_DIRECTION = DcMotorSimple.Direction." + d1 + ";");
        telemetry.addLine("public static final DcMotorSimple.Direction MOTOR2_DIRECTION = DcMotorSimple.Direction." + d2 + ";");
    }
}
