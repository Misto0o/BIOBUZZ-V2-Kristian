package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Utils.DriveLogic.FieldCentricMath;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.BallSensors;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.TransferMotor;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.BallCounter;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic.WedgeState;
import org.firstinspires.ftc.teamcode.robot.Intake.Wedge;

import java.util.Locale;

/**
 * TUNING ONLY. "Tune: V2 Full Robot Test": drive + intake + transfer (as shooting) + gate + flower
 * wedge together, WITHOUT the flywheels. Compiles; source-text tested; NOT verified on the robot.
 * Plain Driver Station telemetry, no FTC Dashboard (R704). Not wired into V2TeleOp.
 *
 * Uses the REAL classes, the same way V2TeleOp does (no copied logic):
 * - Drive: Drivetrain.getInstance().drive(...) with Utils/DriveLogic.FieldCentricMath.robotCentricCommand
 *   (robot-centric, scaled; as V2FieldCentricTest's ROBOT mode).
 * - Intake / transfer / gate: ONE IntakeTransferController built like V2TeleOp's (same BallSensors
 *   counting config, TransferMotor.POWER = FULL, TransferMotor.INTAKE_TRANSFER_POWER = LOW), but with
 *   requireShooterReady = false (no flywheels here). Its interlocked output goes to
 *   Intake.INSTANCE.on/idle/reverse, TransferMotor.INSTANCE.apply(out) and Gate.INSTANCE.apply(out).
 *   The gate is NEVER commanded any other way. Releasing everything (or the safety stop) sends
 *   Intake.INSTANCE.idle() and TransferMotor.INSTANCE.stop() (power 0, which the interlock always allows),
 *   and the gate still follows the controller output, which is CLOSED outside SHOOT.
 * - Wedge: Intake.Wedge.outputFor(state) + Wedge.INSTANCE.command(out) (WedgeLogic checks the positions).
 *
 * Gamepad 1 (after Start; see LEGEND):
 *   Left stick = drive / strafe, right stick X = turn. Speed capped at DRIVE_SPEED_CAP; hold RB = full.
 *   Hold RT = INTAKE (intake full, transfer LOW = INTAKE_TRANSFER_POWER, gate closed). Release = stop.
 *   Hold LB = SHOOT (gate closed). Hold LB + Cross = FIRE (controller fire override: gate OPEN and
 *     transfer FULL in the same loop). Release Cross = gate closed, transfer back to LOW, same loop.
 *   Dpad up = wedge DOWN (deployed), Dpad down = wedge UP (stowed / raised for the start, R102).
 *   Share (Back) = SAFETY STOP toggle: every motor 0, gate closed, drive zeroed, wedge frozen,
 *     until Share (Back) is pressed again.
 *
 * G403: init() only gets hardware (wrappers send power 0 / no servo position); init_loop() reads
 * sensors and tracks buttons only. The first gate command (CLOSED) goes out on the first loop after
 * Start, exactly as V2TeleOp. Every mechanism is optional: a missing one is skipped with a telemetry
 * line, and driving never depends on any of them.
 */
@TeleOp(name = "Tune: V2 Full Robot Test", group = "Tuning")
public class V2FullRobotTest extends OpMode {

    // ── UI choices for this test (NOT measured robot values) ──
    /** Drive stick scale 0-1 when RB is not held. Safe default, UI choice. */
    public static final double DRIVE_SPEED_CAP = 0.5;
    /** Drive stick scale while RB is held. */
    public static final double DRIVE_SPEED_FULL = 1.0;
    /** Trigger press threshold 0-1 (same as V2TeleOp). */
    public static final double TRIGGER_PRESSED = 0.3;

    /** Exact telemetry text when firing cannot open the gate (OPEN_POS unset). */
    public static final String FIRING_BLOCKED = "FIRING BLOCKED: set gate open position";
    /** Exact telemetry text when the wedge positions are unset. */
    public static final String WEDGE_NOT_SET = "WEDGE POSITIONS NOT SET (use Tune: V2 Wedge)";

    /** Control legend shown on the Driver Station every loop. Every button the loop reads is here. */
    public static final String[] LEGEND = {
            "Left stick = drive / strafe   Right stick X = turn",
            "Right bumper (hold) = full drive speed (else cap " + DRIVE_SPEED_CAP + ")",
            "Right trigger (hold) = INTAKE (intake + transfer LOW, gate closed)",
            "Left bumper (hold) = SHOOT   Left bumper + Cross (hold) = FIRE (gate open + transfer FULL)",
            "Dpad up = wedge DOWN (deployed)   Dpad down = wedge UP (stowed)",
            "Share (Back) = SAFETY STOP on / off (motors 0, gate closed, drive 0)",
    };

    // ── Drive ──
    private boolean driveOk = false;
    private String driveError = "";
    private double driveScale = DRIVE_SPEED_CAP;
    private double[] driveCmd = {0.0, 0.0, 0.0};

    // ── Intake path ──
    private boolean intakeOk = false, transferOk = false, gateOk = false, sensorsOk = false;
    private String intakeError = "", transferError = "", gateError = "", sensorsError = "";
    private IntakeTransferController itc;
    private IntakeTransferController.Output itcOut = null;
    private String modeLabel = "IDLE";
    private double intakePowerSent = 0.0;

    // ── Wedge ──
    private boolean wedgeOk = false;
    private String wedgeError = "";
    private WedgeState wedgeRequested = WedgeState.UNKNOWN;
    private WedgeLogic.Output wedgeOut = null;

    // ── Buttons / safety ──
    private boolean stopped = false;
    private boolean lastBack, lastUp, lastDown;
    private boolean started = false;
    private String loopError = "";

    @Override
    public void init() {
        // Drivetrain.init: gets the 4 motors and sets directions / BRAKE only; no power (G403).
        try {
            Drivetrain.getInstance().init(hardwareMap);
            driveOk = true;
        } catch (RuntimeException e) {
            driveOk = false;
            driveError = String.valueOf(e.getMessage());
        }
        // Each part separately, as V2TeleOp: a missing one never blocks driving or the others.
        try {
            Intake.INSTANCE.init(hardwareMap);            // power 0 only
            intakeOk = true;
        } catch (RuntimeException e) {
            intakeError = String.valueOf(e.getMessage());
        }
        try {
            TransferMotor.INSTANCE.init(hardwareMap);     // power 0 only
            transferOk = true;
        } catch (RuntimeException e) {
            transferError = String.valueOf(e.getMessage());
        }
        try {
            Gate.INSTANCE.init(hardwareMap);              // NO position (G403)
            gateOk = true;
        } catch (RuntimeException e) {
            gateError = String.valueOf(e.getMessage());
        }
        try {
            BallSensors.INSTANCE.init(hardwareMap);       // never throws for a missing sensor; inputs only
            sensorsOk = true;
        } catch (RuntimeException e) {
            sensorsError = String.valueOf(e.getMessage());
        }
        try {
            Wedge.INSTANCE.init(hardwareMap);             // directions only, NO position (G403)
            wedgeOk = true;
        } catch (RuntimeException e) {
            wedgeError = String.valueOf(e.getMessage());
        }

        // Controller built like V2TeleOp's, without the shooter (no flywheels in this test).
        IntakeTransferController.Config c = new IntakeTransferController.Config();
        c.digitalCounter = BallSensors.counterConfig();
        c.requireShooterReady = false;
        c.transferFullPower = TransferMotor.POWER;
        c.transferLowPower = TransferMotor.INTAKE_TRANSFER_POWER;
        try {
            itc = new IntakeTransferController(c);
        } catch (IllegalArgumentException e) {
            // Bad constant: as V2TeleOp, count unavailable and transfer powers unset (transfer sends 0).
            c.digitalCounter = new BallCounter.Config();
            c.transferFullPower = Double.NaN;
            c.transferLowPower = Double.NaN;
            sensorsOk = false;
            sensorsError = "bad ball-count or transfer-power constant: " + e.getMessage();
            transferError = "bad transfer-power constant (transfer sends 0): " + e.getMessage();
            itc = new IntakeTransferController(c);
        }
        show();
    }

    @Override
    public void init_loop() {
        // G403: nothing is commanded here. Buttons are tracked so a press held through Start does not count.
        buttonEdges();
        readBallSensors(); // digital reads only
        show();
    }

    @Override
    public void start() {
        started = true;
    }

    @Override
    public void loop() {
        boolean[] e = buttonEdges();
        if (e[0]) stopped = !stopped;

        // 1. DRIVE first, guarded on its own: a mechanism fault never stops driving.
        driveStep();

        // 2. Intake / transfer / gate through the one controller (guarded).
        try {
            intakeStep();
        } catch (RuntimeException ex) {
            loopError = "intake path: " + ex.getMessage();
        }

        // 3. Wedge (guarded).
        try {
            wedgeStep(e[1], e[2]);
        } catch (RuntimeException ex) {
            loopError = "wedge: " + ex.getMessage();
        }
        show();
    }

    @Override
    public void stop() {
        try {
            if (driveOk) Drivetrain.getInstance().drive(0, 0, 0);
        } catch (RuntimeException ignored) {
            // never block stop
        }
        if (intakeOk) Intake.INSTANCE.idle();
        if (transferOk) TransferMotor.INSTANCE.stop();
        // Gate and wedge: no command on stop (as V2TeleOp).
    }

    // ── Steps ────────────────────────────────────────────────────────────────

    private void driveStep() {
        driveScale = gamepad1.right_bumper ? DRIVE_SPEED_FULL : DRIVE_SPEED_CAP;
        driveCmd = stopped ? new double[]{0.0, 0.0, 0.0}
                : FieldCentricMath.robotCentricCommand(
                        -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, driveScale);
        if (!driveOk) return;
        try {
            Drivetrain.getInstance().drive(driveCmd[0], driveCmd[1], driveCmd[2]);
        } catch (RuntimeException ex) {
            driveOk = false;
            driveError = "drive failed: " + ex.getMessage();
        }
    }

    private void intakeStep() {
        readBallSensors();
        boolean rt = gamepad1.right_trigger > TRIGGER_PRESSED;
        boolean lb = gamepad1.left_bumper;
        boolean run = !stopped && (rt || lb);

        IntakeTransferController.Inputs in = new IntakeTransferController.Inputs();
        // Released or stopped = INTAKE with nothing held: the controller then commands the gate CLOSED.
        in.mode = run && lb ? RobotMode.SHOOT : RobotMode.INTAKE;
        in.nowSec = getRuntime();
        try {
            if (sensorsOk) BallSensors.INSTANCE.fill(in.digital);
        } catch (RuntimeException ex) {
            sensorsOk = false;
            sensorsError = "fill failed: " + ex.getMessage();
        }
        in.gateConfigured = gateOk && Gate.INSTANCE.isConfigured();
        in.manualIntake = run && rt;
        in.fireOverride = run && lb && gamepad1.cross; // real fire override (SHOOT only)
        itcOut = itc.update(in);

        if (stopped) modeLabel = "STOPPED";
        else if (!run) modeLabel = "IDLE";
        else if (itcOut.status == IntakeTransferController.Status.FIRE_OVERRIDE) modeLabel = "FIRING";
        else modeLabel = String.valueOf(in.mode);

        if (run) {
            // Everything from the one interlocked output, as V2TeleOp.
            if (intakeOk) {
                if (itcOut.intakePower > 0)      Intake.INSTANCE.on();
                else if (itcOut.intakePower < 0) Intake.INSTANCE.reverse();
                else                             Intake.INSTANCE.idle();
            }
            intakePowerSent = intakeOk ? itcOut.intakePower : 0.0;
            if (transferOk) TransferMotor.INSTANCE.apply(itcOut);
        } else {
            // Hold-to-run: released or safety stop = power 0 (always allowed by the interlock).
            if (intakeOk) Intake.INSTANCE.idle();
            intakePowerSent = 0.0;
            if (transferOk) TransferMotor.INSTANCE.stop();
        }
        // Gate only from the controller output (CLOSED unless firing in SHOOT). First command after Start.
        if (gateOk) Gate.INSTANCE.apply(itcOut);
    }

    private void wedgeStep(boolean upEdge, boolean downEdge) {
        if (stopped) return;
        // Dpad up = DOWN (deployed), Dpad down = UP (stowed): the meanings of Intake.Wedge.
        if (upEdge && !downEdge) wedgeRequested = WedgeState.DOWN;
        else if (downEdge && !upEdge) wedgeRequested = WedgeState.UP;
        wedgeOut = Wedge.outputFor(wedgeRequested); // UNKNOWN / unset positions = nothing sent
        if (wedgeOk && Wedge.positionsSet()) Wedge.INSTANCE.command(wedgeOut);
    }

    // ── Helpers ──────────────────────────────────────────────────────────────

    /** Edges: [0] Share/Back, [1] Dpad up, [2] Dpad down. Also called in init_loop (tracking only). */
    private boolean[] buttonEdges() {
        boolean b = gamepad1.back, u = gamepad1.dpad_up, d = gamepad1.dpad_down;
        boolean[] e = { b && !lastBack, u && !lastUp, d && !lastDown };
        lastBack = b; lastUp = u; lastDown = d;
        return e;
    }

    /** Digital reads only (no I2C). Guarded: a sensor problem never blocks driving. */
    private void readBallSensors() {
        if (!sensorsOk) return;
        try {
            BallSensors.INSTANCE.update();
        } catch (RuntimeException ex) {
            sensorsOk = false;
            sensorsError = "read failed: " + ex.getMessage();
        }
    }

    // ── Telemetry ────────────────────────────────────────────────────────────

    private void show() {
        telemetry.addLine("== V2 FULL ROBOT TEST (TUNING ONLY, no flywheels) ==");
        telemetry.addData("State", !started ? "INIT (nothing moves)" : stopped ? "SAFETY STOP (Share / Back to resume)" : "RUNNING");
        if (!loopError.isEmpty()) telemetry.addData("Last error", loopError);

        // Drive
        if (!driveOk) telemetry.addLine("DRIVE: not configured (" + driveError + ")");
        telemetry.addData("Drive speed cap", String.format(Locale.US, "%.2f%s", driveScale,
                gamepad1.right_bumper ? " (RB: full)" : ""));
        telemetry.addData("drive(y, x, rx)", String.format(Locale.US, "%.2f, %.2f, %.2f", driveCmd[0], driveCmd[1], driveCmd[2]));

        // Intake path
        telemetry.addData("Mode", modeLabel);
        telemetry.addData("Fire condition", itcOut != null && itcOut.fireCondition);
        telemetry.addData("Controller status", itcOut == null ? "-" : String.valueOf(itcOut.status));
        if (!intakeOk) telemetry.addLine("INTAKE: not configured (" + intakeError + ")");
        else telemetry.addData("Intake power", String.format(Locale.US, "%.0f", intakePowerSent));
        if (!transferOk) {
            telemetry.addLine("TRANSFER: not configured (" + transferError + ")");
        } else {
            telemetry.addData("Transfer power", String.format(Locale.US, "%.2f (%s)",
                    TransferMotor.INSTANCE.getLastPower(), itcOut == null ? "-" : String.valueOf(itcOut.transferLevel)));
            if (!TransferMotor.isPowerSet()) telemetry.addLine("TransferMotor.POWER unset: FULL sends 0");
            if (Double.isNaN(TransferMotor.INTAKE_TRANSFER_POWER)) telemetry.addLine("INTAKE_TRANSFER_POWER unset: LOW sends 0");
        }
        if (!gateOk) {
            telemetry.addLine("GATE: not configured (" + gateError + "): firing blocked");
        } else {
            telemetry.addData("Gate command", Gate.INSTANCE.getLastCommand() == null
                    ? "none sent yet" : String.valueOf(Gate.INSTANCE.getLastCommand()));
            if (Double.isNaN(Gate.OPEN_POS)) telemetry.addLine(FIRING_BLOCKED);
        }

        // Ball count + sensors
        if (itc.isCountAvailable()) {
            telemetry.addData("Balls", "%d / %d", itcOut != null ? itcOut.count : itc.getCount(), BallCounter.MAX_BALLS);
        } else {
            telemetry.addData("Balls", "UNAVAILABLE (entry beam missing, times unset or stuck)");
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

        // Wedge
        if (!wedgeOk) {
            telemetry.addLine("WEDGE: not configured (" + wedgeError + ")");
        } else {
            if (!Wedge.positionsSet()) telemetry.addLine(WEDGE_NOT_SET);
            telemetry.addData("Wedge", wedgeRequested == WedgeState.UNKNOWN ? "UNKNOWN (nothing sent yet)"
                    : wedgeRequested + " requested (" + (wedgeOut == null ? "-" : String.valueOf(wedgeOut.status)) + ")");
            telemetry.addData("Wedge sent left / right", String.format(Locale.US, "%.3f / %.3f",
                    Wedge.INSTANCE.getLastLeft(), Wedge.INSTANCE.getLastRight()));
        }

        telemetry.addLine("── Controls ──");
        for (String line : LEGEND) telemetry.addLine(line);
        telemetry.addLine("Driver Station STOP is the real stop.");
        telemetry.update();
    }
}
