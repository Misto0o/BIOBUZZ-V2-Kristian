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
 * TUNING ONLY. "Tune: V2 Full Robot Test": drive + intake + transfer + gate + flower wedge together,
 * WITHOUT the flywheels (a FAKE rev timer stands in for "flywheels at speed"). Compiles; source-text
 * and unit tested (the button state machine); NOT verified on the robot. Plain Driver Station
 * telemetry, no FTC Dashboard (R704). Not wired into V2TeleOp.
 *
 * Uses the REAL classes, the same way V2TeleOp does (no copied logic):
 * - Drive: Drivetrain.getInstance().drive(...) with Utils/DriveLogic.FieldCentricMath.robotCentricCommand
 *   (robot-centric), full stick range (no speed limiter), every loop after Start, independent of
 *   every mechanism and of the state below.
 * - Intake / transfer / gate: ONE IntakeTransferController built like V2TeleOp's (same BallSensors
 *   counting config, TransferMotor.POWER = FULL, TransferMotor.INTAKE_TRANSFER_POWER = LOW) with
 *   requireShooterReady = true. Its inputs come from the state machine (ShootTestLogic):
 *   shooterReady = the fake rev finished, feed = Square held once READY (the same two inputs V2TeleOp
 *   feeds), so the controller's real rule (fire button AND ready) is what opens the gate. The fire
 *   override is NOT used. emptyDebounceSec stays unset, so the controller stays on its manual (feed
 *   button) path and never fires or switches mode on its own. Its interlocked output goes to
 *   Intake.INSTANCE.on/idle/reverse, TransferMotor.INSTANCE.apply(out) and Gate.INSTANCE.apply(out).
 *   The gate is NEVER commanded any other way. IDLE (Circle) sends Intake.INSTANCE.idle() and
 *   TransferMotor.INSTANCE.stop() (power 0, the calls V2TeleOp uses on stop), and the gate still
 *   follows the controller output, which is CLOSED outside SHOOT.
 * - Wedge: Intake.Wedge.outputFor(state) + Wedge.INSTANCE.command(out) (WedgeLogic checks the positions).
 *
 * Gamepad 1 (after Start; see LEGEND):
 *   Left stick = drive / strafe, right stick X = turn (full range, always).
 *   Triangle = INTAKE on, latched (intake full, transfer LOW, gate closed). Also leaves a shoot state.
 *   Circle = KILL: intake 0, transfer 0, gate closed, shoot mode off, fake rev cancelled, IDLE.
 *   Square = SHOOT with a FAKE rev: 1st press = REVVING for FAKE_REV_SECONDS (presses ignored), then
 *     READY. In READY, press and hold Square = FIRING (gate open + transfer FULL in the same loop);
 *     release = gate closed + transfer back to LOW in the same loop, back to READY.
 *   Dpad up = wedge DOWN (deployed), Dpad down = wedge UP (stowed / raised for the start, R102).
 *
 * G403: init() only gets hardware (wrappers send power 0 / no servo position); init_loop() reads
 * sensors and tracks buttons only (the state machine is not updated there). The first gate command
 * (CLOSED) goes out on the first loop after Start, exactly as V2TeleOp. Every mechanism is optional:
 * a missing one is skipped with a telemetry line, and driving never depends on any of them.
 */
@TeleOp(name = "Tune: V2 Full Robot Test", group = "Tuning")
public class V2FullRobotTest extends OpMode {

    // ── UI choices for this test (NOT measured robot values) ──
    /** Stick scale for the drive: 1.0 = full range. There is no speed limiter in this test. */
    public static final double FULL_STICK_SCALE = 1.0;
    /** Fake flywheel spin-up time, seconds, before READY. UI choice (no flywheels run). */
    public static final double FAKE_REV_SECONDS = 2.0;

    /** Exact telemetry text when firing cannot open the gate (OPEN_POS unset). */
    public static final String FIRING_BLOCKED = "FIRING BLOCKED: set gate open position";
    /** Exact telemetry text when the full transfer power is unset. */
    public static final String TRANSFER_FULL_NOT_SET =
            "FULL TRANSFER POWER NOT SET (TransferMotor.POWER): transfer gets 0 while firing";
    /** Exact telemetry text when the wedge positions are unset. */
    public static final String WEDGE_NOT_SET = "WEDGE POSITIONS NOT SET (use Tune: V2 Wedge)";

    /** Control legend shown on the Driver Station every loop. Every button the loop reads is here. */
    public static final String[] LEGEND = {
            "Left stick = drive / strafe   Right stick X = turn (full speed)",
            "Triangle = INTAKE on (stays on until Circle)",
            "Circle = KILL: intake + transfer off, gate closed, IDLE (drive still works)",
            "Square = SHOOT: fake rev " + FAKE_REV_SECONDS + " s, then hold Square = FIRE",
            "Dpad up = wedge DOWN (deployed)   Dpad down = wedge UP (stowed)",
    };

    /** States shown on the screen. */
    public enum TestState { IDLE, INTAKE, REVVING, READY, FIRING }

    /**
     * PURE button state machine of this test (no hardware; unit-tested in FullRobotTestSourceTest).
     * Priority each update: Circle (to IDLE), then Triangle (to INTAKE), then Square / the rev timer.
     * - IDLE / INTAKE + Square press = REVVING (timer starts).
     * - REVVING: Square ignored; READY once revSeconds have passed.
     * - READY + Square press (a new press seen in READY) = FIRING. A Square held since REVVING does
     *   not fire.
     * - FIRING while Square is held; release = READY.
     */
    public static final class ShootTestLogic {
        private final double revSeconds;
        private TestState state = TestState.IDLE;
        private double revStartSec = Double.NaN;

        /** @param revSeconds fake spin-up time; NaN, infinite or negative = never READY (fail closed) */
        public ShootTestLogic(double revSeconds) {
            this.revSeconds = revSeconds;
        }

        /**
         * One loop.
         * @param nowSec        time in seconds (not finite = the rev timer never finishes)
         * @param trianglePress Triangle rising edge
         * @param circlePress   Circle rising edge
         * @param squarePress   Square rising edge
         * @param squareHeld    Square held now
         * @return the new state
         */
        public TestState update(double nowSec, boolean trianglePress, boolean circlePress,
                                boolean squarePress, boolean squareHeld) {
            if (circlePress) {
                state = TestState.IDLE;
                revStartSec = Double.NaN;
                return state;
            }
            if (trianglePress) {
                state = TestState.INTAKE;
                revStartSec = Double.NaN;
                return state;
            }
            switch (state) {
                case IDLE:
                case INTAKE:
                    if (squarePress) {
                        state = TestState.REVVING;
                        revStartSec = nowSec;
                    }
                    break;
                case REVVING:
                    if (revTimeDone(nowSec)) state = TestState.READY; // Square presses ignored here
                    break;
                case READY:
                    if (squarePress && squareHeld) state = TestState.FIRING;
                    break;
                case FIRING:
                    if (!squareHeld) state = TestState.READY;
                    break;
            }
            return state;
        }

        public TestState getState() { return state; }

        /** REVVING, READY or FIRING: the controller runs in SHOOT. */
        public boolean isShootMode() {
            return state == TestState.REVVING || state == TestState.READY || state == TestState.FIRING;
        }

        /** The fake rev has finished (READY or FIRING): the "flywheels at speed" input. */
        public boolean isRevDone() {
            return state == TestState.READY || state == TestState.FIRING;
        }

        /** Seconds left while REVVING (0 or more); NaN in any other state or if the time is unusable. */
        public double revRemainingSec(double nowSec) {
            if (state != TestState.REVVING || !validRev() || !finite(nowSec) || !finite(revStartSec)) {
                return Double.NaN;
            }
            return Math.max(0.0, revSeconds - (nowSec - revStartSec));
        }

        /** False if revSeconds is NaN, infinite or negative (then READY never comes). */
        public boolean validRev() {
            return finite(revSeconds) && revSeconds >= 0.0;
        }

        private boolean revTimeDone(double nowSec) {
            return validRev() && finite(nowSec) && finite(revStartSec) && nowSec - revStartSec >= revSeconds;
        }

        private static boolean finite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }
    }

    // ── Drive ──
    private boolean driveOk = false;
    private String driveError = "";
    private double[] driveCmd = {0.0, 0.0, 0.0};

    // ── Intake path ──
    private boolean intakeOk = false, transferOk = false, gateOk = false, sensorsOk = false;
    private String intakeError = "", transferError = "", gateError = "", sensorsError = "";
    private IntakeTransferController itc;
    private IntakeTransferController.Output itcOut = null;
    private double intakePowerSent = 0.0;
    private final ShootTestLogic logic = new ShootTestLogic(FAKE_REV_SECONDS);
    private TestState state = TestState.IDLE;

    // ── Wedge ──
    private boolean wedgeOk = false;
    private String wedgeError = "";
    private WedgeState wedgeRequested = WedgeState.UNKNOWN;
    private WedgeLogic.Output wedgeOut = null;

    // ── Buttons ──
    private boolean lastTriangle, lastCircle, lastSquare, lastUp, lastDown;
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

        // Controller built like V2TeleOp's. No flywheels here: shooterReady is the FAKE rev (see intakeStep).
        IntakeTransferController.Config c = new IntakeTransferController.Config();
        c.digitalCounter = BallSensors.counterConfig();
        c.requireShooterReady = true;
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

        // 1. DRIVE first, guarded on its own: no button state or mechanism fault ever stops driving.
        driveStep();

        // 2. Button state machine (pure), then intake / transfer / gate through the one controller (guarded).
        state = logic.update(getRuntime(), e[0], e[1], e[2], gamepad1.square);
        try {
            intakeStep();
        } catch (RuntimeException ex) {
            loopError = "intake path: " + ex.getMessage();
        }

        // 3. Wedge (guarded).
        try {
            wedgeStep(e[3], e[4]);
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
        driveCmd = FieldCentricMath.robotCentricCommand(
                -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, FULL_STICK_SCALE);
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
        boolean run = state != TestState.IDLE;

        IntakeTransferController.Inputs in = new IntakeTransferController.Inputs();
        // IDLE = INTAKE with nothing held: the controller then commands the gate CLOSED.
        in.mode = logic.isShootMode() ? RobotMode.SHOOT : RobotMode.INTAKE;
        in.nowSec = getRuntime();
        try {
            if (sensorsOk) BallSensors.INSTANCE.fill(in.digital);
        } catch (RuntimeException ex) {
            sensorsOk = false;
            sensorsError = "fill failed: " + ex.getMessage();
        }
        in.gateConfigured = gateOk && Gate.INSTANCE.isConfigured();
        in.manualIntake = run;                       // latched intake, kept on through the shoot states
        in.shooterReady = logic.isRevDone();         // FAKE rev finished = "flywheels at speed"
        in.feed = state == TestState.FIRING;         // Square held once READY = the fire button
        // fireOverride is not used: the real rule (fire button AND ready) opens the gate.
        itcOut = itc.update(in);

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
            // IDLE (Circle = KILL): power 0, the calls V2TeleOp uses on stop (always allowed by the interlock).
            if (intakeOk) Intake.INSTANCE.idle();
            intakePowerSent = 0.0;
            if (transferOk) TransferMotor.INSTANCE.stop();
        }
        // Gate only from the controller output (CLOSED unless firing in SHOOT). First command after Start.
        if (gateOk) Gate.INSTANCE.apply(itcOut);
    }

    private void wedgeStep(boolean upEdge, boolean downEdge) {
        // Dpad up = DOWN (deployed), Dpad down = UP (stowed): the meanings of Intake.Wedge.
        if (upEdge && !downEdge) wedgeRequested = WedgeState.DOWN;
        else if (downEdge && !upEdge) wedgeRequested = WedgeState.UP;
        wedgeOut = Wedge.outputFor(wedgeRequested); // UNKNOWN / unset positions = nothing sent
        if (wedgeOk && Wedge.positionsSet()) Wedge.INSTANCE.command(wedgeOut);
    }

    // ── Helpers ──────────────────────────────────────────────────────────────

    /**
     * Rising edges: [0] Triangle, [1] Circle, [2] Square, [3] Dpad up, [4] Dpad down.
     * Also called in init_loop (tracking only).
     */
    private boolean[] buttonEdges() {
        boolean t = gamepad1.triangle, c = gamepad1.circle, s = gamepad1.square;
        boolean u = gamepad1.dpad_up, d = gamepad1.dpad_down;
        boolean[] e = { t && !lastTriangle, c && !lastCircle, s && !lastSquare, u && !lastUp, d && !lastDown };
        lastTriangle = t; lastCircle = c; lastSquare = s; lastUp = u; lastDown = d;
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
        telemetry.addData("State", !started ? "INIT (nothing moves)" : String.valueOf(state));
        double left = logic.revRemainingSec(getRuntime());
        telemetry.addData("Fake rev left", state == TestState.REVVING
                ? (Double.isNaN(left) ? "never (FAKE_REV_SECONDS invalid)" : String.format(Locale.US, "%.1f s", left))
                : logic.isRevDone() ? "0.0 s (READY)" : "-");
        if (!loopError.isEmpty()) telemetry.addData("Last error", loopError);

        // Drive
        if (!driveOk) telemetry.addLine("DRIVE: not configured (" + driveError + ")");
        telemetry.addData("drive(y, x, rx)", String.format(Locale.US, "%.2f, %.2f, %.2f", driveCmd[0], driveCmd[1], driveCmd[2]));

        // Intake path
        telemetry.addData("Fire condition", itcOut != null && itcOut.fireCondition);
        telemetry.addData("Controller status", itcOut == null ? "-" : String.valueOf(itcOut.status));
        if (!intakeOk) telemetry.addLine("INTAKE: not configured (" + intakeError + ")");
        else telemetry.addData("Intake power", String.format(Locale.US, "%.0f", intakePowerSent));
        if (!transferOk) {
            telemetry.addLine("TRANSFER: not configured (" + transferError + ")");
        } else {
            telemetry.addData("Transfer power", String.format(Locale.US, "%.2f (%s)",
                    TransferMotor.INSTANCE.getLastPower(), itcOut == null ? "-" : String.valueOf(itcOut.transferLevel)));
            if (!TransferMotor.isPowerSet()) telemetry.addLine(TRANSFER_FULL_NOT_SET);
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
