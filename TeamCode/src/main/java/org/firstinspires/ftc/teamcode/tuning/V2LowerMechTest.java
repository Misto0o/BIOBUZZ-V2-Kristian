package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.ProtectedNames;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic.WedgeState;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.TransferMotor;
import org.firstinspires.ftc.teamcode.robot.Intake.Wedge;

import java.util.Locale;

/**
 * TUNING ONLY. DELETABLE: a quick hand test, nothing else depends on it; delete it once the lower
 * mechanisms are tuned. "Tune: V2 Lower Mechanisms": intake motor, transfer motor and the two
 * flower-wedge servos ONLY. Compiles; source-text tested; NOT verified on the robot. Plain Driver
 * Station telemetry, no FTC Dashboard. Not wired into V2TeleOp.
 *
 * Gets the devices by their existing names (ProtectedNames.INTAKE, TransferMotor.NAME,
 * Wedge.LEFT_NAME / RIGHT_NAME), bypassing the wrappers so the power can be capped. Wiring copied:
 * intake = RUN_WITHOUT_ENCODER, no direction (as robot/Intake); transfer = TransferMotor.DIRECTION +
 * RUN_WITHOUT_ENCODER; wedge = Wedge.LEFT_DIRECTION / RIGHT_DIRECTION. Each device is optional: a
 * missing one is skipped with a telemetry line.
 *
 * Gamepad 1 (after Start):
 *   Hold RB = intake forward, hold LB = intake reverse   (release = stop, both = stop)
 *   Hold RT = transfer forward, hold LT = transfer reverse
 *   Dpad up / down = both wedge servos +/- SERVO_STEP (one step per press)
 *   Dpad left / right = wedge to the SAVED UP / DOWN positions (Intake.Wedge, checked by WedgeLogic),
 *                       only if they are saved (not NaN); otherwise nothing is sent.
 *
 * G403: init and init_loop send no motor power and no servo position. Wedge stepping starts from
 * LEFT_START_POS / RIGHT_START_POS (= where the servo physically is, typed in by hand; NaN = that
 * servo stays locked) or from a saved position after Dpad left / right.
 */
@TeleOp(name = "Tune: V2 Lower Mechanisms", group = "Tuning")
public class V2LowerMechTest extends OpMode {

    /** Motor power cap 0-1 for this test. UNVERIFIED placeholder: a low UI choice, not a measured value. */
    public static final double POWER_CAP = 0.3;
    /** Trigger press threshold, 0-1. UI choice. */
    public static final double TRIGGER_THRESHOLD = 0.5;
    /** Wedge step per press, logical servo position. UI choice (small), not a robot value. */
    public static final double SERVO_STEP = 0.01;
    /**
     * Logical position (0-1) each wedge servo is PHYSICALLY at before the first step. UNVERIFIED,
     * NaN = unknown = that servo is not stepped (no jump to a guessed position).
     */
    public static final double LEFT_START_POS = Double.NaN;
    public static final double RIGHT_START_POS = Double.NaN;

    private DcMotor intake, transfer;
    private Servo wedgeL, wedgeR;
    private String intakeErr = "", transferErr = "", leftErr = "", rightErr = "";

    private double leftPos = Double.NaN, rightPos = Double.NaN;   // last sent, NaN = nothing sent
    private double intakePower = 0.0, transferPower = 0.0;
    private String status = "";
    private boolean lUp, lDown, lLeft, lRight;

    @Override
    public void init() {
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, ProtectedNames.INTAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);  // as robot/Intake; no power
            intake = m;
        } catch (RuntimeException e) {
            intakeErr = String.valueOf(e.getMessage());
        }
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, TransferMotor.NAME);
            m.setDirection(TransferMotor.DIRECTION);         // as TransferMotor.init; no power
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transfer = m;
        } catch (RuntimeException e) {
            transferErr = String.valueOf(e.getMessage());
        }
        try {
            Servo s = hardwareMap.get(Servo.class, Wedge.LEFT_NAME);
            s.setDirection(Wedge.LEFT_DIRECTION);            // configuration only; no position
            wedgeL = s;
        } catch (RuntimeException e) {
            leftErr = String.valueOf(e.getMessage());
        }
        try {
            Servo s = hardwareMap.get(Servo.class, Wedge.RIGHT_NAME);
            s.setDirection(Wedge.RIGHT_DIRECTION);
            wedgeR = s;
        } catch (RuntimeException e) {
            rightErr = String.valueOf(e.getMessage());
        }
        show(false);
    }

    @Override
    public void init_loop() {
        // G403: nothing is commanded here. Buttons are tracked so a press held through Start does not count.
        edges();
        show(false);
    }

    @Override
    public void loop() {
        boolean[] e = edges();

        // ── Motors: hold to run, release = stop ──
        int intakeDir = dir(gamepad1.right_bumper, gamepad1.left_bumper);
        int transferDir = dir(gamepad1.right_trigger > TRIGGER_THRESHOLD, gamepad1.left_trigger > TRIGGER_THRESHOLD);
        double cap = capOk() ? POWER_CAP : 0.0;
        intakePower = intake == null ? 0.0 : intakeDir * cap;
        transferPower = transfer == null ? 0.0 : transferDir * cap;
        if (intake != null) intake.setPower(intakePower);
        if (transfer != null) transfer.setPower(transferPower);

        // ── Wedge: saved positions (only if saved), then small steps ──
        if (e[2]) goToSaved(WedgeState.UP);
        if (e[3]) goToSaved(WedgeState.DOWN);
        int step = (e[0] ? 1 : 0) - (e[1] ? 1 : 0);
        if (step != 0) {
            leftPos = stepServo(wedgeL, leftPos, LEFT_START_POS, step);
            rightPos = stepServo(wedgeR, rightPos, RIGHT_START_POS, step);
        }
        show(true);
    }

    @Override
    public void stop() {
        if (intake != null) intake.setPower(0.0);
        if (transfer != null) transfer.setPower(0.0);
    }

    // ── Helpers ──────────────────────────────────────────────────────────────

    /** +1 forward only, -1 reverse only, 0 for neither or both. */
    private static int dir(boolean fwd, boolean rev) {
        if (fwd && !rev) return 1;
        if (rev && !fwd) return -1;
        return 0;
    }

    private static boolean capOk() {
        return !Double.isNaN(POWER_CAP) && !Double.isInfinite(POWER_CAP) && POWER_CAP >= 0.0 && POWER_CAP <= 1.0;
    }

    /** One step from the last sent position, or from the start position; a NaN start = no command. */
    private double stepServo(Servo s, double last, double start, int step) {
        if (s == null) return last;
        double base = !Double.isNaN(last) ? last : (WedgeLogic.validPosition(start) ? start : Double.NaN);
        if (Double.isNaN(base)) {
            status = "Wedge locked: set LEFT_START_POS / RIGHT_START_POS (= physical position) or use a saved position";
            return last;
        }
        double next = WedgeLogic.step(base, SERVO_STEP, step);
        if (!WedgeLogic.validPosition(next)) return last;
        s.setPosition(next);
        return next;
    }

    /** Sends the saved position for the state only if Intake.Wedge has it saved (WedgeLogic says OK). */
    private void goToSaved(WedgeState state) {
        WedgeLogic.Output out = Wedge.outputFor(state);
        if (!out.shouldSend()) {
            status = "No saved " + state + " position (" + out.status + "): nothing sent";
            return;
        }
        if (wedgeL != null) {
            wedgeL.setPosition(out.leftPos);
            leftPos = out.leftPos;
        }
        if (wedgeR != null) {
            wedgeR.setPosition(out.rightPos);
            rightPos = out.rightPos;
        }
        status = "Sent saved " + state + " position";
    }

    /** Edges: [0] Dpad up, [1] Dpad down, [2] Dpad left, [3] Dpad right. */
    private boolean[] edges() {
        boolean u = gamepad1.dpad_up, d = gamepad1.dpad_down, l = gamepad1.dpad_left, r = gamepad1.dpad_right;
        boolean[] e = { u && !lUp, d && !lDown, l && !lLeft, r && !lRight };
        lUp = u; lDown = d; lLeft = l; lRight = r;
        return e;
    }

    private static String pos(double v) {
        return Double.isNaN(v) ? "nothing sent" : String.format(Locale.US, "%.3f", v);
    }

    private void show(boolean running) {
        telemetry.addLine("== V2 LOWER MECHANISMS (TUNING ONLY, DELETABLE) ==");
        telemetry.addData("State", running ? "RUNNING" : "INIT (nothing moves)");
        telemetry.addData("Power cap", capOk() ? String.valueOf(POWER_CAP) : "INVALID (motors send 0)");
        if (!status.isEmpty()) telemetry.addData("Status", status);

        if (intake == null) telemetry.addData("intake", "not configured, skipped (" + intakeErr + ")");
        else telemetry.addData("intake", String.format(Locale.US, "power %.2f  [hold RB fwd / LB rev]", intakePower));
        if (transfer == null) telemetry.addData("transfer", "not configured, skipped (" + transferErr + ")");
        else telemetry.addData("transfer", String.format(Locale.US, "power %.2f  [hold RT fwd / LT rev]", transferPower));

        if (wedgeL == null) telemetry.addData(Wedge.LEFT_NAME, "not configured, skipped (" + leftErr + ")");
        else telemetry.addData(Wedge.LEFT_NAME, pos(leftPos) + "  (start " + pos(LEFT_START_POS) + ")");
        if (wedgeR == null) telemetry.addData(Wedge.RIGHT_NAME, "not configured, skipped (" + rightErr + ")");
        else telemetry.addData(Wedge.RIGHT_NAME, pos(rightPos) + "  (start " + pos(RIGHT_START_POS) + ")");
        if ((wedgeL == null) != (wedgeR == null)) {
            telemetry.addLine("WARNING: only one wedge servo: a linked wedge can twist. Take the horn off first.");
        }
        telemetry.addLine("Dpad up/down = wedge +/- " + SERVO_STEP + "   Dpad left/right = saved UP / DOWN (if saved)");
        telemetry.addLine("Never force a servo past its stop (R502). Driver Station STOP is the real stop.");
        telemetry.update();
    }
}
