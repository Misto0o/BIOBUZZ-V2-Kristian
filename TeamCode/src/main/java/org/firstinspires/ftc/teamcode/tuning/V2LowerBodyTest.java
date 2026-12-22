// ════════════════════════════════════════════════════════════════════════
// LOWER BODY TEST: drive, plus every lower mechanism by hand.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Utils.Automation.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.Utils.BrushlandColorSensor;
import org.firstinspires.ftc.teamcode.Utils.DistanceSensor;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge.WedgeLogic;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge.WedgeLogic.WedgeToggle;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Transfer;

import java.util.Locale;

/**
 * TUNING ONLY. Motors run only while a button is held; nothing moves before a press.
 * The transfer is limited to Transfer.MANUAL_CAP unless the gate is open, so it can't push balls into a closed gate.
 * "Open" needs Triangle AND a known position: Gate.OPEN_POS, or one you checked by eye (Options).
 */
@TeleOp(name = "Tune: V2 Lower Body", group = "Tuning")
public class V2LowerBodyTest extends OpMode {
    public static final String[] BUTTONS = {
            "Sticks = drive",
            "Hold RB = intake forward   Hold LB = intake reverse",
            "Hold Right trigger = transfer forward   Hold Left trigger = transfer reverse",
            "Dpad left / right = transfer power - / +",
            "Triangle = gate OPEN   Cross = gate CLOSED   Dpad up / down = gate open position + / -",
            "Options = I can SEE the gate is open (removes the transfer limit)",
            "Square = LEFT wedge servo down / up   Circle = RIGHT wedge servo down / up",
    };

    private static final double TRIGGER_PRESSED = 0.3;
    private static final double GATE_STEP = 0.01;
    private static final double POWER_STEP = 0.05;

    private boolean driveOk, intakeOk, transferOk, gateOk, wedgeOk;
    private String driveError = "", intakeError = "", transferError = "", gateError = "", wedgeError = "";
    private boolean started = false;

    /** Starts closed while OPEN_POS is unset, then step it up. */
    private double gateOpenPos = Double.isNaN(Gate.OPEN_POS) ? Gate.CLOSED_POS : Gate.OPEN_POS;
    private boolean openConfirmed = false;
    private double transferPower = Transfer.MANUAL_CAP;
    private double intakeSent = 0.0;
    private final WedgeToggle leftWedge = new WedgeToggle(FlowerWedge.FIRST_PRESS_STATE);
    private final WedgeToggle rightWedge = new WedgeToggle(FlowerWedge.FIRST_PRESS_STATE);
    private boolean lTriangle, lCross, lOptions, lUp, lDown, lLeft, lRight;

    @Override
    public void init() {
        try {
            Drivetrain.getInstance().init(hardwareMap);
            driveOk = true;
        } catch (RuntimeException e) {
            driveError = String.valueOf(e.getMessage());
        }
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
        try {
            FlowerWedge.INSTANCE.init(hardwareMap);
            wedgeOk = true;
        } catch (RuntimeException e) {
            wedgeError = String.valueOf(e.getMessage());
        }
        DistanceSensor.INSTANCE.init(hardwareMap);
        BrushlandColorSensor.INSTANCE.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        // Only tracked here, so a press held through Start does nothing.
        edges();
        leftWedge.update(gamepad1.square, false);
        rightWedge.update(gamepad1.circle, false);
        readSensors();
        show();
    }

    @Override
    public void start() {
        started = true;
    }

    @Override
    public void loop() {
        if (driveOk) Drivetrain.getInstance().drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        boolean[] e = edges();
        gateStep(e[0], e[1], e[2], e[3], e[4]);
        intakeStep();
        transferStep(e[5], e[6]);
        wedgeStep();
        readSensors();
        show();
    }

    private void gateStep(boolean open, boolean close, boolean confirm, boolean up, boolean down) {
        if (up != down) {
            gateOpenPos = WedgeLogic.step(gateOpenPos, GATE_STEP, up ? 1 : -1);
            openConfirmed = false;
        }
        if (!gateOk) return;
        if (close) {
            openConfirmed = false;
            Gate.INSTANCE.manual(GateCommand.CLOSED, gateOpenPos);
        } else if (open || Gate.INSTANCE.getLastCommand() == GateCommand.OPEN) {
            Gate.INSTANCE.manual(GateCommand.OPEN, gateOpenPos);
        }
        if (confirm && Gate.INSTANCE.getLastCommand() == GateCommand.OPEN) openConfirmed = true;
    }

    /** OPEN only at a position known to be open. */
    private GateCommand gateForTransfer() {
        boolean known = openConfirmed || gateOpenPos == Gate.OPEN_POS; // false while OPEN_POS is NaN
        return gateOk && Gate.INSTANCE.getLastCommand() == GateCommand.OPEN && known
                ? GateCommand.OPEN : GateCommand.CLOSED;
    }

    private void intakeStep() {
        boolean fwd = gamepad1.right_bumper, rev = gamepad1.left_bumper;
        intakeSent = !intakeOk || fwd == rev ? 0.0 : fwd ? 1.0 : -1.0;
        if (!intakeOk) return;
        if (intakeSent > 0) Intake.INSTANCE.on();
        else if (intakeSent < 0) Intake.INSTANCE.reverse();
        else Intake.INSTANCE.idle();
    }

    private void transferStep(boolean less, boolean more) {
        if (less != more) transferPower = WedgeLogic.step(transferPower, POWER_STEP, more ? 1 : -1);
        if (!transferOk) return;
        boolean fwd = gamepad1.right_trigger > TRIGGER_PRESSED, rev = gamepad1.left_trigger > TRIGGER_PRESSED;
        if (fwd == rev) Transfer.INSTANCE.stop();
        else Transfer.INSTANCE.manual(fwd ? transferPower : -transferPower, gateForTransfer());
    }

    private void wedgeStep() {
        leftWedge.update(gamepad1.square, true);
        rightWedge.update(gamepad1.circle, true);
        if (!wedgeOk) return;
        FlowerWedge.INSTANCE.commandOne(true, leftWedge.getState());
        FlowerWedge.INSTANCE.commandOne(false, rightWedge.getState());
    }

    @Override
    public void stop() {
        if (driveOk) Drivetrain.getInstance().drive(0, 0, 0);
        if (intakeOk) Intake.INSTANCE.idle();
        if (transferOk) Transfer.INSTANCE.stop();
    }

    /** Triangle, Cross, Options, Dpad up, Dpad down, Dpad left, Dpad right. */
    private boolean[] edges() {
        boolean t = gamepad1.triangle, c = gamepad1.cross, o = gamepad1.options;
        boolean u = gamepad1.dpad_up, d = gamepad1.dpad_down, l = gamepad1.dpad_left, r = gamepad1.dpad_right;
        boolean[] e = { t && !lTriangle, c && !lCross, o && !lOptions, u && !lUp, d && !lDown, l && !lLeft, r && !lRight };
        lTriangle = t; lCross = c; lOptions = o; lUp = u; lDown = d; lLeft = l; lRight = r;
        return e;
    }

    private void readSensors() {
        DistanceSensor.INSTANCE.update();
        BrushlandColorSensor.INSTANCE.update();
    }

    private static String num(double v) {
        return Double.isNaN(v) ? "nothing sent yet" : String.format(Locale.US, "%.3f", v);
    }

    private void show() {
        telemetry.addLine("== V2 LOWER BODY TEST (TUNING ONLY) ==" + (started ? "" : "  INIT: nothing moves"));
        for (String b : BUTTONS) telemetry.addLine(b);
        if (!driveOk) telemetry.addLine("DRIVE: not configured (" + driveError + ")");
        telemetry.addData("Intake", intakeOk ? num(intakeSent) : "not configured (" + intakeError + ")");
        boolean limited = gateForTransfer() != GateCommand.OPEN;
        telemetry.addData("Transfer", transferOk ? String.format(Locale.US, "sent %.2f, set %.2f, %s",
                Transfer.INSTANCE.getLastPower(), transferPower, limited
                        ? "LIMITED to " + Transfer.MANUAL_CAP + " (gate not open)" : "no limit (gate open)")
                : "not configured (" + transferError + ")");
        telemetry.addData("Gate OPEN position", String.format(Locale.US, "%.3f  -> paste: OPEN_POS = %.3f;", gateOpenPos, gateOpenPos));
        telemetry.addData("Gate", !gateOk ? "not configured (" + gateError + ")"
                : (Gate.INSTANCE.getLastCommand() == null ? "no command" : Gate.INSTANCE.getLastCommand())
                + ", sent " + num(Gate.INSTANCE.getLastPosition()));
        if (gateOk && Gate.INSTANCE.getLastCommand() == GateCommand.OPEN && limited) {
            telemetry.addLine("Gate really open? Press Options to remove the transfer limit.");
        }
        telemetry.addData("Wedge left / right", !wedgeOk ? "not configured (" + wedgeError + ")"
                : leftWedge.getState() + " " + num(FlowerWedge.INSTANCE.getLastLeft()) + " / "
                + rightWedge.getState() + " " + num(FlowerWedge.INSTANCE.getLastRight()));
        telemetry.addLine("If one part joins both wedge servos, do not leave them in different positions.");
        telemetry.addData("Entry beam", DistanceSensor.INSTANCE.describe());
        telemetry.addData("Exit sensors (- = not fitted)", BrushlandColorSensor.INSTANCE.describe());
        telemetry.update();
    }
}
