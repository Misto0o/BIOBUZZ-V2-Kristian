package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic;
import org.firstinspires.ftc.teamcode.robot.Intake.Wedge;

import java.util.Locale;

/**
 * TUNING ONLY. V2 flower wedge tuning (Stage H). Compiles; NOT verified on hardware. Uses FTC Dashboard.
 *
 * The two servos are treated as LINKED (one part): both always move TOGETHER (mirrored by
 * Wedge.LEFT_DIRECTION / RIGHT_DIRECTION), each with a small trim. If the mech team says they are
 * independent, this OpMode should change to move each servo on its own (see tuning/README.md).
 *
 * Safety: never force the mechanism past its stop. A servo held against a stop stalls (R502).
 * - Sends NOTHING in init (G403), and nothing after Start until startPos is typed on Dashboard
 *   (a positional servo jumps to its first command). Set startPos to the servo's PHYSICAL position.
 * - One STEP per press (no auto-repeat). Run the first test with the linkage free or one horn off.
 * - The Driver Station STOP is the real stop.
 *
 * Controls (gamepad 1, after Start):
 *   Dpad up / down     both servos + / - STEP
 *   RB / LB            left trim + / - STEP (|trim| <= MAX_TRIM)
 *   Dpad right / left  right trim + / - STEP
 *   Triangle           record current positions as UP
 *   Cross              record current positions as DOWN
 *   Options            re-read startPos (base = startPos, trims 0)
 */
@Config
@TeleOp(name = "Tune: V2 Wedge", group = "Tuning")
public class V2WedgeTuning extends OpMode {

    /** Logical position (0-1) the servos are PHYSICALLY at now. NaN = send nothing. */
    public static double startPos = Double.NaN;
    /** Step per press. UI choice (slow), not a robot measurement. */
    public static double STEP = 0.01;
    /** Largest per-servo trim either way. UI choice, not a robot measurement. */
    public static double MAX_TRIM = 0.05;

    private boolean wedgeOk = false;
    private String wedgeError = "";
    private boolean started = false;

    private double base = Double.NaN;
    private double trimLeft = 0.0, trimRight = 0.0;
    private double leftUp = Double.NaN, leftDown = Double.NaN, rightUp = Double.NaN, rightDown = Double.NaN;
    private String status = "";

    private boolean lDu, lDd, lDl, lDr, lLb, lRb, lTri, lCross, lOptions;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        try {
            Wedge.INSTANCE.init(hardwareMap); // no position sent (G403)
            wedgeOk = true;
        } catch (RuntimeException e) {
            wedgeOk = false;
            wedgeError = String.valueOf(e.getMessage());
        }
    }

    @Override
    public void init_loop() {
        readEdges(); // track buttons so a press held through Start does nothing
        show();
    }

    @Override
    public void start() {
        started = true;
        status = "Type startPos on Dashboard (the servos' physical position)";
    }

    @Override
    public void loop() {
        boolean[] e = readEdges();
        boolean du = e[0], dd = e[1], dl = e[2], dr = e[3], lb = e[4], rb = e[5], tri = e[6], cross = e[7], opt = e[8];

        if (wedgeOk) {
            if (Double.isNaN(base) || opt) {
                if (WedgeLogic.validPosition(startPos)) {
                    base = startPos;
                    trimLeft = 0.0;
                    trimRight = 0.0;
                    status = "Base set from startPos";
                } else if (opt) {
                    status = "startPos unset or outside 0-1: nothing sent";
                }
            }
            if (!Double.isNaN(base)) {
                base = WedgeLogic.step(base, STEP, (du ? 1 : 0) - (dd ? 1 : 0));
                trimLeft = WedgeLogic.stepTrim(trimLeft, STEP, (rb ? 1 : 0) - (lb ? 1 : 0), MAX_TRIM);
                trimRight = WedgeLogic.stepTrim(trimRight, STEP, (dr ? 1 : 0) - (dl ? 1 : 0), MAX_TRIM);
                double l = WedgeLogic.trimmed(base, trimLeft);
                double r = WedgeLogic.trimmed(base, trimRight);
                Wedge.INSTANCE.setPositions(l, r);
                if (tri) {
                    leftUp = l;
                    rightUp = r;
                    status = "UP recorded";
                }
                if (cross) {
                    leftDown = l;
                    rightDown = r;
                    status = "DOWN recorded";
                }
            }
        }
        show();
    }

    private boolean[] readEdges() {
        boolean du = gamepad1.dpad_up, dd = gamepad1.dpad_down, dl = gamepad1.dpad_left, dr = gamepad1.dpad_right;
        boolean lb = gamepad1.left_bumper, rb = gamepad1.right_bumper, tri = gamepad1.triangle;
        boolean cross = gamepad1.cross, opt = gamepad1.options;
        boolean[] e = {
                du && !lDu, dd && !lDd, dl && !lDl, dr && !lDr,
                lb && !lLb, rb && !lRb, tri && !lTri, cross && !lCross, opt && !lOptions };
        lDu = du; lDd = dd; lDl = dl; lDr = dr; lLb = lb; lRb = rb; lTri = tri; lCross = cross; lOptions = opt;
        return e;
    }

    private static String pos(double v) {
        return Double.isNaN(v) ? "unset" : String.format(Locale.US, "%.3f", v);
    }

    private void show() {
        telemetry.addLine("══ V2 WEDGE TUNING (TUNING ONLY) ══");
        telemetry.addLine("WARNING: never force the wedge past its stop (servo stall, R502). Small steps.");
        telemetry.addLine("First test: linkage free or one horn off. Driver Station STOP = real stop.");
        if (!wedgeOk) {
            telemetry.addData("WEDGE", "not configured (" + wedgeError + ")");
            telemetry.update();
            return;
        }
        telemetry.addData("Mode", started ? "RUNNING" : "INIT (nothing sent)");
        telemetry.addData("Status", status);
        telemetry.addData("startPos (Dashboard)", pos(startPos));
        telemetry.addData("STEP / MAX_TRIM", String.format(Locale.US, "%.3f / %.3f", STEP, MAX_TRIM));
        telemetry.addData("Base", pos(base));
        telemetry.addData("Trim left / right", String.format(Locale.US, "%+.3f / %+.3f", trimLeft, trimRight));
        telemetry.addData("Sent left / right", pos(Wedge.INSTANCE.getLastLeft()) + " / " + pos(Wedge.INSTANCE.getLastRight()));
        telemetry.addLine("Dpad ↑/↓ both ± STEP | RB/LB left trim | Dpad →/← right trim");
        telemetry.addLine("△ record UP | ✕ record DOWN | Options re-read startPos");
        telemetry.addLine("── Lines to paste ──");
        for (String line : WedgeLogic.pasteLines(leftUp, leftDown, rightUp, rightDown)) telemetry.addLine(line);
        telemetry.update();
    }
}
