package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Locale;

/**
 * QUICK THROWAWAY TEST: moves the two flower bar servos so you can see them work.
 * No Dashboard, no other robot classes. Delete this file when the bars are tuned.
 *
 * Config names (Servo Hub, type "Servo"): wedgeLeft (port 2), wedgeRight (port 1).
 *
 * Nothing is sent in INIT. After Start, NOTHING moves until you press SQUARE, which
 * sends the servos to their start positions (a servo jumps to its first command, so pick the start positions
 * close to where the bars physically are, and keep a hand ready).
 *
 * Controls (gamepad 1):
 *   SQUARE          send both servos to their start positions (first command)
 *   DPAD UP/DOWN    LEFT servo  + / - one step
 *   TRIANGLE/CROSS  RIGHT servo + / - one step (DPAD RIGHT/LEFT also works)
 *   CIRCLE          cycle step size: tiny (0.002) / small (0.01) / big (0.05)
 * Driver Station STOP is the real stop. Never push a servo into its stop.
 */
@TeleOp(name = "Test: Wedge Servos (quick)", group = "Tuning")
public class QuickWedgeServoTest extends OpMode {

    /** First positions sent when you press SQUARE. Change them before running if needed.
     *  The right servo faces the other way, so it may need 1.0 here instead of 0.0. */
    private static final double START_POS_LEFT = 0.0;
    private static final double START_POS_RIGHT = 0.0;
    /** Step sizes. CIRCLE cycles tiny, small, big. */
    private static final double[] STEPS = {0.002, 0.01, 0.05};

    private Servo left;
    private Servo right;
    private String error = "";

    private boolean armed = false;
    private int stepIndex = 1;
    private double leftPos = Double.NaN;
    private double rightPos = Double.NaN;

    private boolean lUp, lDown, lTri, lCross, lCircle, lSquare, lDl, lDr;

    @Override
    public void init() {
        try {
            left = hardwareMap.get(Servo.class, "wedgeLeft");
        } catch (RuntimeException e) {
            left = null;
            error += "wedgeLeft missing from config. ";
        }
        try {
            right = hardwareMap.get(Servo.class, "wedgeRight");
        } catch (RuntimeException e) {
            right = null;
            error += "wedgeRight missing from config. ";
        }
        // Nothing is sent to the servos in INIT.
    }

    @Override
    public void init_loop() {
        // Track buttons so a press held through Start does nothing.
        edge(gamepad1.dpad_up, 0);
        edge(gamepad1.dpad_down, 1);
        edge(gamepad1.triangle, 2);
        edge(gamepad1.cross, 3);
        edge(gamepad1.circle, 4);
        edge(gamepad1.square, 5);
        edge(gamepad1.dpad_left, 6);
        edge(gamepad1.dpad_right, 7);
        show();
    }

    @Override
    public void loop() {
        boolean up = edge(gamepad1.dpad_up, 0);
        boolean down = edge(gamepad1.dpad_down, 1);
        boolean tri = edge(gamepad1.triangle, 2);
        boolean cross = edge(gamepad1.cross, 3);
        boolean circle = edge(gamepad1.circle, 4);
        boolean square = edge(gamepad1.square, 5);
        boolean dl = edge(gamepad1.dpad_left, 6);
        boolean dr = edge(gamepad1.dpad_right, 7);

        if (circle) stepIndex = (stepIndex + 1) % STEPS.length;
        double step = STEPS[stepIndex];

        if (square) {
            armed = true;
            leftPos = START_POS_LEFT;
            rightPos = START_POS_RIGHT;
            send();
        }

        if (armed) {
            boolean changed = false;
            if (up) { leftPos = clamp(leftPos + step); changed = true; }
            if (down) { leftPos = clamp(leftPos - step); changed = true; }
            if (tri || dr) { rightPos = clamp(rightPos + step); changed = true; }
            if (cross || dl) { rightPos = clamp(rightPos - step); changed = true; }
            if (changed) send();
        }
        show();
    }

    private void send() {
        if (left != null) left.setPosition(leftPos);
        if (right != null) right.setPosition(rightPos);
    }

    private static double clamp(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }

    /** True once on the loop where the button goes from released to pressed. */
    private boolean edge(boolean now, int which) {
        boolean prev;
        switch (which) {
            case 0: prev = lUp; lUp = now; break;
            case 1: prev = lDown; lDown = now; break;
            case 2: prev = lTri; lTri = now; break;
            case 3: prev = lCross; lCross = now; break;
            case 4: prev = lCircle; lCircle = now; break;
            case 6: prev = lDl; lDl = now; break;
            case 7: prev = lDr; lDr = now; break;
            default: prev = lSquare; lSquare = now; break;
        }
        return now && !prev;
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "not sent" : String.format(Locale.US, "%.3f", v);
    }

    private void show() {
        telemetry.addLine("== QUICK WEDGE SERVO TEST ==");
        telemetry.addLine("Never push a servo into its stop. Driver Station STOP = real stop.");
        if (!error.isEmpty()) telemetry.addData("CONFIG PROBLEM", error);
        telemetry.addData("State", armed ? "ARMED (servos moving)" : "Press SQUARE to send the start positions (nothing moves yet)");
        telemetry.addData("START left / right", fmt(START_POS_LEFT) + " / " + fmt(START_POS_RIGHT));
        telemetry.addData("Step size (Circle cycles)", String.format(Locale.US, "%.3f", STEPS[stepIndex]));
        telemetry.addData("LEFT  wedgeLeft  (port 2)", fmt(leftPos));
        telemetry.addData("RIGHT wedgeRight (port 1)", fmt(rightPos));
        telemetry.addLine("LEFT: Dpad up/down +/-   |   RIGHT: Triangle/Cross or Dpad right/left +/-");
        telemetry.addLine("Circle = step size (tiny/small/big)   |   Square = send start positions");
        telemetry.update();
    }
}