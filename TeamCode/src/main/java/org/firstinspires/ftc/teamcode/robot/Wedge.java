package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.WedgeLogic;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.WedgeLogic.WedgeState;

/**
 * V2 flower wedge (Stage H): 2 servos facing each other, driven in opposite directions
 * (mirrored with DIRECTIONS), 2 positions (UP, DOWN). Compiles; NOT verified on hardware.
 *
 * - init() sends NO position (G403). It throws if either servo is missing; callers wrap it in
 *   try/catch. Both servos or neither: one side alone could twist or stall the mechanism.
 * - All positions are NaN until tuned ("Tune: V2 Wedge"), so nothing is ever sent yet.
 * - No feedback: the state is assumed from the last command (see Utils/IntakeLogic.WedgeLogic).
 * - TREATED AS LINKED (both servos move one part) until the mech team says otherwise.
 */
public final class Wedge {

    // ── Hardware config (ALL UNVERIFIED placeholders; must match the V2 robot config) ──
    public static final String LEFT_NAME = "wedgeLeft";
    public static final String RIGHT_NAME = "wedgeRight";
    /** Mirrored: the servos face each other, so one is REVERSE. UNVERIFIED. */
    public static final Servo.Direction LEFT_DIRECTION = Servo.Direction.FORWARD;
    public static final Servo.Direction RIGHT_DIRECTION = Servo.Direction.REVERSE;

    // ── Logical positions 0-1, after DIRECTION (UNVERIFIED; NaN = unset = send nothing) ──
    public static final double LEFT_UP = Double.NaN;
    public static final double LEFT_DOWN = Double.NaN;
    public static final double RIGHT_UP = Double.NaN;
    public static final double RIGHT_DOWN = Double.NaN;

    /**
     * State the first toggle after Start goes to: DOWN = deployed. UNVERIFIED: assumes the wedge
     * starts the match raised (UP) to fit the starting size limit (R102).
     */
    public static final WedgeState FIRST_PRESS_STATE = WedgeState.DOWN;

    public static final Wedge INSTANCE = new Wedge();
    private Wedge() {}

    private Servo left, right;
    private double lastLeft = Double.NaN, lastRight = Double.NaN;

    /** Gets both servos and sets their directions (configuration only). Sends NO position. Throws if one is missing. */
    public void init(HardwareMap hardwareMap) {
        left = null;
        right = null;
        lastLeft = Double.NaN;
        lastRight = Double.NaN;
        Servo l = hardwareMap.get(Servo.class, LEFT_NAME);
        Servo r = hardwareMap.get(Servo.class, RIGHT_NAME);
        l.setDirection(LEFT_DIRECTION);
        r.setDirection(RIGHT_DIRECTION);
        left = l;
        right = r;
    }

    /** True if both servos were found. */
    public boolean isPresent() { return left != null && right != null; }

    /** True if both servos were found and all four positions are valid. */
    public boolean isConfigured() {
        return isPresent() && positionsSet();
    }

    /** Pure: all four position constants valid (0-1). */
    public static boolean positionsSet() {
        return WedgeLogic.outputFor(WedgeState.UP, LEFT_UP, LEFT_DOWN, RIGHT_UP, RIGHT_DOWN).shouldSend()
                && WedgeLogic.outputFor(WedgeState.DOWN, LEFT_UP, LEFT_DOWN, RIGHT_UP, RIGHT_DOWN).shouldSend();
    }

    /** Pure: the output for a state using the constants above. */
    public static WedgeLogic.Output outputFor(WedgeState state) {
        return WedgeLogic.outputFor(state, LEFT_UP, LEFT_DOWN, RIGHT_UP, RIGHT_DOWN);
    }

    /** Sends the output's positions if its status is OK. Sends nothing otherwise. */
    public void command(WedgeLogic.Output out) {
        if (out == null || !out.shouldSend()) return;
        setPositions(out.leftPos, out.rightPos);
    }

    /**
     * Sends both positions (logical, 0-1) only when they change. Sends nothing if a servo is
     * missing or either position is invalid. Also used by tuning/V2WedgeTuning.
     */
    public void setPositions(double leftPos, double rightPos) {
        if (!isPresent() || !WedgeLogic.validPosition(leftPos) || !WedgeLogic.validPosition(rightPos)) return;
        if (leftPos == lastLeft && rightPos == lastRight) return;
        left.setPosition(leftPos);
        right.setPosition(rightPos);
        lastLeft = leftPos;
        lastRight = rightPos;
    }

    /** Last position sent to the left / right servo, NaN if none yet. */
    public double getLastLeft() { return lastLeft; }
    public double getLastRight() { return lastRight; }
}
