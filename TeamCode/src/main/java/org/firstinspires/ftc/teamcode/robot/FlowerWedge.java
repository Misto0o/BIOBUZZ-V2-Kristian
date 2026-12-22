// ════════════════════════════════════════════════════════════════════════
// FLOWER WEDGE: two mirrored servos, UP (stowed) or DOWN (deployed).
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.FlowerWedge.WedgeLogic.WedgeState;

/** Needs both servos: one side alone could twist it. init() sends no position (G403). */
public final class FlowerWedge {
    // ════════════════════════════════════════════════════════════════════════
    // SECTION: PURE LOGIC, NO HARDWARE
    // No SDK hardware types here (checked by MatchRuleSourceTest).
    // ════════════════════════════════════════════════════════════════════════

    /** No feedback: the state is assumed from the last command, and UNKNOWN until the first one. */
    public static final class WedgeLogic {
        private WedgeLogic() {}

        public enum WedgeState { UP, DOWN, UNKNOWN }

        /** The first press after Start goes to firstPressState; later presses flip it. */
        public static final class WedgeToggle {
            private final WedgeState firstPressState;
            private WedgeState state = WedgeState.UNKNOWN;
            private boolean last = false;

            public WedgeToggle(WedgeState firstPressState) {
                if (firstPressState == null || firstPressState == WedgeState.UNKNOWN) {
                    throw new IllegalArgumentException("firstPressState must be UP or DOWN");
                }
                this.firstPressState = firstPressState;
            }

            /** Also call in init_loop with started = false, so a press held through Start does not count. */
            public WedgeState update(boolean pressed, boolean started) {
                boolean edge = pressed && !last;
                last = pressed;
                if (started && edge) {
                    if (state == WedgeState.UNKNOWN) state = firstPressState;
                    else state = (state == WedgeState.UP) ? WedgeState.DOWN : WedgeState.UP;
                }
                return state;
            }

            public WedgeState getState() { return state; }
        }

        public enum Status {
            NO_COMMAND_YET,
            POSITIONS_UNSET,
            POSITIONS_INVALID,
            OK
        }

        /** Both positions, or NaN for both; never just one side. */
        public static final class Output {
            public final WedgeState state;
            public final Status status;
            public final double leftPos;
            public final double rightPos;

            Output(WedgeState state, Status status, double leftPos, double rightPos) {
                this.state = state;
                this.status = status;
                this.leftPos = leftPos;
                this.rightPos = rightPos;
            }

            public boolean shouldSend() { return status == Status.OK; }
        }

        public static Output outputFor(WedgeState state, double leftUp, double leftDown,
                                       double rightUp, double rightDown) {
            if (state == null) throw new IllegalArgumentException("state must not be null");
            if (state == WedgeState.UNKNOWN) {
                return new Output(state, Status.NO_COMMAND_YET, Double.NaN, Double.NaN);
            }
            double l = (state == WedgeState.UP) ? leftUp : leftDown;
            double r = (state == WedgeState.UP) ? rightUp : rightDown;
            if (Double.isNaN(l) || Double.isNaN(r)) {
                return new Output(state, Status.POSITIONS_UNSET, Double.NaN, Double.NaN);
            }
            if (!validPosition(l) || !validPosition(r)) {
                return new Output(state, Status.POSITIONS_INVALID, Double.NaN, Double.NaN);
            }
            return new Output(state, Status.OK, l, r);
        }

        public static boolean validPosition(double p) {
            return !Double.isNaN(p) && !Double.isInfinite(p) && p >= 0.0 && p <= 1.0;
        }

        /** One step, clamped to 0-1. */
        public static double step(double pos, double step, int dir) {
            if (Double.isNaN(pos) || Double.isInfinite(pos)) return Double.NaN;
            if (Double.isNaN(step) || Double.isInfinite(step) || step <= 0 || dir == 0) return pos;
            double v = pos + Math.signum(dir) * step;
            v = Math.round(v * 1e9) / 1e9; // drop floating-point noise
            return Math.max(0.0, Math.min(1.0, v));
        }

    }

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: HARDWARE
    // ════════════════════════════════════════════════════════════════════════

    // Names and directions UNVERIFIED.
    public static final String LEFT_NAME = "wedgeLeft";
    public static final String RIGHT_NAME = "wedgeRight";
    /** The servos face each other, so one is REVERSE. */
    public static final Servo.Direction LEFT_DIRECTION = Servo.Direction.FORWARD;
    public static final Servo.Direction RIGHT_DIRECTION = Servo.Direction.REVERSE;

    // MEASURED 12/20 as raw values: left UP 0.200 / DOWN 0.700, right UP 0.600 / DOWN 0.100.
    // The right servo is REVERSE, so its value here is 1 - raw. Measure again after a servo or horn change.
    public static final double LEFT_UP = 0.200;
    public static final double LEFT_DOWN = 0.700;
    public static final double RIGHT_UP = 0.400;
    public static final double RIGHT_DOWN = 0.900;

    /** The match starts UP, inside the starting size (R102). */
    public static final WedgeState FIRST_PRESS_STATE = WedgeState.DOWN;

    public static final FlowerWedge INSTANCE = new FlowerWedge();
    private FlowerWedge() {}

    private Servo left, right;
    private double lastLeft = Double.NaN, lastRight = Double.NaN;

    /** Sends no position. Throws if a servo is missing. */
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

    public boolean isPresent() { return left != null && right != null; }

    public boolean isConfigured() {
        return isPresent() && positionsSet();
    }

    public static boolean positionsSet() {
        return WedgeLogic.outputFor(WedgeState.UP, LEFT_UP, LEFT_DOWN, RIGHT_UP, RIGHT_DOWN).shouldSend()
                && WedgeLogic.outputFor(WedgeState.DOWN, LEFT_UP, LEFT_DOWN, RIGHT_UP, RIGHT_DOWN).shouldSend();
    }

    public static WedgeLogic.Output outputFor(WedgeState state) {
        return WedgeLogic.outputFor(state, LEFT_UP, LEFT_DOWN, RIGHT_UP, RIGHT_DOWN);
    }

    public void command(WedgeLogic.Output out) {
        if (out == null || !out.shouldSend()) return;
        setPositions(out.leftPos, out.rightPos);
    }

    /** Sends only on a change, and only if both are valid. */
    public void setPositions(double leftPos, double rightPos) {
        if (!isPresent() || !WedgeLogic.validPosition(leftPos) || !WedgeLogic.validPosition(rightPos)) return;
        if (leftPos == lastLeft && rightPos == lastRight) return;
        left.setPosition(leftPos);
        right.setPosition(rightPos);
        lastLeft = leftPos;
        lastRight = rightPos;
    }

    /** TUNING ONLY: moves one side. */
    public void commandOne(boolean leftSide, WedgeState state) {
        WedgeLogic.Output out = outputFor(state);
        if (!isPresent() || !out.shouldSend()) return;
        if (leftSide) {
            if (out.leftPos == lastLeft) return;
            left.setPosition(out.leftPos);
            lastLeft = out.leftPos;
        } else {
            if (out.rightPos == lastRight) return;
            right.setPosition(out.rightPos);
            lastRight = out.rightPos;
        }
    }

    public double getLastLeft() { return lastLeft; }
    public double getLastRight() { return lastRight; }
}
