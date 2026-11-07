package org.firstinspires.ftc.teamcode.Utils;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * V2 flower wedge logic (Stage H): a toggled 2-position mechanism driven by 2 servos facing
 * each other. Pure logic, no hardware, unit-tested on a PC. NOT verified on the robot.
 *
 * No feedback: the wedge state is ASSUMED from the last command. It is UNKNOWN at the start of
 * TeleOp, and nothing is sent until the first toggle after Start.
 *
 * Positions are LOGICAL servo positions (0-1) after each servo's direction is applied (the
 * hardware wrapper mirrors one servo with REVERSE), so LEFT_x and RIGHT_x should be close.
 */
public final class WedgeLogic {

    private WedgeLogic() {}

    public enum WedgeState { UP, DOWN, UNKNOWN }

    /**
     * Toggle with edge detection. UNKNOWN until the first press after Start; that press goes
     * to firstPressState, later presses flip UP <-> DOWN.
     */
    public static final class WedgeToggle {

        private final WedgeState firstPressState;
        private WedgeState state = WedgeState.UNKNOWN;
        private boolean last = false;

        /** @param firstPressState UP or DOWN (not UNKNOWN, not null) */
        public WedgeToggle(WedgeState firstPressState) {
            if (firstPressState == null || firstPressState == WedgeState.UNKNOWN) {
                throw new IllegalArgumentException("firstPressState must be UP or DOWN");
            }
            this.firstPressState = firstPressState;
        }

        /**
         * Call every loop, also in init_loop with started = false: the button is tracked there,
         * so a press held through Start does not count.
         * @return the state after this call
         */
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
        /** State UNKNOWN: nothing is sent. */
        NO_COMMAND_YET,
        /** A position for this state is NaN: nothing is sent. */
        POSITIONS_UNSET,
        /** A position for this state is outside 0-1 or infinite: nothing is sent. */
        POSITIONS_INVALID,
        OK
    }

    /** Positions for both servos, or NaN for both (never just one side). */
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

    /** @throws IllegalArgumentException if state is null */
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

    /** Finite and within 0-1. */
    public static boolean validPosition(double p) {
        return !Double.isNaN(p) && !Double.isInfinite(p) && p >= 0.0 && p <= 1.0;
    }

    // ── Tuning helpers (tuning/V2WedgeTuning) ────────────────────────────────

    /**
     * pos + dir * step, clamped to 0-1. NaN pos stays NaN; a step that is not finite and > 0
     * leaves pos unchanged.
     */
    public static double step(double pos, double step, int dir) {
        if (Double.isNaN(pos) || Double.isInfinite(pos)) return Double.NaN;
        if (Double.isNaN(step) || Double.isInfinite(step) || step <= 0 || dir == 0) return pos;
        double v = pos + Math.signum(dir) * step;
        v = Math.round(v * 1e9) / 1e9; // drop floating-point noise from repeated steps
        return Math.max(0.0, Math.min(1.0, v));
    }

    /** Trim + dir * step, clamped to +/- maxTrim (maxTrim must be finite and >= 0, else trim unchanged). */
    public static double stepTrim(double trim, double step, int dir, double maxTrim) {
        if (Double.isNaN(maxTrim) || Double.isInfinite(maxTrim) || maxTrim < 0) return trim;
        if (Double.isNaN(step) || Double.isInfinite(step) || step <= 0 || dir == 0) return trim;
        double v = trim + Math.signum(dir) * step;
        v = Math.round(v * 1e9) / 1e9;
        return Math.max(-maxTrim, Math.min(maxTrim, v));
    }

    /** base + trim, clamped to 0-1, or NaN if base or trim is NaN/infinite. */
    public static double trimmed(double base, double trim) {
        if (Double.isNaN(base) || Double.isInfinite(base) || Double.isNaN(trim) || Double.isInfinite(trim)) {
            return Double.NaN;
        }
        return Math.max(0.0, Math.min(1.0, base + trim));
    }

    /** Lines to paste into robot/Wedge. NaN prints as Double.NaN. */
    public static List<String> pasteLines(double leftUp, double leftDown, double rightUp, double rightDown) {
        List<String> out = new ArrayList<>();
        out.add("// robot/Wedge.java:");
        out.add("public static final double LEFT_UP = " + num(leftUp) + ";");
        out.add("public static final double LEFT_DOWN = " + num(leftDown) + ";");
        out.add("public static final double RIGHT_UP = " + num(rightUp) + ";");
        out.add("public static final double RIGHT_DOWN = " + num(rightDown) + ";");
        return out;
    }

    static String num(double v) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return "Double.NaN";
        return String.format(Locale.US, "%.3f", v);
    }
}
