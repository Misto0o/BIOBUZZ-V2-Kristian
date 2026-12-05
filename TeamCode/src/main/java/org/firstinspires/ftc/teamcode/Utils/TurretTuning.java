package org.firstinspires.ftc.teamcode.Utils;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * V2 turret tuning logic (Stage G), used by tuning/V2TurretTuning. Pure logic, no hardware,
 * unit-tested on a PC. NOT verified on the robot.
 *
 * Sign convention (same as TurretControl): turret angle in degrees, counter-clockwise positive
 * AS SEEN FROM ABOVE, and positive power must make the angle increase. Only LimitGuard.guard()
 * relies on that sign; the direction tests never do (they abort on the measured angle alone).
 *
 * Every setting is passed in; NaN / invalid settings mean "output 0" (never a guessed default).
 */
public final class TurretTuning {

    private TurretTuning() {}

    public static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    static boolean positive(double v) {
        return finite(v) && v > 0;
    }

    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Safe software limits from the two hand-recorded limit angles, shrunk by a margin.
     * UNSET (NaN) if either limit is missing, the margin is not > 0, or nothing is left.
     */
    public static final class LimitGuard {

        public static final LimitGuard UNSET = new LimitGuard(Double.NaN, Double.NaN);

        private final double safeMin;
        private final double safeMax;

        private LimitGuard(double safeMin, double safeMax) {
            this.safeMin = safeMin;
            this.safeMax = safeMax;
        }

        /**
         * @param limitA one recorded limit angle (either side; order does not matter)
         * @param limitB the other recorded limit angle
         * @param marginDeg distance kept from each recorded limit, degrees, must be > 0
         */
        public static LimitGuard of(double limitA, double limitB, double marginDeg) {
            if (!finite(limitA) || !finite(limitB) || !positive(marginDeg)) return UNSET;
            double lo = Math.min(limitA, limitB) + marginDeg;
            double hi = Math.max(limitA, limitB) - marginDeg;
            if (!(lo < hi)) return UNSET;
            return new LimitGuard(lo, hi);
        }

        public boolean isSet() { return finite(safeMin) && finite(safeMax); }

        /** Lower safe limit, NaN if unset. */
        public double safeMin() { return safeMin; }

        /** Upper safe limit, NaN if unset. */
        public double safeMax() { return safeMax; }

        /** True if set, angle finite, and safeMin <= angle <= safeMax (outside the margin of BOTH limits). */
        public boolean inside(double angleDeg) {
            return isSet() && finite(angleDeg) && angleDeg >= safeMin && angleDeg <= safeMax;
        }

        /**
         * True if the angle is outside the safe range, or within warnMarginDeg of either safe limit.
         * False if unset or the angle is NaN (nothing to compare). An invalid warn margin only
         * disables the "close to" part.
         */
        public boolean nearLimit(double angleDeg, double warnMarginDeg) {
            if (!isSet() || !finite(angleDeg)) return false;
            if (!inside(angleDeg)) return true;
            if (!finite(warnMarginDeg) || warnMarginDeg < 0) return false;
            return angleDeg - safeMin <= warnMarginDeg || safeMax - angleDeg <= warnMarginDeg;
        }

        /**
         * 0 if unset, angle or power NaN, or the power pushes further past a safe limit
         * (positive power at/above safeMax, negative at/below safeMin). Otherwise the power.
         * Relies on the sign convention, so only use it once the direction test has passed.
         */
        public double guard(double angleDeg, double power) {
            if (!isSet() || !finite(angleDeg) || !finite(power)) return 0.0;
            if (angleDeg >= safeMax && power > 0) return 0.0;
            if (angleDeg <= safeMin && power < 0) return 0.0;
            return power;
        }

        /** Target clamped into [safeMin, safeMax], or NaN if unset / target NaN. */
        public double clampTarget(double targetDeg) {
            if (!isSet() || !finite(targetDeg)) return Double.NaN;
            return Math.max(safeMin, Math.min(safeMax, targetDeg));
        }

        /**
         * LEFT (CCW from above) should be the LARGER angle. True if both are recorded and
         * left < right, which suggests ENCODER_SIGN is wrong.
         */
        public static boolean leftBelowRight(double leftDeg, double rightDeg) {
            return finite(leftDeg) && finite(rightDeg) && leftDeg < rightDeg;
        }
    }

    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Stick → jog power with a slow ramp up. Power DROPS instantly (to a smaller value, to 0, or
     * through 0 on reversal) and only RISES at rampPerSec. Invalid settings = 0.
     */
    public static final class JogRamp {

        private double current = 0.0;

        /** maxJogPower in (0, 1], rampPerSec > 0, deadband in [0, 1). */
        public static boolean settingsValid(double maxJogPower, double rampPerSec, double deadband) {
            return positive(maxJogPower) && maxJogPower <= 1
                    && positive(rampPerSec)
                    && finite(deadband) && deadband >= 0 && deadband < 1;
        }

        /**
         * @param stick -1..1 (clamped); |stick| <= deadband = 0
         * @param dtSec seconds since the last call; no rise if not > 0
         * @return power to send before limit guarding
         */
        public double update(double stick, double maxJogPower, double rampPerSec,
                             double deadband, double dtSec) {
            if (!finite(stick) || !settingsValid(maxJogPower, rampPerSec, deadband)) {
                current = 0.0;
                return 0.0;
            }
            double s = Math.max(-1.0, Math.min(1.0, stick));
            double target = Math.abs(s) <= deadband ? 0.0 : s * maxJogPower;

            if (target == 0.0 || current * target < 0) current = 0.0;      // release / reversal
            if (Math.abs(target) < Math.abs(current)) {                      // instant decrease
                current = target;
                return current;
            }
            double step = (finite(dtSec) && dtSec > 0) ? rampPerSec * dtSec : 0.0;
            double diff = target - current;
            current += Math.max(-step, Math.min(step, diff));
            return current;
        }

        public void reset() { current = 0.0; }

        public double getCurrent() { return current; }
    }

    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Runaway cutoff for powered modes (JOG, GAINS). Latches until reset().
     *
     * OPPOSITE_MOTION: while the power keeps the same sign, net angle motion AGAINST that sign
     * adds up; trips when it exceeds oppositeDeg.
     * ERROR_GROWING: while the power pushes toward the target, |error| rises more than
     * errorGrowthDeg above its smallest value since that push began (restarts on a new target).
     *
     * Both also catch a big overshoot coast, so thresholds must be larger than normal overshoot.
     * Thresholds are NaN placeholders; with NaN nothing trips, so the OpMode refuses power
     * unless {@link #thresholdsValid} is true.
     */
    public static final class RunawayDetector {

        public enum Reason { NONE, OPPOSITE_MOTION, ERROR_GROWING }

        private Reason reason = Reason.NONE;
        private double prevAngle = Double.NaN;
        private int prevSign = 0;
        private double opposite = 0.0;
        private boolean tracking = false;
        private double minAbsError = Double.NaN;
        private double lastTarget = Double.NaN;

        public static boolean thresholdsValid(double oppositeDeg, double errorGrowthDeg) {
            return positive(oppositeDeg) && positive(errorGrowthDeg);
        }

        /**
         * Call once per loop with the power sent on the PREVIOUS loop (what caused the motion
         * just measured).
         * @param targetDeg NaN = no target (jog: only the opposite-motion check runs)
         * @return true if tripped (now or earlier)
         */
        public boolean update(double angleDeg, double targetDeg, double powerSentLastLoop,
                              double oppositeDeg, double errorGrowthDeg) {
            if (reason != Reason.NONE) return true;
            if (!finite(angleDeg)) {
                prevAngle = Double.NaN;
                prevSign = 0;
                opposite = 0.0;
                tracking = false;
                lastTarget = targetDeg;
                return false;
            }
            int sign = (finite(powerSentLastLoop) && powerSentLastLoop != 0)
                    ? (powerSentLastLoop > 0 ? 1 : -1) : 0;

            // Opposite motion
            if (sign == 0) {
                opposite = 0.0;
            } else {
                if (sign != prevSign) opposite = 0.0;
                if (finite(prevAngle)) {
                    opposite = Math.max(0.0, opposite - sign * (angleDeg - prevAngle));
                    if (opposite > oppositeDeg) reason = Reason.OPPOSITE_MOTION;
                }
            }
            prevSign = sign;
            prevAngle = angleDeg;

            // Error growing while pushing toward the target
            boolean sameTarget = finite(targetDeg) && targetDeg == lastTarget;
            if (!sameTarget) tracking = false;
            lastTarget = targetDeg;
            double error = finite(targetDeg) ? targetDeg - angleDeg : Double.NaN;
            if (finite(error) && sign != 0 && sign * error > 0) {
                double a = Math.abs(error);
                if (!tracking) {
                    tracking = true;
                    minAbsError = a;
                } else {
                    minAbsError = Math.min(minAbsError, a);
                    if (a - minAbsError > errorGrowthDeg && reason == Reason.NONE) {
                        reason = Reason.ERROR_GROWING;
                    }
                }
            } else {
                tracking = false;
            }
            return reason != Reason.NONE;
        }

        public void reset() {
            reason = Reason.NONE;
            prevAngle = Double.NaN;
            prevSign = 0;
            opposite = 0.0;
            tracking = false;
            minAbsError = Double.NaN;
            lastTarget = Double.NaN;
        }

        public boolean isTripped() { return reason != Reason.NONE; }

        public Reason getReason() { return reason; }

        /** Net opposite motion counted so far (degrees), for telemetry. */
        public double getOppositeDeg() { return opposite; }
    }

    /**
     * "Power but no motion" cutoff (review Fix 3), next to {@link RunawayDetector}, which has no such
     * check. Catches a stale or unplugged encoder (an unplugged analog encoder reads a constant
     * voltage, so the angle stops changing) and a jammed turret pushing into something.
     *
     * While |power sent last loop| >= minPower with the same sign, the angle must move at least
     * minMoveDeg (from where that push began) within stallSec; otherwise it trips STALE and latches
     * until reset(). Moving minMoveDeg restarts the window. Power below minPower (e.g. the small
     * output near the target that can't overcome friction), a sign change, or an unknown angle
     * restarts the window and never counts.
     *
     * Thresholds are NaN placeholders (UNVERIFIED); with NaN nothing trips, so the caller must refuse
     * power unless {@link #thresholdsValid} is true.
     */
    public static final class StallDetector {

        private boolean tripped = false;
        private double startAngle = Double.NaN;
        private double elapsedSec = 0.0;
        private int pushSign = 0;

        /** stallSec > 0, minMoveDeg > 0, 0 < minPower <= 1. */
        public static boolean thresholdsValid(double stallSec, double minMoveDeg, double minPower) {
            return positive(stallSec) && positive(minMoveDeg) && positive(minPower) && minPower <= 1.0;
        }

        /**
         * Call once per loop with the power sent on the PREVIOUS loop and the time since then.
         * @return true if tripped (now or earlier)
         */
        public boolean update(double angleDeg, double powerSentLastLoop, double dtSec,
                              double stallSec, double minMoveDeg, double minPower) {
            if (tripped) return true;
            int sign = (finite(powerSentLastLoop) && finite(minPower) && Math.abs(powerSentLastLoop) >= minPower)
                    ? (powerSentLastLoop > 0 ? 1 : -1) : 0;
            if (!finite(angleDeg) || sign == 0 || sign != pushSign || !finite(startAngle)) {
                // Not pushing (or a new push): start a fresh window here.
                pushSign = finite(angleDeg) ? sign : 0;
                startAngle = finite(angleDeg) ? angleDeg : Double.NaN;
                elapsedSec = 0.0;
                return false;
            }
            if (finite(dtSec) && dtSec > 0) elapsedSec += dtSec;
            if (Math.abs(angleDeg - startAngle) >= minMoveDeg) {
                startAngle = angleDeg;
                elapsedSec = 0.0;
                return false;
            }
            if (elapsedSec >= stallSec) tripped = true;
            return tripped;
        }

        public void reset() {
            tripped = false;
            startAngle = Double.NaN;
            elapsedSec = 0.0;
            pushSign = 0;
        }

        public boolean isTripped() { return tripped; }

        /** Seconds pushed in the current window without moving minMoveDeg, for telemetry. */
        public double getElapsedSec() { return elapsedSec; }
    }

    // ─────────────────────────────────────────────────────────────────────────

    public enum Result {
        NOT_RUN, RUNNING, INCREASED, DECREASED, NO_MOVEMENT,
        ABORTED_NEAR_LIMIT, ABORTED_ANGLE_LOST, ABORTED_BY_USER, INVALID_SETTINGS;

        /** True for a finished measurement (INCREASED / DECREASED / NO_MOVEMENT). */
        public boolean isMeasurement() {
            return this == INCREASED || this == DECREASED || this == NO_MOVEMENT;
        }
    }

    /**
     * One direction test: apply a small positive power and see whether the measured angle
     * increased. Stops on time, on travel, or ABORTS as soon as the measured angle leaves the
     * guard's safe range on EITHER side (never assumes which way the power moves it).
     */
    public static final class DirectionTest {

        private Result result = Result.NOT_RUN;
        private LimitGuard guard = LimitGuard.UNSET;
        private double power, durationSec, maxTravelDeg, minMoveDeg;
        private double startAngle = Double.NaN;
        private double elapsed = 0.0;
        private double moved = 0.0;

        /**
         * @param power test power, (0, 1]
         * @param durationSec stop after this long, > 0
         * @param maxTravelDeg stop after moving this far either way, > 0
         * @param minMoveDeg smaller movement = NO_MOVEMENT, > 0 and < maxTravelDeg
         * @return RUNNING, or why it did not start (INVALID_SETTINGS, ABORTED_ANGLE_LOST, ABORTED_NEAR_LIMIT)
         */
        public Result start(double angleDeg, LimitGuard guard, double power, double durationSec,
                            double maxTravelDeg, double minMoveDeg) {
            elapsed = 0.0;
            moved = 0.0;
            startAngle = Double.NaN;
            if (guard == null || !guard.isSet() || !positive(power) || power > 1
                    || !positive(durationSec) || !positive(maxTravelDeg)
                    || !positive(minMoveDeg) || minMoveDeg >= maxTravelDeg) {
                result = Result.INVALID_SETTINGS;
                return result;
            }
            if (!finite(angleDeg)) {
                result = Result.ABORTED_ANGLE_LOST;
                return result;
            }
            if (!guard.inside(angleDeg)) {
                result = Result.ABORTED_NEAR_LIMIT;
                return result;
            }
            this.guard = guard;
            this.power = power;
            this.durationSec = durationSec;
            this.maxTravelDeg = maxTravelDeg;
            this.minMoveDeg = minMoveDeg;
            this.startAngle = angleDeg;
            result = Result.RUNNING;
            return result;
        }

        /** Call every loop. @return the power to send now (0 unless RUNNING). */
        public double update(double angleDeg, double dtSec) {
            if (result != Result.RUNNING) return 0.0;
            if (!finite(angleDeg)) {
                result = Result.ABORTED_ANGLE_LOST;
                return 0.0;
            }
            moved = angleDeg - startAngle;
            if (!guard.inside(angleDeg)) {
                result = Result.ABORTED_NEAR_LIMIT;
                return 0.0;
            }
            if (finite(dtSec) && dtSec > 0) elapsed += dtSec;
            if (Math.abs(moved) >= maxTravelDeg || elapsed >= durationSec) {
                result = classify(moved, minMoveDeg);
                return 0.0;
            }
            return power;
        }

        /** Stops a running test (ABORTED_BY_USER). No effect otherwise. */
        public void abort() {
            if (result == Result.RUNNING) result = Result.ABORTED_BY_USER;
        }

        public static Result classify(double movedDeg, double minMoveDeg) {
            if (!finite(movedDeg) || !positive(minMoveDeg)) return Result.NO_MOVEMENT;
            if (movedDeg >= minMoveDeg) return Result.INCREASED;
            if (movedDeg <= -minMoveDeg) return Result.DECREASED;
            return Result.NO_MOVEMENT;
        }

        public Result getResult() { return result; }
        public boolean isRunning() { return result == Result.RUNNING; }
        public double getMovedDeg() { return moved; }
        public double getElapsedSec() { return elapsed; }
    }

    /**
     * Direction results for this session: the all-three test and one per servo.
     * Powered modes are allowed only when {@link #allPassed()}.
     */
    public static final class DirectionStatus {

        private Result all = Result.NOT_RUN;
        private final Result[] servo;

        public DirectionStatus(int servoCount) {
            if (servoCount <= 0) throw new IllegalArgumentException("servoCount must be > 0");
            servo = new Result[servoCount];
            Arrays.fill(servo, Result.NOT_RUN);
        }

        /** Records an all-three measurement and clears the per-servo results. Non-measurements are ignored. */
        public void recordAll(Result r) {
            if (r == null || !r.isMeasurement()) return;
            all = r;
            Arrays.fill(servo, Result.NOT_RUN);
        }

        /** Per-servo test is allowed only after the all-three test INCREASED. */
        public boolean canTestServo() { return all == Result.INCREASED; }

        /** @return false (nothing recorded) if not allowed, index out of range, or not a measurement */
        public boolean recordServo(int index, Result r) {
            if (!canTestServo() || index < 0 || index >= servo.length) return false;
            if (r == null || !r.isMeasurement()) return false;
            servo[index] = r;
            return true;
        }

        /** All-three INCREASED and no single servo DECREASED. */
        public boolean allPassed() {
            if (all != Result.INCREASED) return false;
            for (Result r : servo) if (r == Result.DECREASED) return false;
            return true;
        }

        public void clear() {
            all = Result.NOT_RUN;
            Arrays.fill(servo, Result.NOT_RUN);
        }

        public Result getAll() { return all; }
        public Result getServo(int i) { return servo[i]; }
        public int servoCount() { return servo.length; }

        /**
         * Suggested "is FORWARD" per servo from this session's results: all-three DECREASED
         * flips all; after an all-three pass, each servo that DECREASED flips. Otherwise unchanged.
         */
        public boolean[] suggestedForward(boolean[] currentForward) {
            if (currentForward == null || currentForward.length != servo.length) {
                throw new IllegalArgumentException("need one direction per servo");
            }
            boolean[] out = currentForward.clone();
            if (all == Result.DECREASED) {
                for (int i = 0; i < out.length; i++) out[i] = !out[i];
            } else if (all == Result.INCREASED) {
                for (int i = 0; i < out.length; i++) if (servo[i] == Result.DECREASED) out[i] = !out[i];
            }
            return out;
        }

        public String adviceAll() {
            switch (all) {
                case INCREASED:
                    return "PASS: + power increases the angle. Now test each servo.";
                case DECREASED:
                    return "FAIL: + power DECREASED the angle. If the hand-push check showed CCW (from above) "
                            + "= angle increasing, flip ALL SERVO_DIRECTIONS; otherwise flip ENCODER_SIGN first and redo.";
                case NO_MOVEMENT:
                    return "NO MOVEMENT: power too low, servo unplugged/unpowered, or servos fighting each other.";
                default:
                    return "Not run yet.";
            }
        }

        public String adviceServo(int i) {
            switch (servo[i]) {
                case INCREASED:
                    return "OK";
                case DECREASED:
                    return "FLIP SERVO_DIRECTIONS[" + i + "] (it fights the others)";
                case NO_MOVEMENT:
                    return "no movement alone: too weak alone, unplugged, or stalled; check by eye";
                default:
                    return "not run";
            }
        }
    }

    // ─────────────────────────────────────────────────────────────────────────

    /** Error and overshoot for one target step (GAINS mode). */
    public static final class StepResponse {

        private double start = Double.NaN;
        private double target = Double.NaN;
        private double error = Double.NaN;
        private double overshoot = Double.NaN;

        /** New step from startAngle to target. Overshoot is NaN if either is NaN or they are equal. */
        public void begin(double startAngleDeg, double targetDeg) {
            start = startAngleDeg;
            target = targetDeg;
            error = (finite(start) && finite(target)) ? target - start : Double.NaN;
            overshoot = (finite(start) && finite(target) && start != target) ? 0.0 : Double.NaN;
        }

        public void update(double angleDeg) {
            if (!finite(target) || !finite(angleDeg)) {
                error = Double.NaN;
                return;
            }
            error = target - angleDeg;
            if (finite(overshoot)) {
                double dir = Math.signum(target - start);
                overshoot = Math.max(overshoot, -dir * error);
            }
        }

        /** target - angle, degrees. */
        public double getErrorDeg() { return error; }

        /** Largest distance past the target in the direction of travel (>= 0), or NaN. */
        public double getOvershootDeg() { return overshoot; }

        public double getTargetDeg() { return target; }
    }

    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Measured encoder-to-turret ratio: |encoder degrees moved since homing| /
     * |protractor angle - home angle|. NaN if anything is NaN or the turret moved < 1 degree.
     */
    public static double measuredRatio(double encoderDegSinceHome, double protractorDeg, double homeDeg) {
        if (!finite(encoderDegSinceHome) || !finite(protractorDeg) || !finite(homeDeg)) return Double.NaN;
        double turretMoved = protractorDeg - homeDeg;
        if (Math.abs(turretMoved) < 1.0) return Double.NaN;
        return Math.abs(encoderDegSinceHome) / Math.abs(turretMoved);
    }

    /** value + dir * step, clamped to [min, max]. Unchanged if step is not > 0 or value is NaN. */
    public static double adjust(double value, double step, int dir, double min, double max) {
        if (!finite(value) || !positive(step) || dir == 0) return value;
        double v = value + Math.signum(dir) * step;
        v = Math.round(v * 1e9) / 1e9; // drop floating-point noise from repeated steps
        return Math.max(min, Math.min(max, v));
    }

    /**
     * A button that must be HELD for holdSec before it fires (once per hold). NaN / invalid
     * holdSec = never fires. Used for homing so it cannot happen by a stray tap.
     */
    public static final class HoldButton {

        private double heldSec = 0.0;
        private boolean fired = false;

        public boolean update(boolean pressed, double dtSec, double holdSec) {
            if (!pressed) {
                heldSec = 0.0;
                fired = false;
                return false;
            }
            if (fired) return false;
            if (finite(dtSec) && dtSec > 0) heldSec += dtSec;
            if (positive(holdSec) && heldSec >= holdSec) {
                fired = true;
                return true;
            }
            return false;
        }

        public double getHeldSec() { return heldSec; }
    }

    // ─────────────────────────────────────────────────────────────────────────

    /** Java number for a paste line: "Double.NaN" for NaN/infinite, else up to 6 decimals. */
    public static String javaNumber(double v) {
        if (!finite(v)) return "Double.NaN";
        String s = String.format(Locale.US, "%.6f", v);
        if (Double.parseDouble(s) == 0.0) return "0.0";
        s = s.replaceAll("0+$", "");
        if (s.endsWith(".")) s += "0";
        return s;
    }

    /** Lines to paste into robot/TurretHardware.TurretServos and Utils/TurretControl.TurretEncoderTracker. */
    public static List<String> pasteLines(double minDeg, double maxDeg, double homeDeg, int encoderSign,
                                          boolean[] servoForward, double kP, double kD, double maxPower) {
        List<String> out = new ArrayList<>();
        out.add("// robot/TurretHardware.java, TurretServos:");
        out.add("public static final double MIN_DEG = " + javaNumber(minDeg) + ";");
        out.add("public static final double MAX_DEG = " + javaNumber(maxDeg) + ";");
        out.add("public static final int ENCODER_SIGN = " + encoderSign + ";");
        StringBuilder dirs = new StringBuilder("public static final DcMotorSimple.Direction[] SERVO_DIRECTIONS = { ");
        for (int i = 0; i < servoForward.length; i++) {
            if (i > 0) dirs.append(", ");
            dirs.append(servoForward[i] ? "DcMotorSimple.Direction.FORWARD" : "DcMotorSimple.Direction.REVERSE");
        }
        dirs.append(" };");
        out.add(dirs.toString());
        out.add(gainLine("KP", kP));
        out.add(gainLine("KD", kD));
        out.add(gainLine("MAX_POWER", maxPower));
        out.add("// Utils/TurretControl.java, TurretEncoderTracker:");
        out.add("public static final double HOME_ANGLE_DEG = " + javaNumber(homeDeg) + ";");
        return out;
    }

    /**
     * A gain never prints NaN (review Run 4): TurretController throws on a NaN gain, so a pasted
     * "KD = Double.NaN" would disable the turret. An untuned (non-finite) gain prints a comment.
     * Limits and thresholds still print Double.NaN (NaN = unset is their safe meaning).
     */
    private static String gainLine(String name, double v) {
        if (!finite(v)) return "// " + name + ": not tuned, leave the current value";
        return "public static final double " + name + " = " + javaNumber(v) + ";";
    }
}
