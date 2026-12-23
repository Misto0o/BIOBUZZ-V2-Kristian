// ════════════════════════════════════════════════════════════════════════
// TURRET TOOLS: pit-only turret logic for Tune: V2 Turret Test (V2 Drive Test uses JogRamp).
// No hardware, unit-tested. Nothing here runs in a match.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.tuning;

import static org.firstinspires.ftc.teamcode.robot.V2Turret.finite;
import static org.firstinspires.ftc.teamcode.robot.V2Turret.positive;

import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretEncoderTracker;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/** Invalid or NaN settings always mean power 0. */
public final class TurretTools {
    private TurretTools() {}

    /** The two recorded limit angles, moved in by a margin. UNSET if anything is missing. */
    public static final class LimitGuard {
        public static final LimitGuard UNSET = new LimitGuard(Double.NaN, Double.NaN);

        private final double safeMin;
        private final double safeMax;

        private LimitGuard(double safeMin, double safeMax) {
            this.safeMin = safeMin;
            this.safeMax = safeMax;
        }

        public static LimitGuard of(double limitA, double limitB, double marginDeg) {
            if (!finite(limitA) || !finite(limitB) || !positive(marginDeg)) return UNSET;
            double lo = Math.min(limitA, limitB) + marginDeg;
            double hi = Math.max(limitA, limitB) - marginDeg;
            if (!(lo < hi)) return UNSET;
            return new LimitGuard(lo, hi);
        }

        public boolean isSet() { return finite(safeMin) && finite(safeMax); }

        public double safeMin() { return safeMin; }

        public double safeMax() { return safeMax; }

        public boolean inside(double angleDeg) {
            return isSet() && finite(angleDeg) && angleDeg >= safeMin && angleDeg <= safeMax;
        }

        public boolean nearLimit(double angleDeg, double warnMarginDeg) {
            if (!isSet() || !finite(angleDeg)) return false;
            if (!inside(angleDeg)) return true;
            if (!finite(warnMarginDeg) || warnMarginDeg < 0) return false;
            return angleDeg - safeMin <= warnMarginDeg || safeMax - angleDeg <= warnMarginDeg;
        }

        /** Power 0 if it would push past a limit. Use only after the direction test has passed. */
        public double guard(double angleDeg, double power) {
            if (!isSet() || !finite(angleDeg) || !finite(power)) return 0.0;
            if (angleDeg >= safeMax && power > 0) return 0.0;
            if (angleDeg <= safeMin && power < 0) return 0.0;
            return power;
        }

        public double clampTarget(double targetDeg) {
            if (!isSet() || !finite(targetDeg)) return Double.NaN;
            return Math.max(safeMin, Math.min(safeMax, targetDeg));
        }

        /** Left (CCW) should be the larger angle; if not, ENCODER_SIGN is probably wrong. */
        public static boolean leftBelowRight(double leftDeg, double rightDeg) {
            return finite(leftDeg) && finite(rightDeg) && leftDeg < rightDeg;
        }
    }

    /** Stick to jog power: rises slowly, drops at once. */
    public static final class JogRamp {
        private double current = 0.0;

        public static boolean settingsValid(double maxJogPower, double rampPerSec, double deadband) {
            return positive(maxJogPower) && maxJogPower <= 1
                    && positive(rampPerSec)
                    && finite(deadband) && deadband >= 0 && deadband < 1;
        }

        public double update(double stick, double maxJogPower, double rampPerSec,
                             double deadband, double dtSec) {
            if (!finite(stick) || !settingsValid(maxJogPower, rampPerSec, deadband)) {
                current = 0.0;
                return 0.0;
            }
            double s = Math.max(-1.0, Math.min(1.0, stick));
            double target = Math.abs(s) <= deadband ? 0.0 : s * maxJogPower;

            if (target == 0.0 || current * target < 0) current = 0.0;      // release or reversal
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

    public enum Result {
        NOT_RUN, RUNNING, INCREASED, DECREASED, NO_MOVEMENT,
        ABORTED_NEAR_LIMIT, ABORTED_ANGLE_LOST, ABORTED_BY_USER, INVALID_SETTINGS;

        public boolean isMeasurement() {
            return this == INCREASED || this == DECREASED || this == NO_MOVEMENT;
        }
    }

    /**
     * Applies a small power and checks if the angle increased. Aborts near EITHER limit,
     * because the direction is not known yet.
     */
    public static final class DirectionTest {
        private Result result = Result.NOT_RUN;
        private LimitGuard guard = LimitGuard.UNSET;
        private double power, durationSec, maxTravelDeg, minMoveDeg;
        private double startAngle = Double.NaN;
        private double elapsed = 0.0;
        private double moved = 0.0;

        /** minMoveDeg: less movement than this counts as NO_MOVEMENT. */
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

    /** JOG and GAINS are allowed only when allPassed(). */
    public static final class DirectionStatus {
        private Result all = Result.NOT_RUN;
        private final Result[] servo;

        public DirectionStatus(int servoCount) {
            if (servoCount <= 0) throw new IllegalArgumentException("servoCount must be > 0");
            servo = new Result[servoCount];
            Arrays.fill(servo, Result.NOT_RUN);
        }

        /** Also clears the per-servo results. */
        public void recordAll(Result r) {
            if (r == null || !r.isMeasurement()) return;
            all = r;
            Arrays.fill(servo, Result.NOT_RUN);
        }

        public boolean canTestServo() { return all == Result.INCREASED; }

        public boolean recordServo(int index, Result r) {
            if (!canTestServo() || index < 0 || index >= servo.length) return false;
            if (r == null || !r.isMeasurement()) return false;
            servo[index] = r;
            return true;
        }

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

        /** The servo directions to use, from this session's results. */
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

    public static final class StepResponse {
        private double start = Double.NaN;
        private double target = Double.NaN;
        private double error = Double.NaN;
        private double overshoot = Double.NaN;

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

        public double getErrorDeg() { return error; }

        public double getOvershootDeg() { return overshoot; }

        public double getTargetDeg() { return target; }
    }

    /** Encoder degrees per turret degree. NaN if the turret moved less than 1 degree. */
    public static double measuredRatio(double encoderDegSinceHome, double protractorDeg, double homeDeg) {
        if (!finite(encoderDegSinceHome) || !finite(protractorDeg) || !finite(homeDeg)) return Double.NaN;
        double turretMoved = protractorDeg - homeDeg;
        if (Math.abs(turretMoved) < 1.0) return Double.NaN;
        return Math.abs(encoderDegSinceHome) / Math.abs(turretMoved);
    }

    /** Tune: V2 Shooter Data: aim while the flywheel is on, else park facing forward. */
    public static double shooterDataTarget(boolean flywheelOn, double aimDeg) {
        return flywheelOn ? aimDeg : TurretEncoderTracker.HOME_ANGLE_DEG;
    }

    public static double adjust(double value, double step, int dir, double min, double max) {
        if (!finite(value) || !positive(step) || dir == 0) return value;
        double v = value + Math.signum(dir) * step;
        v = Math.round(v * 1e9) / 1e9; // drop floating-point noise
        return Math.max(min, Math.min(max, v));
    }

    /** Must be held for holdSec, so homing can't happen by a stray tap. */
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

    public static String javaNumber(double v) {
        if (!finite(v)) return "Double.NaN";
        String s = String.format(Locale.US, "%.6f", v);
        if (Double.parseDouble(s) == 0.0) return "0.0";
        s = s.replaceAll("0+$", "");
        if (s.endsWith(".")) s += "0";
        return s;
    }

    public static List<String> pasteLines(double minDeg, double maxDeg, double homeDeg, int encoderSign,
                                          boolean[] servoForward, double kP, double kD, double maxPower) {
        List<String> out = new ArrayList<>();
        out.add("// robot/V2Turret.java, TurretServos:");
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
        out.add("// robot/V2Turret.java, TurretEncoderTracker:");
        out.add("public static final double HOME_ANGLE_DEG = " + javaNumber(homeDeg) + ";");
        return out;
    }

    /** An untuned gain prints a comment: pasting NaN as a gain would disable the turret. */
    private static String gainLine(String name, double v) {
        if (!finite(v)) return "// " + name + ": not tuned, leave the current value";
        return "public static final double " + name + " = " + javaNumber(v) + ";";
    }
}
