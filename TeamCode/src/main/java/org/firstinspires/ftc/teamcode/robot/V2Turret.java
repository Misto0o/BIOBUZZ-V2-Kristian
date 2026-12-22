// ════════════════════════════════════════════════════════════════════════
// TURRET (V2): aiming math, angle tracking, control, safety stops, servos.
// Pit-only tools are in tuning/TurretTools.java.
// Not robot/Turret.java, the old robot's turret that Limelight.java still needs.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.Utils.Automation.RobotMode;

/**
 * Angles are degrees, counter-clockwise from above, 0 = robot forward. Positive power must increase the angle.
 * NaN / 0 settings are not measured yet and mean power 0. NOT verified on the robot.
 */
public final class V2Turret {
    private V2Turret() {}

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: PURE LOGIC, NO HARDWARE
    // No SDK hardware types here (checked by MatchRuleSourceTest).
    // ════════════════════════════════════════════════════════════════════════

    public static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    public static boolean positive(double v) {
        return finite(v) && v > 0;
    }

    // ════════════════════════════════════════════════════════════════════════
    // AIMING
    // ════════════════════════════════════════════════════════════════════════

    /** Field inches 0-144 and heading like Pinpoint. Pivot offset is robot-frame: forward +, left +. */
    public static final class TurretAim {
        private TurretAim() {}

        public static final class Choice {
            public final double angleDeg;
            /** False = out of reach; angleDeg is then the nearest limit (NaN if an input was not finite). */
            public final boolean reachable;

            public Choice(double angleDeg, boolean reachable) {
                this.angleDeg = angleDeg;
                this.reachable = reachable;
            }

            @Override
            public String toString() {
                return "Choice{angleDeg=" + angleDeg + ", reachable=" + reachable + "}";
            }
        }

        /** Turret angle, relative to robot forward, that points at the target: (-180, 180]. */
        public static double aimAngleDeg(double robotX, double robotY, double robotHeadingDeg,
                                         double pivotForwardIn, double pivotLeftIn,
                                         double targetX, double targetY) {
            double h = Math.toRadians(robotHeadingDeg);
            double px = pivotX(robotX, h, pivotForwardIn, pivotLeftIn);
            double py = pivotY(robotY, h, pivotForwardIn, pivotLeftIn);
            double fieldAngleDeg = Math.toDegrees(Math.atan2(targetY - py, targetX - px));
            return normalizeDeg(fieldAngleDeg - robotHeadingDeg);
        }

        /** Turret pivot to our up CELL, inches. NaN if the CELL or pivot is unset. */
        public static double distanceToUpCellIn(double robotX, double robotY, double robotHeadingDeg,
                                                double pivotForwardIn, double pivotLeftIn,
                                                HiveTargets hive, Aliance alliance) {
            if (hive == null) throw new IllegalArgumentException("hive must not be null");
            HiveTargets.Target t = hive.getTarget(alliance);
            if (!t.isPresent() || Double.isNaN(pivotForwardIn) || Double.isNaN(pivotLeftIn)) return Double.NaN;
            return distanceToTargetIn(robotX, robotY, robotHeadingDeg, pivotForwardIn, pivotLeftIn, t.x(), t.y());
        }

        public static double distanceToTargetIn(double robotX, double robotY, double robotHeadingDeg,
                                                double pivotForwardIn, double pivotLeftIn,
                                                double targetX, double targetY) {
            double h = Math.toRadians(robotHeadingDeg);
            double px = pivotX(robotX, h, pivotForwardIn, pivotLeftIn);
            double py = pivotY(robotY, h, pivotForwardIn, pivotLeftIn);
            return Math.hypot(targetX - px, targetY - py);
        }

        /** Picks the reachable angle (desired + any full turns) closest to currentDeg, or the nearest limit if none fits. */
        public static Choice chooseReachable(double desiredDeg, double currentDeg,
                                             double minDeg, double maxDeg) {
            if (minDeg > maxDeg) {
                throw new IllegalArgumentException("minDeg (" + minDeg + ") > maxDeg (" + maxDeg + ")");
            }
            if (!finite(desiredDeg) || !finite(minDeg) || !finite(maxDeg)) {
                return new Choice(Double.NaN, false);
            }
            // Lowest and highest full-turn count that fits the limits. The +/-1 steps fix floating-point rounding.
            long kLo = (long) Math.ceil((minDeg - desiredDeg) / 360.0);
            if (equivalent(desiredDeg, kLo) < minDeg) kLo++;
            else if (equivalent(desiredDeg, kLo - 1) >= minDeg) kLo--;
            long kHi = (long) Math.floor((maxDeg - desiredDeg) / 360.0);
            if (equivalent(desiredDeg, kHi) > maxDeg) kHi--;
            else if (equivalent(desiredDeg, kHi + 1) <= maxDeg) kHi++;

            if (kLo <= kHi) {
                long k;
                if (finite(currentDeg)) {
                    double kReal = (currentDeg - desiredDeg) / 360.0;
                    long below = clampK((long) Math.floor(kReal), kLo, kHi);
                    long above = clampK((long) Math.ceil(kReal), kLo, kHi);
                    double gapBelow = Math.abs(equivalent(desiredDeg, below) - currentDeg);
                    double gapAbove = Math.abs(equivalent(desiredDeg, above) - currentDeg);
                    k = gapBelow < gapAbove ? below : gapAbove < gapBelow ? above : preferredK(below, above);
                } else {
                    k = clampK(0, kLo, kHi);
                }
                return new Choice(equivalent(desiredDeg, k), true);
            }

            // None fits: kLo is above max, kLo - 1 is below min.
            double gapMax = equivalent(desiredDeg, kLo) - maxDeg;
            double gapMin = minDeg - equivalent(desiredDeg, kLo - 1);
            boolean useMax = gapMax < gapMin || (gapMax == gapMin && preferredK(kLo - 1, kLo) == kLo);
            return new Choice(useMax ? maxDeg : minDeg, false);
        }

        private static double equivalent(double desiredDeg, long k) {
            return desiredDeg + k * 360.0;
        }

        private static long clampK(long k, long lo, long hi) {
            return Math.max(lo, Math.min(hi, k));
        }

        /** Tie: fewer turns first, then positive. */
        private static long preferredK(long a, long b) {
            if (Math.abs(a) != Math.abs(b)) return Math.abs(a) < Math.abs(b) ? a : b;
            return Math.max(a, b);
        }

        public static double normalizeDeg(double deg) {
            double a = deg % 360.0;
            if (a <= -180.0) a += 360.0;
            else if (a > 180.0) a -= 360.0;
            return a;
        }

        private static double pivotX(double robotX, double hRad, double fwd, double left) {
            return robotX + fwd * Math.cos(hRad) - left * Math.sin(hRad);
        }

        private static double pivotY(double robotY, double hRad, double fwd, double left) {
            return robotY + fwd * Math.sin(hRad) + left * Math.cos(hRad);
        }
    }

    /** Each HIVE has 2 CELLs; only the one that is up is a legal target. The driver toggles which is up. */
    public static final class HiveTargets {
        public static final class Target {
            private final boolean present;
            private final int cell;
            private final double x, y;

            private Target(boolean present, int cell, double x, double y) {
                this.present = present;
                this.cell = cell;
                this.x = x;
                this.y = y;
            }

            public boolean isPresent() { return present; }

            public int cell() { return cell; }

            public double x() {
                requirePresent();
                return x;
            }

            public double y() {
                requirePresent();
                return y;
            }

            private void requirePresent() {
                if (!present) {
                    throw new IllegalStateException("No target: up CELL " + cell + " point is unset");
                }
            }

            @Override
            public String toString() {
                return present
                        ? "Target{cell=" + cell + ", x=" + x + ", y=" + y + "}"
                        : "Target{cell=" + cell + ", NONE}";
            }
        }

        // [alliance][cell]; 0 = BLUE, 1 = RED.
        private final boolean[][] set = new boolean[2][2];
        private final double[][] xs = new double[2][2];
        private final double[][] ys = new double[2][2];

        private final int[] initialUp = new int[2];
        private final int[] up = new int[2];

        public HiveTargets(int initialUpCellBlue, int initialUpCellRed) {
            initialUp[0] = checkCell(initialUpCellBlue);
            initialUp[1] = checkCell(initialUpCellRed);
            reset();
        }

        /** UNVERIFIED: which CELL is up at the start. */
        public static final int V2_INITIAL_UP_CELL_BLUE = 0;
        public static final int V2_INITIAL_UP_CELL_RED  = 0;

        /** CELL coordinates are UNSET. When measured, add e.g. h.setTarget(Aliance.BLUE, 0, x, y) for all 4 CELLs. */
        public static HiveTargets createV2() {
            HiveTargets h = new HiveTargets(V2_INITIAL_UP_CELL_BLUE, V2_INITIAL_UP_CELL_RED);
            return h;
        }

        public void setTarget(Aliance alliance, int cell, double x, double y) {
            int a = index(alliance);
            int c = checkCell(cell);
            if (!finite(x) || !finite(y)) {
                throw new IllegalArgumentException("Target coordinates must be finite: x=" + x + ", y=" + y);
            }
            xs[a][c] = x;
            ys[a][c] = y;
            set[a][c] = true;
        }

        public boolean isTargetSet(Aliance alliance, int cell) {
            return set[index(alliance)][checkCell(cell)];
        }

        public int getUpCell(Aliance alliance) {
            return up[index(alliance)];
        }

        public void toggle(Aliance alliance) {
            int a = index(alliance);
            up[a] = 1 - up[a];
        }

        /** Resets which CELL is up; keeps the target points. */
        public void reset() {
            up[0] = initialUp[0];
            up[1] = initialUp[1];
        }

        public Target getTarget(Aliance alliance) {
            int a = index(alliance);
            int c = up[a];
            if (!set[a][c]) {
                return new Target(false, c, Double.NaN, Double.NaN);
            }
            return new Target(true, c, xs[a][c], ys[a][c]);
        }

        private static int index(Aliance alliance) {
            if (alliance == null) throw new IllegalArgumentException("alliance must not be null");
            return alliance == Aliance.BLUE ? 0 : 1;
        }

        private static int checkCell(int cell) {
            if (cell != 0 && cell != 1) {
                throw new IllegalArgumentException("cell must be 0 or 1, got " + cell);
            }
            return cell;
        }
    }

    /** Picks the turret target. First problem found wins; no target (NaN) means power 0. */
    public static final class TurretTargetSelector {
        private TurretTargetSelector() {}

        public enum Status { OK, NOT_HOMED, NO_TARGET, LIMITS_UNSET, PIVOT_UNSET, UNREACHABLE, PARKED }

        public static final class Result {
            public final Status status;
            public final double targetDeg;

            private Result(Status status, double targetDeg) {
                this.status = status;
                this.targetDeg = targetDeg;
            }

            @Override
            public String toString() {
                return "Result{" + status + ", targetDeg=" + targetDeg + "}";
            }
        }

        public static Result select(RobotMode mode,
                                    double robotX, double robotY, double robotHeadingDeg,
                                    Aliance alliance, HiveTargets hive,
                                    double pivotForwardIn, double pivotLeftIn,
                                    double minDeg, double maxDeg,
                                    double currentDeg, boolean homed) {
            if (mode == null) throw new IllegalArgumentException("mode must not be null");
            if (alliance == null) throw new IllegalArgumentException("alliance must not be null");
            if (hive == null) throw new IllegalArgumentException("hive must not be null");

            if (mode == RobotMode.INTAKE) {
                return new Result(Status.PARKED, TurretEncoderTracker.HOME_ANGLE_DEG);
            }
            if (!homed || !finite(currentDeg)) {
                return none(Status.NOT_HOMED);
            }
            if (!finite(minDeg) || !finite(maxDeg) || minDeg > maxDeg) {
                return none(Status.LIMITS_UNSET);
            }
            if (!finite(pivotForwardIn) || !finite(pivotLeftIn)) {
                return none(Status.PIVOT_UNSET);
            }
            HiveTargets.Target t = hive.getTarget(alliance);
            if (!t.isPresent() || !finite(robotX) || !finite(robotY) || !finite(robotHeadingDeg)) {
                return none(Status.NO_TARGET);
            }

            double desired = TurretAim.aimAngleDeg(robotX, robotY, robotHeadingDeg,
                    pivotForwardIn, pivotLeftIn, t.x(), t.y());
            TurretAim.Choice c = TurretAim.chooseReachable(desired, currentDeg, minDeg, maxDeg);
            return new Result(c.reachable ? Status.OK : Status.UNREACHABLE, c.angleDeg);
        }

        private static Result none(Status s) {
            return new Result(s, Double.NaN);
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // CONTROL
    // ════════════════════════════════════════════════════════════════════════

    public interface RawAngleSource {
        /** Degrees 0-360, or NaN if there is no reading. */
        double readRawDegrees();
    }

    public interface PowerOutput {
        void setPower(double power);
    }

    /**
     * Turret angle from an encoder that turns 6.25x per turret turn, so one reading fits several turret angles.
     * It counts turns from a known position: home it after every power-up (NaN until then).
     * Call update() every loop; over 28.8 turret degrees between calls loses the count.
     */
    public static final class TurretEncoderTracker {
        /** 100T turret pulley, 16T encoder pulley. */
        public static final double DEFAULT_RATIO = 100.0 / 16.0;

        /** Robot forward. UNVERIFIED. */
        public static final double HOME_ANGLE_DEG = 0.0;

        /** Homed state to carry from AUTO to TELEOP. */
        public static final class Snapshot {
            public static final Snapshot NONE = new Snapshot(false, Double.NaN, Double.NaN);

            private final boolean present;
            private final double turretAngleDeg;
            private final double rawDeg;

            private Snapshot(boolean present, double turretAngleDeg, double rawDeg) {
                this.present = present;
                this.turretAngleDeg = turretAngleDeg;
                this.rawDeg = rawDeg;
            }

            public boolean isPresent() { return present; }

            public double turretAngleDeg() {
                requirePresent();
                return turretAngleDeg;
            }

            public double rawDeg() {
                requirePresent();
                return rawDeg;
            }

            private void requirePresent() {
                if (!present) throw new IllegalStateException("No snapshot: tracker was not homed");
            }

            @Override
            public String toString() {
                return present
                        ? "Snapshot{turretAngleDeg=" + turretAngleDeg + ", rawDeg=" + rawDeg + "}"
                        : "Snapshot{NONE}";
            }
        }

        private final double ratio;
        private final int sign;

        private boolean hasReading = false;
        private boolean lastReadingValid = false;
        private double lastRawDeg = 0;
        private double unwrappedEncoderDeg = 0;

        private boolean homed = false;
        private double offsetDeg = 0;

        public TurretEncoderTracker(double encoderTurnsPerTurretTurn, int sign) {
            if (Double.isNaN(encoderTurnsPerTurretTurn) || Double.isInfinite(encoderTurnsPerTurretTurn)
                    || encoderTurnsPerTurretTurn <= 0) {
                throw new IllegalArgumentException("ratio must be finite and > 0, got " + encoderTurnsPerTurretTurn);
            }
            if (sign != 1 && sign != -1) {
                throw new IllegalArgumentException("sign must be +1 or -1, got " + sign);
            }
            this.ratio = encoderTurnsPerTurretTurn;
            this.sign = sign;
        }

        public void update(double rawDeg) {
            if (Double.isNaN(rawDeg) || Double.isInfinite(rawDeg)) {
                lastReadingValid = false;
                return;
            }
            double raw = ((rawDeg % 360.0) + 360.0) % 360.0;
            lastReadingValid = true;
            if (!hasReading) {
                lastRawDeg = raw;
                hasReading = true;
                return;
            }
            unwrappedEncoderDeg += TurretAim.normalizeDeg(raw - lastRawDeg);
            lastRawDeg = raw;
        }

        /** The turret must physically be at this angle right now. */
        public void setHome(double knownTurretAngleDeg) {
            if (!hasReading) {
                throw new IllegalStateException("Cannot home before the first valid encoder reading");
            }
            if (Double.isNaN(knownTurretAngleDeg) || Double.isInfinite(knownTurretAngleDeg)) {
                throw new IllegalArgumentException("home angle must be finite, got " + knownTurretAngleDeg);
            }
            offsetDeg = knownTurretAngleDeg - rawTurretDeg();
            homed = true;
        }

        public Snapshot snapshot() {
            if (!homed) return Snapshot.NONE;
            return new Snapshot(true, getTurretAngleDeg(), lastRawDeg);
        }

        /**
         * Restores a snapshot unless the encoder moved more than toleranceDeg (encoder degrees).
         * A move of exactly one encoder turn (57.6 turret degrees) can't be detected.
         */
        public boolean restoreFrom(Snapshot snap, double currentRawDeg, double toleranceDeg) {
            if (snap == null || !snap.isPresent()) return false;
            if (Double.isNaN(currentRawDeg) || Double.isInfinite(currentRawDeg)) return false;
            if (Double.isNaN(toleranceDeg) || toleranceDeg < 0 || toleranceDeg >= 180) return false;

            double raw = ((currentRawDeg % 360.0) + 360.0) % 360.0;
            double delta = TurretAim.normalizeDeg(raw - snap.rawDeg());
            if (Math.abs(delta) > toleranceDeg) return false;

            hasReading = true;
            lastReadingValid = true;
            lastRawDeg = raw;
            unwrappedEncoderDeg = 0;
            offsetDeg = snap.turretAngleDeg() + sign * delta / ratio;
            homed = true;
            return true;
        }

        public boolean isHomed() { return homed; }

        public double getTurretAngleDeg() {
            return homed ? rawTurretDeg() + offsetDeg : Double.NaN;
        }

        public boolean lastReadingValid() { return lastReadingValid; }

        public double getUnwrappedEncoderDeg() { return unwrappedEncoderDeg; }

        public double getRatio() { return ratio; }

        public int getSign() { return sign; }

        private double rawTurretDeg() {
            return sign * unwrappedEncoderDeg / ratio;
        }
    }

    /** PD control. Never wraps around, so it can't cut through the area outside the limits. */
    public static final class TurretController {
        private final double kP;
        private final double kD;
        private final double maxPower;

        private boolean hasLast = false;
        private double lastCurrentDeg = 0;

        public TurretController(double kP, double kD, double maxPower) {
            if (!finite(kP) || kP < 0) throw new IllegalArgumentException("kP must be finite and >= 0");
            if (!finite(kD) || kD < 0) throw new IllegalArgumentException("kD must be finite and >= 0");
            if (!finite(maxPower) || maxPower < 0 || maxPower > 1) {
                throw new IllegalArgumentException("maxPower must be between 0 and 1");
            }
            this.kP = kP;
            this.kD = kD;
            this.maxPower = maxPower;
        }

        public double calculate(boolean homed, double currentDeg, double targetDeg,
                                double minDeg, double maxDeg, double dtSec) {
            if (!homed || !finite(currentDeg) || !finite(targetDeg)
                    || !finite(minDeg) || !finite(maxDeg) || minDeg > maxDeg) {
                reset();
                return 0.0;
            }

            double clampedTarget = Math.max(minDeg, Math.min(maxDeg, targetDeg));
            double error = clampedTarget - currentDeg;

            // Uses the measured angle, so a target jump causes no kick.
            double rate = 0.0;
            if (hasLast && finite(dtSec) && dtSec > 0) {
                rate = (currentDeg - lastCurrentDeg) / dtSec;
            }
            lastCurrentDeg = currentDeg;
            hasLast = true;

            double power = kP * error - kD * rate;
            power = Math.max(-maxPower, Math.min(maxPower, power));

            // Never push further past a limit.
            if (currentDeg >= maxDeg && power > 0) power = 0.0;
            if (currentDeg <= minDeg && power < 0) power = 0.0;
            return power;
        }

        public void reset() {
            hasLast = false;
        }
    }

    /**
     * Trips if the turret moves against the power, or the error grows while pushing toward the target.
     * Latches until reset(). Thresholds must be larger than normal overshoot.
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

        /** Pass the power sent on the PREVIOUS loop, which caused this motion. */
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

        public double getOppositeDeg() { return opposite; }
    }

    /** Trips when power is applied but the angle does not move: dead encoder or jammed turret. Latches until reset(). */
    public static final class StallDetector {
        private boolean tripped = false;
        private double startAngle = Double.NaN;
        private double elapsedSec = 0.0;
        private int pushSign = 0;

        public static boolean thresholdsValid(double stallSec, double minMoveDeg, double minPower) {
            return positive(stallSec) && positive(minMoveDeg) && positive(minPower) && minPower <= 1.0;
        }

        /** Pass the power sent on the PREVIOUS loop. */
        public boolean update(double angleDeg, double powerSentLastLoop, double dtSec,
                              double stallSec, double minMoveDeg, double minPower) {
            if (tripped) return true;
            int sign = (finite(powerSentLastLoop) && finite(minPower) && Math.abs(powerSentLastLoop) >= minPower)
                    ? (powerSentLastLoop > 0 ? 1 : -1) : 0;
            if (!finite(angleDeg) || sign == 0 || sign != pushSign || !finite(startAngle)) {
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

        public double getElapsedSec() { return elapsedSec; }
    }

    /** Safety thresholds. Any NaN = the turret refuses to move. */
    public static final class GuardConfig {
        public static final GuardConfig UNSET = new GuardConfig(
                Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);

        public final double oppositeDeg, errorGrowthDeg, stallSec, stallMinMoveDeg, stallMinPower;
        /** Within this many degrees of the target the stall check is off. NaN = always on. */
        public final double settledDeadbandDeg;

        public GuardConfig(double oppositeDeg, double errorGrowthDeg,
                           double stallSec, double stallMinMoveDeg, double stallMinPower) {
            this(oppositeDeg, errorGrowthDeg, stallSec, stallMinMoveDeg, stallMinPower, Double.NaN);
        }

        public GuardConfig(double oppositeDeg, double errorGrowthDeg,
                           double stallSec, double stallMinMoveDeg, double stallMinPower,
                           double settledDeadbandDeg) {
            this.oppositeDeg = oppositeDeg;
            this.errorGrowthDeg = errorGrowthDeg;
            this.stallSec = stallSec;
            this.stallMinMoveDeg = stallMinMoveDeg;
            this.stallMinPower = stallMinPower;
            this.settledDeadbandDeg = settledDeadbandDeg;
        }

        public boolean isValid() {
            return RunawayDetector.thresholdsValid(oppositeDeg, errorGrowthDeg)
                    && StallDetector.thresholdsValid(stallSec, stallMinMoveDeg, stallMinPower)
                    && (Double.isNaN(settledDeadbandDeg)
                        || (!Double.isInfinite(settledDeadbandDeg) && settledDeadbandDeg > 0));
        }

        boolean isSettled(double angleDeg, double targetDeg) {
            return !Double.isNaN(settledDeadbandDeg) && !Double.isNaN(angleDeg) && !Double.isNaN(targetDeg)
                    && Math.abs(angleDeg - targetDeg) <= settledDeadbandDeg;
        }
    }

    /** Anything but OK means power 0. */
    public enum GuardStatus {
        OK,
        THRESHOLDS_UNSET,
        /** Latched: moved against the power (wrong direction or sign). */
        RUNAWAY_OPPOSITE_MOTION,
        RUNAWAY_ERROR_GROWING,
        /** Latched: power but no motion (dead encoder or jam). */
        STALE_NO_MOTION,
        /** Latched: encoder lost, so the turn count can't be trusted. */
        STALE_ENCODER_INVALID
    }

    /**
     * One loop: read, track, check safety, control, output.
     * A safety trip latches power 0 until the turret is homed again.
     */
    public static final class TurretLoop {
        private final RawAngleSource source;
        private final TurretEncoderTracker tracker;
        private final TurretController controller;
        private final PowerOutput output;
        private final GuardConfig guard;
        private final RunawayDetector runaway = new RunawayDetector();
        private final StallDetector stall = new StallDetector();

        private double targetDeg = Double.NaN;
        private double minDeg = Double.NaN;
        private double maxDeg = Double.NaN;
        private double lastPower = 0.0;
        private GuardStatus latched = GuardStatus.OK;

        public TurretLoop(RawAngleSource source, TurretEncoderTracker tracker,
                          TurretController controller, PowerOutput output) {
            this(source, tracker, controller, output, GuardConfig.UNSET);
        }

        public TurretLoop(RawAngleSource source, TurretEncoderTracker tracker,
                          TurretController controller, PowerOutput output, GuardConfig guard) {
            if (source == null || tracker == null || controller == null || output == null) {
                throw new IllegalArgumentException("TurretLoop arguments must not be null");
            }
            this.source = source;
            this.tracker = tracker;
            this.controller = controller;
            this.output = output;
            this.guard = guard == null ? GuardConfig.UNSET : guard;
        }

        public void setTargetDeg(double deg) { targetDeg = deg; }

        public void setLimits(double minDeg, double maxDeg) {
            this.minDeg = minDeg;
            this.maxDeg = maxDeg;
        }

        public double update(double dtSec) {
            tracker.update(source.readRawDegrees());
            if (!guard.isValid()) return refuse();
            if (latched == GuardStatus.OK && tracker.isHomed()) checkGuard(dtSec);
            if (latched != GuardStatus.OK) return refuse();
            double power = controller.calculate(tracker.isHomed(), tracker.getTurretAngleDeg(),
                    targetDeg, minDeg, maxDeg, dtSec);
            send(power);
            return power;
        }

        private void checkGuard(double dtSec) {
            if (!tracker.lastReadingValid()) {
                latched = GuardStatus.STALE_ENCODER_INVALID;
                return;
            }
            double angle = tracker.getTurretAngleDeg();
            if (runaway.update(angle, clampedTarget(), lastPower, guard.oppositeDeg, guard.errorGrowthDeg)) {
                latched = runaway.getReason() == RunawayDetector.Reason.OPPOSITE_MOTION
                        ? GuardStatus.RUNAWAY_OPPOSITE_MOTION : GuardStatus.RUNAWAY_ERROR_GROWING;
                return;
            }
            if (guard.isSettled(angle, clampedTarget())) {
                // Close to the target the P term pushes without moving, which is not a stall.
                stall.reset();
                return;
            }
            if (stall.update(angle, lastPower, dtSec, guard.stallSec, guard.stallMinMoveDeg, guard.stallMinPower)) {
                latched = GuardStatus.STALE_NO_MOTION;
            }
        }

        private double clampedTarget() {
            if (!finite(targetDeg) || !finite(minDeg) || !finite(maxDeg) || minDeg > maxDeg) {
                return Double.NaN;
            }
            return Math.max(minDeg, Math.min(maxDeg, targetDeg));
        }

        private double refuse() {
            controller.reset();
            send(0.0);
            return 0.0;
        }

        private void clearGuard() {
            latched = GuardStatus.OK;
            runaway.reset();
            stall.reset();
        }

        public GuardStatus getGuardStatus() {
            if (!guard.isValid()) return GuardStatus.THRESHOLDS_UNSET;
            return latched;
        }

        /** Reads the encoder only, no power: safe in init_loop (G403). */
        public void observe() {
            tracker.update(source.readRawDegrees());
        }

        public void stop() {
            controller.reset();
            send(0.0);
        }

        /** The turret must physically be at knownDeg. Clears a safety trip. False if the encoder can't be read. */
        public boolean home(double knownDeg) {
            tracker.update(source.readRawDegrees());
            if (!tracker.lastReadingValid()) return false;
            tracker.setHome(knownDeg);
            controller.reset();
            clearGuard();
            return true;
        }

        public TurretEncoderTracker.Snapshot snapshot() {
            return tracker.snapshot();
        }

        /** Like home(), from a snapshot. toleranceDeg is in encoder degrees. */
        public boolean restore(TurretEncoderTracker.Snapshot snap, double toleranceDeg) {
            boolean ok = tracker.restoreFrom(snap, source.readRawDegrees(), toleranceDeg);
            if (ok) {
                controller.reset();
                clearGuard();
            }
            return ok;
        }

        public boolean isHomed() { return tracker.isHomed(); }

        public double getAngleDeg() { return tracker.getTurretAngleDeg(); }

        public double getTargetDeg() { return targetDeg; }

        public double getLastPower() { return lastPower; }

        private void send(double power) {
            lastPower = power;
            output.setPower(power);
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: HARDWARE
    // ════════════════════════════════════════════════════════════════════════

    /**
     * 2 Axon servos in continuous mode, same power, plus an absolute encoder.
     * init() sends no power (G403) and always starts unhomed.
     */
    public static final class TurretServos {
        // All values below are UNVERIFIED placeholders. NaN = unset = the turret will not move.
        public static final String[] SERVO_NAMES = { "turretServoA", "turretServoB" };
        public static final String ENCODER_NAME = "turretAbsEncoder";
        /** + power must increase the angle (CCW). Find each with Tune: V2 Turret Test; mirrored servos may need opposite ones. */
        public static final DcMotorSimple.Direction[] SERVO_DIRECTIONS = {
                DcMotorSimple.Direction.FORWARD,
                DcMotorSimple.Direction.FORWARD
        };

        public static final double RATIO = TurretEncoderTracker.DEFAULT_RATIO;
        public static final int ENCODER_SIGN = 1;

        // Turret degrees.
        public static final double MIN_DEG = Double.NaN;
        public static final double MAX_DEG = Double.NaN;

        // Pivot offset from the Pinpoint tracking point, inches: forward +, left +.
        public static final double PIVOT_FORWARD_IN = Double.NaN;
        public static final double PIVOT_LEFT_IN    = Double.NaN;

        // Not tuned; 0 = no output.
        public static final double KP = 0.0;
        public static final double KD = 0.0;
        public static final double MAX_POWER = 0.0;

        // Safety stops: any NaN = no motion. Each must be larger than normal overshoot.
        /** Degrees moved against the power. */
        public static final double RUNAWAY_OPPOSITE_DEG = Double.NaN;
        /** Degrees the error may grow. */
        public static final double RUNAWAY_ERROR_GROWTH_DEG = Double.NaN;
        /** Seconds pushing without moving STALL_MIN_MOVE_DEG. */
        public static final double STALL_SEC = Double.NaN;
        public static final double STALL_MIN_MOVE_DEG = Double.NaN;
        /** Below this power there is no stall check. */
        public static final double STALL_MIN_POWER = Double.NaN;
        /** Optional: no stall check this close to the target, degrees. */
        public static final double SETTLED_DEADBAND_DEG = Double.NaN;

        public static final TurretServos INSTANCE = new TurretServos();
        private TurretServos() {}

        private CRServo[] servos;
        private TurretLoop loop;
        private long lastNanos = 0;

        /** No power. Old hardware is dropped first, so a failed init can't command it. */
        public void init(HardwareMap hardwareMap) {
            servos = null;
            loop = null;
            lastNanos = 0;
            if (SERVO_DIRECTIONS.length != SERVO_NAMES.length) {
                throw new IllegalStateException("SERVO_DIRECTIONS needs one entry per SERVO_NAMES entry ("
                        + SERVO_NAMES.length + "), has " + SERVO_DIRECTIONS.length);
            }
            CRServo[] s = new CRServo[SERVO_NAMES.length];
            for (int i = 0; i < s.length; i++) {
                s[i] = hardwareMap.get(CRServo.class, SERVO_NAMES[i]);
                s[i].setDirection(SERVO_DIRECTIONS[i]);
            }
            servos = s;

            // ASSUMES ANALOG. For another sensor, swap in a different RawAngleSource here.
            AnalogTurretEncoder encoder =
                    new AnalogTurretEncoder(hardwareMap.get(AnalogInput.class, ENCODER_NAME));

            loop = new TurretLoop(
                    encoder,
                    new TurretEncoderTracker(RATIO, ENCODER_SIGN),
                    new TurretController(KP, KD, MAX_POWER),
                    this::setAllServos,
                    new GuardConfig(RUNAWAY_OPPOSITE_DEG, RUNAWAY_ERROR_GROWTH_DEG,
                            STALL_SEC, STALL_MIN_MOVE_DEG, STALL_MIN_POWER,
                            SETTLED_DEADBAND_DEG));
            loop.setLimits(MIN_DEG, MAX_DEG);
            lastNanos = 0;
        }

        public void periodic() {
            if (loop == null) return;
            long now = System.nanoTime();
            double dt = (lastNanos == 0) ? 0.0 : (now - lastNanos) / 1e9;
            lastNanos = now;
            loop.update(dt);
        }

        /** Reads the encoder, no power: safe in init_loop (G403). */
        public void observe() {
            if (loop != null) loop.observe();
        }

        public void stop() {
            if (loop != null) loop.stop();
        }

        /** The turret must physically be at knownDeg. */
        public boolean home(double knownDeg) {
            return loop != null && loop.home(knownDeg);
        }

        public void setTargetDeg(double deg) {
            if (loop != null) loop.setTargetDeg(deg);
        }

        public boolean isHomed() {
            return loop != null && loop.isHomed();
        }

        public double getAngleDeg() {
            return loop == null ? Double.NaN : loop.getAngleDeg();
        }

        public double getLastPower() {
            return loop == null ? 0.0 : loop.getLastPower();
        }

        /** Null before init(). */
        public GuardStatus getGuardStatus() {
            return loop == null ? null : loop.getGuardStatus();
        }

        public TurretEncoderTracker.Snapshot snapshot() {
            return loop == null ? TurretEncoderTracker.Snapshot.NONE : loop.snapshot();
        }

        public boolean restore(TurretEncoderTracker.Snapshot snap, double toleranceDeg) {
            return loop != null && loop.restore(snap, toleranceDeg);
        }

        private void setAllServos(double power) {
            for (CRServo s : servos) s.setPower(power);
        }
    }

    /** UNVERIFIED: the V2 encoder type is not confirmed. */
    public static final class AnalogTurretEncoder implements RawAngleSource {
        private final AnalogInput input;

        public AnalogTurretEncoder(AnalogInput input) {
            if (input == null) throw new IllegalArgumentException("input must not be null");
            this.input = input;
        }

        @Override
        public double readRawDegrees() {
            return voltsToDegrees(input.getVoltage(), input.getMaxVoltage());
        }

        public static double voltsToDegrees(double volts, double maxVolts) {
            if (Double.isNaN(maxVolts) || Double.isInfinite(maxVolts) || maxVolts <= 0) return Double.NaN;
            if (Double.isNaN(volts) || Double.isInfinite(volts)) return Double.NaN;
            return volts / maxVolts * 360.0;
        }
    }
}
