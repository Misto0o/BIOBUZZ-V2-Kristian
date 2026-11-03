package org.firstinspires.ftc.teamcode.Utils;

/**
 * Decides where the V2 turret should point this loop (Stage D): pure logic, no hardware,
 * unit-tested on a PC. NOT verified on the robot.
 *
 * Checks run in a fixed order and the first match wins:
 *   1. INTAKE mode                         -> PARKED       (target = HOME_ANGLE_DEG)
 *   2. not homed (or angle not finite)     -> NOT_HOMED    (target = NaN)
 *   3. limits NaN/infinite or min > max    -> LIMITS_UNSET (target = NaN)
 *   4. pivot offset NaN/infinite           -> PIVOT_UNSET  (target = NaN)
 *   5. up CELL point unset, or pose bad    -> NO_TARGET    (target = NaN)
 *   6. aim angle outside the limits        -> UNREACHABLE  (target = nearest limit)
 *   7. otherwise                           -> OK           (target = reachable aim angle)
 *
 * The target point only ever comes from HiveTargets, so it never aims at (0,0) or a guess.
 */
public final class TurretTargetSelector {

    private TurretTargetSelector() {}

    public enum Status { OK, NOT_HOMED, NO_TARGET, LIMITS_UNSET, PIVOT_UNSET, UNREACHABLE, PARKED }

    public static final class Result {
        public final Status status;
        /** Turret degrees (CCW+, 0 = robot forward), or NaN when there is no target. */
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

    /**
     * @param robotX, robotY  field inches (0-144, same frame as Pinpoint)
     * @param robotHeadingDeg Pinpoint heading in degrees
     * @param minDeg, maxDeg  turret software limits (NaN = unset)
     * @param currentDeg      current turret angle (only used when homed)
     * @throws IllegalArgumentException if mode, alliance or hive is null
     */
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
        if (!homed || !isFinite(currentDeg)) {
            return none(Status.NOT_HOMED);
        }
        if (!isFinite(minDeg) || !isFinite(maxDeg) || minDeg > maxDeg) {
            return none(Status.LIMITS_UNSET);
        }
        if (!isFinite(pivotForwardIn) || !isFinite(pivotLeftIn)) {
            return none(Status.PIVOT_UNSET);
        }
        HiveTargets.Target t = hive.getTarget(alliance);
        if (!t.isPresent() || !isFinite(robotX) || !isFinite(robotY) || !isFinite(robotHeadingDeg)) {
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

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
