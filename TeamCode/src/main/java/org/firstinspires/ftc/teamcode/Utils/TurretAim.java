package org.firstinspires.ftc.teamcode.Utils;

/**
 * Turret aiming math for V2 (Stage A): pure math, no hardware, unit-tested on a PC.
 * NOT verified on the robot.
 *
 * Conventions:
 * - Field coordinates in inches, 0-144 frame (same as Pinpoint).
 * - Robot heading in degrees, 0 = +x, counter-clockwise positive.
 * - Pivot offset is in the robot frame: forward = robot +x, left = robot +y.
 * - Output turret angle is RELATIVE to robot forward, degrees, counter-clockwise
 *   positive, normalized to (-180, 180].
 *
 * The pivot offset, turret limits and target coordinates are always parameters.
 * Their V2 values are UNKNOWN and must be measured; nothing is hardcoded here.
 * Mapping these angles to the turret encoder/motor belongs to the hardware stage.
 */
public final class TurretAim {

    private TurretAim() {}

    /** Result of {@link #chooseReachable}. */
    public static final class Choice {
        /** Turret angle to command, degrees (may be outside (-180, 180] if limits allow). */
        public final double angleDeg;
        /** False when no equivalent of the desired angle fits; angleDeg is then the nearest limit. */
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

    /**
     * Turret angle relative to robot forward that points the pivot at the target.
     * If the target is exactly on the pivot, atan2(0, 0) = 0, so this returns -heading (normalized).
     *
     * @return degrees, counter-clockwise positive, in (-180, 180]
     */
    public static double aimAngleDeg(double robotX, double robotY, double robotHeadingDeg,
                                     double pivotForwardIn, double pivotLeftIn,
                                     double targetX, double targetY) {
        double h = Math.toRadians(robotHeadingDeg);
        double px = pivotX(robotX, h, pivotForwardIn, pivotLeftIn);
        double py = pivotY(robotY, h, pivotForwardIn, pivotLeftIn);
        double fieldAngleDeg = Math.toDegrees(Math.atan2(targetY - py, targetX - px));
        return normalizeDeg(fieldAngleDeg - robotHeadingDeg);
    }

    /** Straight-line distance in inches from the turret pivot to the target. */
    public static double distanceToTargetIn(double robotX, double robotY, double robotHeadingDeg,
                                            double pivotForwardIn, double pivotLeftIn,
                                            double targetX, double targetY) {
        double h = Math.toRadians(robotHeadingDeg);
        double px = pivotX(robotX, h, pivotForwardIn, pivotLeftIn);
        double py = pivotY(robotY, h, pivotForwardIn, pivotLeftIn);
        return Math.hypot(targetX - px, targetY - py);
    }

    /**
     * Picks a turret angle the turret can physically reach.
     * Candidates are desired, desired + 360 and desired - 360 (in that order for ties).
     * Of those inside [minDeg, maxDeg], returns the one closest to currentDeg (reachable = true).
     * If none fits, returns the limit nearest to any candidate (reachable = false).
     *
     * @throws IllegalArgumentException if minDeg > maxDeg
     */
    public static Choice chooseReachable(double desiredDeg, double currentDeg,
                                         double minDeg, double maxDeg) {
        if (minDeg > maxDeg) {
            throw new IllegalArgumentException("minDeg (" + minDeg + ") > maxDeg (" + maxDeg + ")");
        }
        double[] candidates = { desiredDeg, desiredDeg + 360.0, desiredDeg - 360.0 };

        Double best = null;
        for (double c : candidates) {
            if (c >= minDeg && c <= maxDeg) {
                if (best == null || Math.abs(c - currentDeg) < Math.abs(best - currentDeg)) {
                    best = c;
                }
            }
        }
        if (best != null) {
            return new Choice(best, true);
        }

        double bestLimit = minDeg;
        double bestGap = Double.POSITIVE_INFINITY;
        for (double c : candidates) {
            double limit = (c < minDeg) ? minDeg : maxDeg;
            double gap = Math.abs(c - limit);
            if (gap < bestGap) {
                bestGap = gap;
                bestLimit = limit;
            }
        }
        return new Choice(bestLimit, false);
    }

    /** Normalizes an angle in degrees to (-180, 180]. */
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
