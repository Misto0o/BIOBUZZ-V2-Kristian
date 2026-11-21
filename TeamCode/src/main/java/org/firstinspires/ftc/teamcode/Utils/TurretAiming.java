package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.TurretControl.TurretEncoderTracker;

/**
 * V2 turret aiming: where the turret should point. Pure logic, no hardware, unit-tested
 * on a PC. NOT verified on the robot.
 *
 * Merged file (no behavior change): TurretAim (Stage A), HiveTargets (Stage B),
 * TurretTargetSelector (Stage D), each kept unchanged as a static nested class.
 */
public final class TurretAiming {

    private TurretAiming() {}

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
    public static final class TurretAim {

        private TurretAim() {}

        /** Result of {@link #chooseReachable}. */
        public static final class Choice {
            /** Turret angle to command, degrees (may be outside (-180, 180] if limits allow). */
            public final double angleDeg;
            /**
             * False when no equivalent of the desired angle fits; angleDeg is then the nearest limit,
             * or NaN if the desired angle or a limit is not finite (review R3).
             */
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

        /**
         * Shot distance (Stage F5): turret pivot to this alliance's up CELL, inches. Never throws for
         * unset values: NaN if the CELL point or the pivot offset is unset. Used by V2TeleOp and the
         * shooter tuning OpMode, so both measure distance the same way.
         * @throws IllegalArgumentException if hive or alliance is null
         */
        public static double distanceToUpCellIn(double robotX, double robotY, double robotHeadingDeg,
                                                double pivotForwardIn, double pivotLeftIn,
                                                HiveTargets hive, Aliance alliance) {
            if (hive == null) throw new IllegalArgumentException("hive must not be null");
            HiveTargets.Target t = hive.getTarget(alliance);
            if (!t.isPresent() || Double.isNaN(pivotForwardIn) || Double.isNaN(pivotLeftIn)) return Double.NaN;
            return distanceToTargetIn(robotX, robotY, robotHeadingDeg, pivotForwardIn, pivotLeftIn, t.x(), t.y());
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
         * Candidates are EVERY equivalent desired + k * 360 (any integer k, review Run 3: before,
         * only k = -1, 0, 1, which missed e.g. limits [400, 700] with desired -170 -> 550).
         * Of those inside [minDeg, maxDeg], returns the one closest to currentDeg (reachable = true);
         * ties, or a non-finite currentDeg, go to the smallest |k|, then k > 0 (the old order:
         * desired, desired + 360, desired - 360). If none fits, returns the limit nearest to any
         * equivalent (reachable = false), same tie rule.
         * Non-finite desiredDeg, minDeg or maxDeg: angleDeg NaN, reachable false (review R3).
         *
         * @throws IllegalArgumentException if minDeg > maxDeg
         */
        public static Choice chooseReachable(double desiredDeg, double currentDeg,
                                             double minDeg, double maxDeg) {
            if (minDeg > maxDeg) {
                throw new IllegalArgumentException("minDeg (" + minDeg + ") > maxDeg (" + maxDeg + ")");
            }
            if (!finite(desiredDeg) || !finite(minDeg) || !finite(maxDeg)) {
                return new Choice(Double.NaN, false);
            }
            // kLo = smallest k with desired + k*360 >= min; kHi = largest k with desired + k*360 <= max.
            // One correction step each guards against floating-point rounding in floor / ceil.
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
                    k = clampK(0, kLo, kHi); // smallest |k| in range (0 if it fits, else the end nearest 0)
                }
                return new Choice(equivalent(desiredDeg, k), true);
            }

            // None fits (the range is narrower than one turn and falls between two equivalents):
            // kLo's equivalent is above max, kLo - 1's is below min.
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

        /** Tie rule: smaller |k| first, then the positive one (the old candidate order). */
        private static long preferredK(long a, long b) {
            if (Math.abs(a) != Math.abs(b)) return Math.abs(a) < Math.abs(b) ? a : b;
            return Math.max(a, b);
        }

        private static boolean finite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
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

    /**
     * HIVE target selector for V2 turret aiming (Stage B): pure logic, no hardware,
     * unit-tested on a PC. NOT verified on the robot.
     *
     * Each alliance's HIVE has 2 CELLs (index 0 and 1). Exactly one CELL per HIVE is
     * "up" at a time, and only the up CELL is a legal shot target.
     *
     * Target points start UNSET (explicit flag, never (0,0)). Their V2 field
     * coordinates are UNKNOWN and must be measured; none are hardcoded here.
     * The up CELL is toggled by the driver for now.
     */
    public static final class HiveTargets {

        /** Result of {@link #getTarget}. Check {@link #isPresent()} before reading x/y. */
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

            /** False when the up CELL's point has not been set: there is no target. */
            public boolean isPresent() { return present; }

            /** Which CELL (0 or 1) is up. Valid even when there is no target. */
            public int cell() { return cell; }

            /** @throws IllegalStateException if there is no target */
            public double x() {
                requirePresent();
                return x;
            }

            /** @throws IllegalStateException if there is no target */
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

        // Indexed [alliance][cell]; alliance 0 = BLUE, 1 = RED.
        private final boolean[][] set = new boolean[2][2];
        private final double[][] xs = new double[2][2];
        private final double[][] ys = new double[2][2];

        private final int[] initialUp = new int[2];
        private final int[] up = new int[2];

        /**
         * @param initialUpCellBlue which BLUE CELL (0 or 1) is up at the start
         * @param initialUpCellRed  which RED CELL (0 or 1) is up at the start
         * @throws IllegalArgumentException if either value is not 0 or 1
         */
        public HiveTargets(int initialUpCellBlue, int initialUpCellRed) {
            initialUp[0] = checkCell(initialUpCellBlue);
            initialUp[1] = checkCell(initialUpCellRed);
            reset();
        }

        // ── V2 field setup (Stage F5: moved here from V2TeleOp, shared with the tuning OpMode) ──
        /** Which CELL (0 or 1) of each alliance's HIVE is up at the start. UNVERIFIED placeholders. */
        public static final int V2_INITIAL_UP_CELL_BLUE = 0;
        public static final int V2_INITIAL_UP_CELL_RED  = 0;

        /**
         * The V2 HIVE targets used by V2TeleOp and the shooter tuning OpMode.
         * The 4 CELL target coordinates are UNSET (UNVERIFIED). When measured, add them here:
         *   h.setTarget(Aliance.BLUE, 0, x, y); h.setTarget(Aliance.BLUE, 1, x, y);
         *   h.setTarget(Aliance.RED,  0, x, y); h.setTarget(Aliance.RED,  1, x, y);
         */
        public static HiveTargets createV2() {
            HiveTargets h = new HiveTargets(V2_INITIAL_UP_CELL_BLUE, V2_INITIAL_UP_CELL_RED);
            // CELL points UNSET (UNVERIFIED): none set yet.
            return h;
        }

        /**
         * Sets one CELL's target point in field inches (0-144 frame, same as Pinpoint).
         * @throws IllegalArgumentException if cell is not 0/1 or x/y is NaN or infinite
         */
        public void setTarget(Aliance alliance, int cell, double x, double y) {
            int a = index(alliance);
            int c = checkCell(cell);
            if (!isFinite(x) || !isFinite(y)) {
                throw new IllegalArgumentException("Target coordinates must be finite: x=" + x + ", y=" + y);
            }
            xs[a][c] = x;
            ys[a][c] = y;
            set[a][c] = true;
        }

        /** True if this CELL's point has been set. */
        public boolean isTargetSet(Aliance alliance, int cell) {
            return set[index(alliance)][checkCell(cell)];
        }

        /** Which CELL (0 or 1) is up for this alliance. */
        public int getUpCell(Aliance alliance) {
            return up[index(alliance)];
        }

        /** Flips this alliance's up CELL (e.g. after the HIVE tips). */
        public void toggle(Aliance alliance) {
            int a = index(alliance);
            up[a] = 1 - up[a];
        }

        /** Puts both alliances back to their initial up CELL. Does NOT clear target points. */
        public void reset() {
            up[0] = initialUp[0];
            up[1] = initialUp[1];
        }

        /** The up CELL's point for this alliance, or a "no target" result if that point is unset. */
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

        private static boolean isFinite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }
    }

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
    public static final class TurretTargetSelector {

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
}
