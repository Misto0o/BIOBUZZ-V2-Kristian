package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.ShooterLogic.DistanceTable;
import org.firstinspires.ftc.teamcode.Utils.TurretAiming.HiveTargets;
import org.firstinspires.ftc.teamcode.Utils.TurretAiming.TurretAim;

/**
 * V2 shoot-on-the-move (SOTM) aiming: where to aim, and what distance to use for the flywheel /
 * hood tables, while the robot is driving. Pure logic, no hardware, unit-tested on a PC.
 * NOT verified on the robot and NOT wired into any OpMode.
 *
 * Idea: a ball keeps the robot's velocity when it leaves the shooter. So instead of the real
 * target we aim at a "virtual target" = target - (pivot velocity x ball travel time).
 *
 * Nested: Config, V2Config (production placeholders, all NaN / off), Inputs, Result, Status,
 * TurretFeasibility, VelocityEstimator. No static mutable state: every call gets its inputs.
 *
 * Conventions (same as TurretAim): field inches, heading degrees CCW positive, 0 = +x;
 * pivot offset in the robot frame (forward, left); velocities in the FIELD frame, in/s;
 * angular velocity in deg/s, CCW positive.
 */
public final class MovingShot {

    private MovingShot() {}

    /** Fixed number of refinement passes for the virtual target (an algorithm constant, not a robot value). */
    public static final int ITERATIONS = 5;

    public enum Status {
        /** Enable flag off: static aim. */
        DISABLED,
        /** Pose, pivot offset or target is NaN / unset: there is NO aim at all (aim and distances NaN). */
        NO_STATIC_AIM,
        /** latencySec or maxSpeedInPerSec is NaN (or invalid): static aim. */
        CONFIG_UNSET,
        /** A velocity input is NaN / infinite: static aim. */
        NO_VELOCITY,
        /** Robot speed is above maxSpeedInPerSec: static aim. */
        TOO_FAST,
        /** Travel-time table is null or has no points: static aim. */
        TABLE_EMPTY,
        /** The table gave a negative or non-finite travel time, or the result was not finite: static aim. */
        BAD_TRAVEL_TIME,
        /** Virtual target in use. */
        OK
    }

    public enum TurretFeasibility {
        /** maxTurretRateDps is NaN: not checked. */
        RATE_UNSET,
        /** No rate could be computed (no aim, no velocity, or the aim point is on the pivot). */
        NO_DATA,
        /** |required turret rate| <= maxTurretRateDps. */
        OK,
        /** The turret would have to turn faster than maxTurretRateDps to stay on the aim point. */
        TOO_FAST
    }

    /** Settings. All UNVERIFIED; NaN = unset = that feature is off. */
    public static final class Config {
        /** Master switch. Default off. */
        public boolean enabled = false;
        /**
         * Seconds between the pose reading and the ball leaving (sensor + loop + turret + feed delay).
         * The pose is predicted this far ahead. NaN = unset = SOTM off. 0 is a valid "no lead".
         */
        public double latencySec = Double.NaN;
        /** Above this robot speed (in/s) SOTM is not used. NaN = unset = SOTM off. */
        public double maxSpeedInPerSec = Double.NaN;
        /** Fastest the turret can turn (deg/s), for the feasibility status only. NaN = not checked. */
        public double maxTurretRateDps = Double.NaN;
    }

    /**
     * Production settings for V2. Everything is a placeholder: SOTM stays off until all are set.
     * The travel-time table is filled the same way as ShotTables (distance in -> seconds).
     */
    public static final class V2Config {
        private V2Config() {}

        /** Default-off switch. Flip only after the values below are measured. */
        public static final boolean ENABLED = false;
        public static final double LATENCY_SEC = Double.NaN;          // UNVERIFIED; NaN = SOTM off
        public static final double MAX_SOTM_SPEED_IN_PER_SEC = Double.NaN; // UNVERIFIED; NaN = SOTM off
        public static final double MAX_TURRET_RATE_DPS = Double.NaN;  // UNVERIFIED; NaN = not checked
        /** Low-pass time constant for VelocityEstimator, seconds. UNVERIFIED; NaN = estimator gives NaN. */
        public static final double VELOCITY_FILTER_TAU_SEC = Double.NaN;

        public static Config create() {
            Config c = new Config();
            c.enabled = ENABLED;
            c.latencySec = LATENCY_SEC;
            c.maxSpeedInPerSec = MAX_SOTM_SPEED_IN_PER_SEC;
            c.maxTurretRateDps = MAX_TURRET_RATE_DPS;
            return c;
        }

        /** Ball travel time (s) by distance (in). Paste lines like: t.addPoint(distIn, seconds); */
        public static void loadTravelTime(DistanceTable t) {
            // Points to be measured on V2. Empty = SOTM off (TABLE_EMPTY).
        }
    }

    /** One loop's inputs. Fill every field each loop. NaN anywhere = static fallback (or no aim). */
    public static final class Inputs {
        public double robotX = Double.NaN, robotY = Double.NaN, headingDeg = Double.NaN;
        /** Field-frame velocity of the tracking point, in/s. */
        public double velXInPerSec = Double.NaN, velYInPerSec = Double.NaN;
        /** Angular velocity, deg/s, CCW positive. */
        public double omegaDps = Double.NaN;
        /** Turret pivot offset from the tracking point, robot frame, inches. */
        public double pivotForwardIn = Double.NaN, pivotLeftIn = Double.NaN;
        /** The real target point (the up CELL), field inches. NaN = no target. */
        public double targetX = Double.NaN, targetY = Double.NaN;

        /** Sets the target from this alliance's up CELL; NaN if that CELL's point is unset. */
        public void setTarget(HiveTargets hive, Aliance alliance) {
            if (hive == null) throw new IllegalArgumentException("hive must not be null");
            HiveTargets.Target t = hive.getTarget(alliance);
            targetX = t.isPresent() ? t.x() : Double.NaN;
            targetY = t.isPresent() ? t.y() : Double.NaN;
        }
    }

    public static final class Result {
        public final Status status;
        /** Point to aim at, field inches: the virtual target when OK, else the real target; NaN if no aim. */
        public final double aimX, aimY;
        /**
         * Distance to use for the flywheel / hood tables, inches: pivot (at the predicted pose) to the
         * virtual target when OK; the plain static distance otherwise; NaN if no aim.
         */
        public final double effectiveDistanceIn;
        /** Static distance (current pose, real target), inches. NaN if no aim. */
        public final double staticDistanceIn;
        /**
         * Turret angle relative to robot forward (TurretAim convention): for the predicted pose and the
         * virtual target when OK, else for the current pose and the real target. NaN if no aim.
         */
        public final double aimAngleDeg;
        /** Travel time used, seconds. NaN unless OK. */
        public final double travelTimeSec;
        /** How far the last refinement pass moved the virtual target, inches (small = converged). NaN unless OK. */
        public final double residualIn;
        /** Turret rate needed to stay on the aim point, deg/s (CCW positive). NaN if unknown. */
        public final double requiredTurretRateDps;
        public final TurretFeasibility feasibility;

        Result(Status status, double aimX, double aimY, double effectiveDistanceIn, double staticDistanceIn,
               double aimAngleDeg, double travelTimeSec, double residualIn,
               double requiredTurretRateDps, TurretFeasibility feasibility) {
            this.status = status;
            this.aimX = aimX;
            this.aimY = aimY;
            this.effectiveDistanceIn = effectiveDistanceIn;
            this.staticDistanceIn = staticDistanceIn;
            this.aimAngleDeg = aimAngleDeg;
            this.travelTimeSec = travelTimeSec;
            this.residualIn = residualIn;
            this.requiredTurretRateDps = requiredTurretRateDps;
            this.feasibility = feasibility;
        }

        /** True only when the virtual target is in use. */
        public boolean usingLead() { return status == Status.OK; }

        @Override
        public String toString() {
            return "Result{" + status + ", aim=(" + aimX + ", " + aimY + "), dist=" + effectiveDistanceIn
                    + ", angle=" + aimAngleDeg + ", T=" + travelTimeSec + ", turret " + feasibility + "}";
        }
    }

    /**
     * Computes the aim for one loop. Never throws for unset / NaN values.
     * Check order (first match wins): NO_STATIC_AIM, DISABLED, CONFIG_UNSET, NO_VELOCITY, TOO_FAST,
     * TABLE_EMPTY, BAD_TRAVEL_TIME, OK. Every status except OK and NO_STATIC_AIM returns the static
     * aim (TurretAim on the current pose and the real target).
     *
     * @param travelTime distance (in) -> ball travel time (s); null or empty = TABLE_EMPTY
     * @throws IllegalArgumentException if in or config is null
     */
    public static Result compute(Inputs in, Config config, DistanceTable travelTime) {
        if (in == null) throw new IllegalArgumentException("inputs must not be null");
        if (config == null) throw new IllegalArgumentException("config must not be null");

        if (!finite(in.robotX) || !finite(in.robotY) || !finite(in.headingDeg)
                || !finite(in.pivotForwardIn) || !finite(in.pivotLeftIn)
                || !finite(in.targetX) || !finite(in.targetY)) {
            return new Result(Status.NO_STATIC_AIM, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN, Double.NaN, feasibility(Double.NaN, config.maxTurretRateDps));
        }
        boolean velOk = finite(in.velXInPerSec) && finite(in.velYInPerSec) && finite(in.omegaDps);

        if (!config.enabled) return staticResult(Status.DISABLED, in, config, velOk);
        if (!finite(config.latencySec) || config.latencySec < 0
                || !finite(config.maxSpeedInPerSec) || config.maxSpeedInPerSec < 0) {
            return staticResult(Status.CONFIG_UNSET, in, config, velOk);
        }
        if (!velOk) return staticResult(Status.NO_VELOCITY, in, config, false);
        if (Math.hypot(in.velXInPerSec, in.velYInPerSec) > config.maxSpeedInPerSec) {
            return staticResult(Status.TOO_FAST, in, config, true);
        }
        if (travelTime == null || travelTime.isEmpty()) return staticResult(Status.TABLE_EMPTY, in, config, true);

        // 1. Latency lead: where the robot will be when the ball actually leaves.
        double L = config.latencySec;
        double px = in.robotX + in.velXInPerSec * L;
        double py = in.robotY + in.velYInPerSec * L;
        double ph = in.headingDeg + in.omegaDps * L;

        // 2. Pivot position and velocity at that pose: v_pivot = v + omega x r.
        double[] pivot = pivotPoint(px, py, ph, in.pivotForwardIn, in.pivotLeftIn);
        double[] pv = pivotVelocity(in.velXInPerSec, in.velYInPerSec, in.omegaDps, ph,
                in.pivotForwardIn, in.pivotLeftIn);

        // 3. Virtual target: the travel time depends on the distance to the virtual target, which
        //    depends on the travel time. Refine a fixed number of times, starting at the real target.
        double ax = in.targetX, ay = in.targetY;
        double t = Double.NaN, residual = Double.NaN;
        for (int i = 0; i < ITERATIONS; i++) {
            double d = Math.hypot(ax - pivot[0], ay - pivot[1]);
            t = travelTime.get(d);
            if (!finite(t) || t < 0) return staticResult(Status.BAD_TRAVEL_TIME, in, config, true);
            double nx = in.targetX - pv[0] * t;
            double ny = in.targetY - pv[1] * t;
            residual = Math.hypot(nx - ax, ny - ay);
            ax = nx;
            ay = ny;
        }
        double dist = TurretAim.distanceToTargetIn(px, py, ph, in.pivotForwardIn, in.pivotLeftIn, ax, ay);
        double angle = TurretAim.aimAngleDeg(px, py, ph, in.pivotForwardIn, in.pivotLeftIn, ax, ay);
        if (!finite(ax) || !finite(ay) || !finite(dist) || !finite(angle)) {
            return staticResult(Status.BAD_TRAVEL_TIME, in, config, true);
        }
        double rate = requiredTurretRateDps(pivot[0], pivot[1], pv[0], pv[1], in.omegaDps, ax, ay);
        return new Result(Status.OK, ax, ay, dist, staticDistance(in), angle, t, residual,
                rate, feasibility(rate, config.maxTurretRateDps));
    }

    private static Result staticResult(Status s, Inputs in, Config config, boolean velOk) {
        double d = staticDistance(in);
        double angle = TurretAim.aimAngleDeg(in.robotX, in.robotY, in.headingDeg,
                in.pivotForwardIn, in.pivotLeftIn, in.targetX, in.targetY);
        double rate = Double.NaN;
        if (velOk) {
            double[] pivot = pivotPoint(in.robotX, in.robotY, in.headingDeg, in.pivotForwardIn, in.pivotLeftIn);
            double[] pv = pivotVelocity(in.velXInPerSec, in.velYInPerSec, in.omegaDps, in.headingDeg,
                    in.pivotForwardIn, in.pivotLeftIn);
            rate = requiredTurretRateDps(pivot[0], pivot[1], pv[0], pv[1], in.omegaDps, in.targetX, in.targetY);
        }
        return new Result(s, in.targetX, in.targetY, d, d, angle, Double.NaN, Double.NaN,
                rate, feasibility(rate, config.maxTurretRateDps));
    }

    private static double staticDistance(Inputs in) {
        return TurretAim.distanceToTargetIn(in.robotX, in.robotY, in.headingDeg,
                in.pivotForwardIn, in.pivotLeftIn, in.targetX, in.targetY);
    }

    /** Pivot position in the field: {x, y}. Same formula as TurretAim. */
    public static double[] pivotPoint(double robotX, double robotY, double headingDeg,
                                      double pivotForwardIn, double pivotLeftIn) {
        double h = Math.toRadians(headingDeg);
        return new double[] {
                robotX + pivotForwardIn * Math.cos(h) - pivotLeftIn * Math.sin(h),
                robotY + pivotForwardIn * Math.sin(h) + pivotLeftIn * Math.cos(h) };
    }

    /**
     * Pivot velocity in the field: v + omega x r, where r is the pivot offset turned into the field
     * frame. For CCW rotation omega (rad/s), omega x r = omega * (-r.y, r.x). Returns {vx, vy} in/s.
     */
    public static double[] pivotVelocity(double velX, double velY, double omegaDps, double headingDeg,
                                         double pivotForwardIn, double pivotLeftIn) {
        double h = Math.toRadians(headingDeg);
        double rx = pivotForwardIn * Math.cos(h) - pivotLeftIn * Math.sin(h);
        double ry = pivotForwardIn * Math.sin(h) + pivotLeftIn * Math.cos(h);
        double w = Math.toRadians(omegaDps);
        return new double[] { velX - w * ry, velY + w * rx };
    }

    /**
     * Turret rate (deg/s, CCW positive, relative to the robot) needed to keep pointing at a fixed aim
     * point while the pivot moves and the robot turns: rate of the field bearing minus the robot's
     * own turn rate. NaN if an input is not finite or the aim point is on the pivot.
     */
    public static double requiredTurretRateDps(double pivotX, double pivotY, double pivotVelX, double pivotVelY,
                                               double omegaDps, double aimX, double aimY) {
        double dx = aimX - pivotX, dy = aimY - pivotY;
        double d2 = dx * dx + dy * dy;
        if (!finite(d2) || d2 <= 0 || !finite(pivotVelX) || !finite(pivotVelY) || !finite(omegaDps)) return Double.NaN;
        // Bearing = atan2(dy, dx); the aim point is fixed, so d(dx)/dt = -pivotVelX, d(dy)/dt = -pivotVelY.
        double bearingRateRad = (dx * (-pivotVelY) - dy * (-pivotVelX)) / d2;
        return Math.toDegrees(bearingRateRad) - omegaDps;
    }

    /** RATE_UNSET if max is NaN / not > 0, NO_DATA if the rate is not finite, else OK or TOO_FAST. */
    public static TurretFeasibility feasibility(double requiredRateDps, double maxTurretRateDps) {
        if (!finite(maxTurretRateDps) || maxTurretRateDps <= 0) return TurretFeasibility.RATE_UNSET;
        if (!finite(requiredRateDps)) return TurretFeasibility.NO_DATA;
        return Math.abs(requiredRateDps) <= maxTurretRateDps ? TurretFeasibility.OK : TurretFeasibility.TOO_FAST;
    }

    /**
     * Velocity from pose samples: finite difference, then a first-order low-pass. NaN-safe.
     * Exists because robot/Pinpoint.java (protected) does not expose the Pinpoint's own velocity.
     *
     * - tauSec (low-pass time constant) is a constructor parameter with no default: NaN = not
     *   configured = every output is NaN (so SOTM reports NO_VELOCITY). 0 = no filtering.
     * - A NaN / infinite sample, or time not moving forward, never produces a velocity: a bad sample
     *   resets the estimator (outputs NaN until two good samples); dt <= 0 keeps the last output.
     * - Heading difference is wrapped, so crossing +/-180 does not give a spike.
     * - Call reset() after any pose jump (e.g. the Dpad Up corner reset), or the jump shows up as a
     *   huge velocity for a while.
     */
    public static final class VelocityEstimator {

        private final double tauSec;
        private boolean hasLast = false, hasVel = false;
        private double lastX, lastY, lastHeadingDeg, lastT;
        private double vx = Double.NaN, vy = Double.NaN, omega = Double.NaN;

        /** @throws IllegalArgumentException if tauSec is negative or infinite (NaN is allowed = unset) */
        public VelocityEstimator(double tauSec) {
            if (!Double.isNaN(tauSec) && (Double.isInfinite(tauSec) || tauSec < 0)) {
                throw new IllegalArgumentException("tauSec must be NaN (unset) or finite >= 0, got " + tauSec);
            }
            this.tauSec = tauSec;
        }

        public boolean isConfigured() { return !Double.isNaN(tauSec); }

        /** Feed one pose sample. Call every loop. */
        public void update(double x, double y, double headingDeg, double nowSec) {
            if (!isConfigured()) return;
            if (!finite(x) || !finite(y) || !finite(headingDeg) || !finite(nowSec)) {
                reset();
                return;
            }
            if (!hasLast) {
                store(x, y, headingDeg, nowSec);
                return;
            }
            double dt = nowSec - lastT;
            if (!(dt > 0)) return; // same or earlier time: no new information
            double rawVx = (x - lastX) / dt;
            double rawVy = (y - lastY) / dt;
            double rawOmega = TurretAim.normalizeDeg(headingDeg - lastHeadingDeg) / dt;
            store(x, y, headingDeg, nowSec);
            if (!finite(rawVx) || !finite(rawVy) || !finite(rawOmega)) return;
            if (!hasVel) {
                vx = rawVx;
                vy = rawVy;
                omega = rawOmega;
                hasVel = true;
                return;
            }
            double a = dt / (tauSec + dt); // tau = 0 -> a = 1 (no filtering)
            vx += a * (rawVx - vx);
            vy += a * (rawVy - vy);
            omega += a * (rawOmega - omega);
        }

        /** Forget everything: outputs are NaN until two good samples. */
        public void reset() {
            hasLast = false;
            hasVel = false;
            vx = vy = omega = Double.NaN;
        }

        /** Field-frame velocity, in/s. NaN until known. */
        public double getVelX() { return vx; }
        public double getVelY() { return vy; }
        /** Angular velocity, deg/s, CCW positive. NaN until known. */
        public double getOmegaDps() { return omega; }
        /** hypot(vx, vy), in/s. NaN until known. */
        public double getSpeed() { return hasVel ? Math.hypot(vx, vy) : Double.NaN; }

        private void store(double x, double y, double headingDeg, double nowSec) {
            lastX = x;
            lastY = y;
            lastHeadingDeg = headingDeg;
            lastT = nowSec;
            hasLast = true;
        }
    }

    static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
