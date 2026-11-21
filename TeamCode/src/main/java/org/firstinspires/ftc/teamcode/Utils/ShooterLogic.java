package org.firstinspires.ftc.teamcode.Utils;

import java.util.ArrayList;
import java.util.List;

/**
 * V2 shooter logic (Stage F Part 1): flywheel speed control, ready detection and hood selection
 * from distance tables. Pure logic, no hardware, unit-tested on a PC. NOT verified on the robot.
 *
 * Static nested classes: DistanceTable, ShotTables, FlywheelController, HoodSelector.
 * (ShotLog, for the data-collection tuning OpMode, is in its own file Utils/ShotLog.java.)
 * Speeds are encoder ticks per second (as the old robot's Turret used). Distances are inches
 * from the turret pivot to the target (Utils/TurretAiming.TurretAim.distanceToTargetIn).
 * The old Utils/ShooterTables, Utils/Interpolator and robot/Turret are NOT used.
 */
public final class ShooterLogic {

    private ShooterLogic() {}

    /**
     * 1D lookup table: distance (inches) to a value. Shared by both alliances.
     * Linear interpolation between the two neighbouring points; clamped to the end values outside
     * the measured range. get() NEVER throws: an empty table or a NaN/infinite distance gives NaN.
     */
    public static final class DistanceTable {

        private final List<double[]> points = new ArrayList<>(); // {distIn, value}, sorted by distIn

        /** @throws IllegalArgumentException if distIn is negative or not finite, value is not finite,
         *  or a point with the same distance already exists */
        public void addPoint(double distIn, double value) {
            if (!isFinite(distIn) || distIn < 0) {
                throw new IllegalArgumentException("distIn must be finite >= 0, got " + distIn);
            }
            if (!isFinite(value)) throw new IllegalArgumentException("value must be finite, got " + value);
            int i = 0;
            while (i < points.size() && points.get(i)[0] < distIn) i++;
            if (i < points.size() && points.get(i)[0] == distIn) {
                throw new IllegalArgumentException("duplicate distance " + distIn);
            }
            points.add(i, new double[] { distIn, value });
        }

        public boolean isEmpty() { return points.isEmpty(); }
        public int size() { return points.size(); }
        /** NaN if empty. */
        public double minDistIn() { return isEmpty() ? Double.NaN : points.get(0)[0]; }
        /** NaN if empty. */
        public double maxDistIn() { return isEmpty() ? Double.NaN : points.get(points.size() - 1)[0]; }

        /** Never throws. NaN if the table is empty or distIn is NaN/infinite. */
        public double get(double distIn) {
            if (points.isEmpty() || !isFinite(distIn)) return Double.NaN;
            double[] first = points.get(0);
            double[] last = points.get(points.size() - 1);
            if (distIn <= first[0]) return first[1];
            if (distIn >= last[0]) return last[1];
            for (int i = 1; i < points.size(); i++) {
                double[] hi = points.get(i);
                if (distIn <= hi[0]) {
                    double[] lo = points.get(i - 1);
                    double f = (distIn - lo[0]) / (hi[0] - lo[0]);
                    return lo[1] + f * (hi[1] - lo[1]);
                }
            }
            return last[1]; // not reached
        }
    }

    /**
     * V2 shot tables, filled from data collected on the V2 robot (Stage F Part 3 prints lines to
     * paste here). Empty until then: the flywheel stays off (TABLE_EMPTY) and the hood gets nothing.
     */
    public static final class ShotTables {

        private ShotTables() {}

        /** Flywheel speed (ticks/s) by distance (in). Paste lines like: t.addPoint(distIn, tps); */
        public static void loadSpeed(DistanceTable t) {
            // Points to be collected on V2.
        }

        /** Hood servo position (0-1) by distance (in). Paste lines like: t.addPoint(distIn, pos); */
        public static void loadHood(DistanceTable t) {
            // Points to be collected on V2.
        }
    }

    /**
     * Flywheel speed control, kept in the old robot's bang-bang style (robot/Turret.periodic):
     * power 1 below target - band, power 0 above target + band, previous power in between.
     * Plus a ready detector: |error| <= readyTol for readyHoldSec makes it READY; it drops only when
     * |error| > dropTol (hysteresis). Power is 0..1; motor directions belong to the hardware wrapper.
     *
     * Two encoders (review Fix 2): the controller takes BOTH motor readings. Bang-bang runs on the
     * FASTER reading, so a dead (0), unplugged or stuck-low encoder can never make it push the healthy
     * motor past the target. READY needs BOTH readings within tolerance. A reading above maxTps cuts
     * power (OVERSPEED). Readings differing by more than mismatchTps cut power (ENCODER_MISMATCH).
     *
     * Status priority (first match wins):
     *   NOT_SHOOT_MODE, TABLE_EMPTY (no data at all: always off), NO_TARGET_DISTANCE (distance
     *   unknown and fallbackTps NaN; with fallbackTps set, it is the target instead),
     *   CONFIG_UNSET (band or maxTps unset: power 0), TARGET_ABOVE_MAX (target > maxTps: power 0),
     *   SPINNING_UP (both readings NaN: power 0), ENCODER_MISMATCH (one reading NaN: power 0),
     *   OVERSPEED (a reading > maxTps: power 0), ENCODER_MISMATCH (|v1 - v2| > mismatchTps: power 0),
     *   then bang-bang on the faster reading with CONFIG_UNSET (ready settings or mismatchTps unset:
     *   runs, never READY), SPINNING_UP or READY.
     */
    public static final class FlywheelController {

        public enum Status {
            /** Mode is not SHOOT: flywheel off. */
            NOT_SHOOT_MODE,
            /** No valid distance to the target and no fallbackTps: flywheel off. */
            NO_TARGET_DISTANCE,
            /** Speed table has no points: flywheel off. */
            TABLE_EMPTY,
            /**
             * A Config value is NaN: off if the band or maxTps is unset; runs but never READY if a
             * ready setting or mismatchTps is unset.
             */
            CONFIG_UNSET,
            /** Target speed is above maxTps (table or fallback value too high): flywheel off. */
            TARGET_ABOVE_MAX,
            /** A speed reading is above maxTps: power 0 this loop. */
            OVERSPEED,
            /** One reading is NaN, or they differ by more than mismatchTps: power 0 this loop. */
            ENCODER_MISMATCH,
            /** Running toward the target (or no speed reading: off), not ready. */
            SPINNING_UP,
            /** Both readings within tolerance for the hold time (and not yet beyond the drop tolerance). */
            READY
        }

        /** All UNVERIFIED placeholders; NaN = unset. */
        public static final class Config {
            /** Bang-bang half band, ticks/s (old robot: threshold = 10, reference only). */
            public double bangBandTps = Double.NaN;
            /** Becomes ready within this error, ticks/s. */
            public double readyTolTps = Double.NaN;
            /** Stops being ready beyond this error, ticks/s. Must be >= readyTolTps. */
            public double dropTolTps = Double.NaN;
            /** Error must stay within readyTolTps this long, seconds. */
            public double readyHoldSec = Double.NaN;
            /** Target when the distance is unknown, ticks/s (Stage F Part 2). NaN = flywheel off. */
            public double fallbackTps = Double.NaN;
            /**
             * Hard overspeed cutoff, ticks/s (review Fix 2). NaN = the flywheel refuses to run
             * (power 0, CONFIG_UNSET). Must be above every table / fallback speed.
             */
            public double maxTps = Double.NaN;
            /**
             * Max allowed |v1 - v2|, ticks/s (review Fix 2). Beyond it: power 0, ENCODER_MISMATCH.
             * NaN = the mismatch can't be checked, so the flywheel runs but is never READY.
             */
            public double mismatchTps = Double.NaN;
        }

        public static final class Output {
            public final Status status;
            /** Target speed, ticks/s, or NaN when there is none. */
            public final double targetTps;
            /** 0 or 1. */
            public final double power;
            public final boolean ready;
            /** True when the target is fallbackTps because the distance is unknown. */
            public final boolean usingFallback;

            Output(Status status, double targetTps, double power, boolean ready, boolean usingFallback) {
                this.status = status;
                this.targetTps = targetTps;
                this.power = power;
                this.ready = ready;
                this.usingFallback = usingFallback;
            }

            @Override
            public String toString() {
                return "Output{" + status + ", target=" + targetTps + ", power=" + power + ", ready=" + ready
                        + (usingFallback ? ", fallback" : "") + "}";
            }
        }

        private final double band, readyTol, dropTol, holdSec, fallbackTps, maxTps, mismatchTps;
        private final DistanceTable speedTable;

        private double lastPower = 0;
        private boolean ready = false;
        private double inBandSince = Double.NaN;

        /**
         * @param speedTable distance (in) to ticks/s; read every update, so it may be filled later
         * @throws IllegalArgumentException if c or speedTable is null, a set value is out of range,
         *         or dropTolTps < readyTolTps
         */
        public FlywheelController(Config c, DistanceTable speedTable) {
            if (c == null) throw new IllegalArgumentException("config must not be null");
            if (speedTable == null) throw new IllegalArgumentException("speedTable must not be null");
            band = checkPositive(c.bangBandTps, "bangBandTps");
            readyTol = checkPositive(c.readyTolTps, "readyTolTps");
            dropTol = checkPositive(c.dropTolTps, "dropTolTps");
            if (!Double.isNaN(c.readyHoldSec) && (Double.isInfinite(c.readyHoldSec) || c.readyHoldSec < 0)) {
                throw new IllegalArgumentException("readyHoldSec must be NaN (unset) or finite >= 0, got "
                        + c.readyHoldSec);
            }
            holdSec = c.readyHoldSec;
            fallbackTps = checkPositive(c.fallbackTps, "fallbackTps");
            maxTps = checkPositive(c.maxTps, "maxTps");
            mismatchTps = checkPositive(c.mismatchTps, "mismatchTps");
            if (!Double.isNaN(readyTol) && !Double.isNaN(dropTol) && dropTol < readyTol) {
                throw new IllegalArgumentException("dropTolTps (" + dropTol + ") < readyTolTps (" + readyTol + ")");
            }
            this.speedTable = speedTable;
        }

        /**
         * One reading used for BOTH motors (a single-encoder flywheel, and the existing unit tests).
         * Same as {@code update(mode, nowSec, distanceIn, measuredTps, measuredTps)}.
         * Do NOT pass the average of two encoders here: that hides a dead encoder (review R1).
         */
        public Output update(RobotMode mode, double nowSec, double distanceIn, double measuredTps) {
            return update(mode, nowSec, distanceIn, measuredTps, measuredTps);
        }

        /**
         * @param distanceIn distance to the target, inches (NaN = none)
         * @param tps1       motor 1 speed, ticks/s, >= 0 (NaN = no reading)
         * @param tps2       motor 2 speed, ticks/s, >= 0 (NaN = no reading)
         * @throws IllegalArgumentException if mode is null or nowSec is not finite
         */
        public Output update(RobotMode mode, double nowSec, double distanceIn, double tps1, double tps2) {
            if (mode == null) throw new IllegalArgumentException("mode must not be null");
            if (!isFinite(nowSec)) throw new IllegalArgumentException("nowSec must be finite, got " + nowSec);

            if (mode != RobotMode.SHOOT) return off(Status.NOT_SHOOT_MODE, Double.NaN, false);
            if (speedTable.isEmpty()) return off(Status.TABLE_EMPTY, Double.NaN, false); // before get()
            boolean fb = !isFinite(distanceIn);
            if (fb && Double.isNaN(fallbackTps)) return off(Status.NO_TARGET_DISTANCE, Double.NaN, false);
            double target = fb ? fallbackTps : speedTable.get(distanceIn);
            if (Double.isNaN(band) || Double.isNaN(maxTps)) return off(Status.CONFIG_UNSET, target, fb);
            if (!(target <= maxTps)) return off(Status.TARGET_ABOVE_MAX, target, fb);

            boolean ok1 = isFinite(tps1), ok2 = isFinite(tps2);
            if (!ok1 && !ok2) return off(Status.SPINNING_UP, target, fb);
            if (!ok1 || !ok2) return off(Status.ENCODER_MISMATCH, target, fb); // can't check one motor
            double fast = Math.max(tps1, tps2);
            if (fast > maxTps) return off(Status.OVERSPEED, target, fb);
            if (!Double.isNaN(mismatchTps) && Math.abs(tps1 - tps2) > mismatchTps) {
                return off(Status.ENCODER_MISMATCH, target, fb);
            }

            // Bang-bang (old robot style) on the FASTER reading: a low or dead reading can't raise power.
            if (fast < target - band) lastPower = 1;
            else if (fast > target + band) lastPower = 0;

            if (Double.isNaN(readyTol) || Double.isNaN(dropTol) || Double.isNaN(holdSec)
                    || Double.isNaN(mismatchTps)) {
                ready = false;
                inBandSince = Double.NaN;
                return new Output(Status.CONFIG_UNSET, target, lastPower, false, fb);
            }

            // READY needs BOTH motors within tolerance: use the larger of the two errors.
            double err = Math.max(Math.abs(tps1 - target), Math.abs(tps2 - target));
            if (ready && err > dropTol) {
                ready = false;
                inBandSince = Double.NaN;
            }
            if (!ready) {
                if (err <= readyTol) {
                    if (Double.isNaN(inBandSince)) inBandSince = nowSec;
                    if (nowSec - inBandSince >= holdSec) ready = true;
                } else {
                    inBandSince = Double.NaN;
                }
            }
            return new Output(ready ? Status.READY : Status.SPINNING_UP, target, lastPower, ready, fb);
        }

        public boolean isReady() { return ready; }

        private Output off(Status s, double target, boolean fb) {
            lastPower = 0;
            ready = false;
            inBandSince = Double.NaN;
            return new Output(s, target, 0, false, fb);
        }

        private static double checkPositive(double v, String name) {
            if (!Double.isNaN(v) && (Double.isInfinite(v) || v <= 0)) {
                throw new IllegalArgumentException(name + " must be NaN (unset) or finite > 0, got " + v);
            }
            return v;
        }
    }

    /**
     * Hood servo position from the hood table, clamped to [minPos, maxPos] (both UNVERIFIED, NaN = unset).
     * NaN position = send nothing (the servo holds its last position). Lookups never throw.
     */
    public static final class HoodSelector {

        public enum Status {
            /** Mode is not SHOOT: send nothing. */
            NOT_SHOOT_MODE,
            /** minPos or maxPos is NaN: send nothing. */
            LIMITS_UNSET,
            /** No valid distance: send nothing. */
            NO_TARGET_DISTANCE,
            /** Hood table has no points: send nothing. */
            TABLE_EMPTY,
            /** Table value inside the limits. */
            OK,
            /** Table value was outside the limits and got clamped. */
            CLAMPED
        }

        public static final class Result {
            public final Status status;
            /** Servo position 0-1, or NaN = send nothing. */
            public final double position;

            private Result(Status status, double position) {
                this.status = status;
                this.position = position;
            }

            @Override
            public String toString() {
                return "Result{" + status + ", position=" + position + "}";
            }
        }

        private final double minPos, maxPos;

        /** @throws IllegalArgumentException if a set limit is outside 0-1 or infinite, or minPos > maxPos */
        public HoodSelector(double minPos, double maxPos) {
            this.minPos = checkPos(minPos, "minPos");
            this.maxPos = checkPos(maxPos, "maxPos");
            if (!Double.isNaN(minPos) && !Double.isNaN(maxPos) && minPos > maxPos) {
                throw new IllegalArgumentException("minPos (" + minPos + ") > maxPos (" + maxPos + ")");
            }
        }

        /** @throws IllegalArgumentException if mode or table is null */
        public Result select(RobotMode mode, double distanceIn, DistanceTable table) {
            if (mode == null) throw new IllegalArgumentException("mode must not be null");
            if (table == null) throw new IllegalArgumentException("table must not be null");
            if (mode != RobotMode.SHOOT) return new Result(Status.NOT_SHOOT_MODE, Double.NaN);
            if (Double.isNaN(minPos) || Double.isNaN(maxPos)) return new Result(Status.LIMITS_UNSET, Double.NaN);
            if (!isFinite(distanceIn)) return new Result(Status.NO_TARGET_DISTANCE, Double.NaN);
            if (table.isEmpty()) return new Result(Status.TABLE_EMPTY, Double.NaN); // checked before get()
            double v = table.get(distanceIn);
            if (v < minPos) return new Result(Status.CLAMPED, minPos);
            if (v > maxPos) return new Result(Status.CLAMPED, maxPos);
            return new Result(Status.OK, v);
        }

        private static double checkPos(double v, String name) {
            if (!Double.isNaN(v) && (Double.isInfinite(v) || v < 0 || v > 1)) {
                throw new IllegalArgumentException(name + " must be NaN (unset) or within 0-1, got " + v);
            }
            return v;
        }
    }

    /** Result of one cycleStep (Stage F5). */
    public static final class CycleResult {
        /** Mode for the next loop (IntakeTransferController's requestedMode). */
        public final RobotMode mode;
        public final IntakeLogic.IntakeTransferController.Output intake;
        /** Null when there is no shooter. */
        public final FlywheelController.Output flywheel;
        /** Power to send to the flywheel: 0 unless the mode is still SHOOT after the intake step. */
        public final double flywheelPower;
        /** Null when there is no shooter. Position NaN = send nothing. */
        public final HoodSelector.Result hood;
        /** The value fed to the gate / transfer this loop. */
        public final boolean shooterReady;

        CycleResult(RobotMode mode, IntakeLogic.IntakeTransferController.Output intake,
                    FlywheelController.Output flywheel, double flywheelPower,
                    HoodSelector.Result hood, boolean shooterReady) {
            this.mode = mode;
            this.intake = intake;
            this.flywheel = flywheel;
            this.flywheelPower = flywheelPower;
            this.hood = hood;
            this.shooterReady = shooterReady;
        }
    }

    /**
     * One V2TeleOp loop of the shooter + intake path, in V2TeleOp's order (Stage F5). V2TeleOp and the
     * cycle test both call this, so the test reproduces the real order:
     *   1. flywheel decision with the current mode -> shooterReady;
     *   2. IntakeTransferController with that shooterReady (may switch SHOOT -> INTAKE);
     *   3. flywheel power = 0 unless the mode is still SHOOT (stops on the switch loop);
     *   4. hood selection with the final mode.
     *
     * @param in the caller fills sensors, gateConfigured and buttons; mode, nowSec and shooterReady
     *           are set here
     * @param flywheel, hood, hoodTable all null (no shooter) or all non-null
     * @throws IllegalArgumentException if mode, in or itc is null, or the shooter parts are mixed
     */
    public static CycleResult cycleStep(RobotMode mode, double nowSec, double distanceIn, double measuredTps,
                                        IntakeLogic.IntakeTransferController.Inputs in,
                                        IntakeLogic.IntakeTransferController itc,
                                        FlywheelController flywheel, HoodSelector hood, DistanceTable hoodTable) {
        return cycleStep(mode, nowSec, distanceIn, measuredTps, measuredTps, in, itc, flywheel, hood, hoodTable);
    }

    /**
     * Same as above with both flywheel encoder readings (review Fix 2). V2TeleOp uses this one.
     * @param tps1, tps2 motor 1 / 2 speed, ticks/s (NaN = no reading)
     */
    public static CycleResult cycleStep(RobotMode mode, double nowSec, double distanceIn, double tps1, double tps2,
                                        IntakeLogic.IntakeTransferController.Inputs in,
                                        IntakeLogic.IntakeTransferController itc,
                                        FlywheelController flywheel, HoodSelector hood, DistanceTable hoodTable) {
        if (mode == null) throw new IllegalArgumentException("mode must not be null");
        if (in == null || itc == null) throw new IllegalArgumentException("in and itc must not be null");
        boolean shooter = flywheel != null;
        if ((hood != null) != shooter || (hoodTable != null) != shooter) {
            throw new IllegalArgumentException("flywheel, hood and hoodTable must be all null or all set");
        }

        FlywheelController.Output fly = shooter ? flywheel.update(mode, nowSec, distanceIn, tps1, tps2) : null;
        boolean ready = fly != null && fly.ready;

        in.mode = mode;
        in.nowSec = nowSec;
        in.shooterReady = ready;
        IntakeLogic.IntakeTransferController.Output io = itc.update(in);
        RobotMode next = io.requestedMode;

        double power = (fly != null && next == RobotMode.SHOOT) ? fly.power : 0;
        HoodSelector.Result h = shooter ? hood.select(next, distanceIn, hoodTable) : null;
        return new CycleResult(next, io, fly, power, h, ready);
    }

    /**
     * Whether the gate / transfer wait for flywheel READY (moved out of V2TeleOp.init() in review
     * Run 3, item 7, unchanged): {@code require && (flywheelConfigured || !feedWithoutShooter)}.
     * With no configured flywheel, feedWithoutShooter true = feed without waiting; false =
     * fail-closed (wait for a READY that never comes; the fire override still works).
     */
    public static boolean requireShooterReady(boolean require, boolean flywheelConfigured,
                                              boolean feedWithoutShooter) {
        return require && (flywheelConfigured || !feedWithoutShooter);
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
