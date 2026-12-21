// ════════════════════════════════════════════════════════════════════════
// SHOOTER (one file per mechanism, Run 2 consolidation: pure refactor, no behavior change)
//
// Replaces these old files (their code is moved here unchanged, as public static nested classes):
//   - Utils/ShooterLogic.java (all V2 classes) -> Shooter.ShooterLogicV2 (DistanceTable, ShotTables,
//       FlywheelController, HoodSelector, CycleResult, ShotLog, ThresholdCapture)
//   - robot/ShooterHardware.java -> Shooter.ShooterHardware (Flywheel, Hood)
//
// NAME CHANGE: the pure-logic holder is ShooterLogicV2, not ShooterLogic. The legacy robot/Turret.java
// (not edited: Limelight imports it) imports Utils.ShooterLogic.Interpolator, so a class named
// Utils/ShooterLogic.java must stay; it now holds only that legacy Interpolator. Utils/ShooterTables.java
// (legacy tables) stays its own file.
//
// Layout: "SECTION: PURE LOGIC, NO HARDWARE" first, then "SECTION: HARDWARE".
// Search a title in capitals (for example "SHOOTER") to jump between parts.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic;

/**
 * V2 shooter: pure logic (ShooterLogicV2) and hardware (ShooterHardware) in one file.
 */
public final class Shooter {

    /** Not instantiable: a holder for the nested classes below. */
    private Shooter() {}

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: PURE LOGIC, NO HARDWARE
    // No SDK hardware type (com.qualcomm, HardwareMap, DcMotor, Servo, DigitalChannel, ...) may be
    // used from here to the next "SECTION: HARDWARE" line, so this logic stays unit-testable on a PC.
    // Checked by MatchRuleSourceTest.pureLogicSectionsHaveNoHardwareTypes.
    // ════════════════════════════════════════════════════════════════════════

    // ────────────────────────────────────────────────────────────────────────
    // SHOOTER LOGIC V2   (was the V2 part of Utils/ShooterLogic.java, class ShooterLogic)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * V2 shooter logic (Stage F Part 1): flywheel speed control, ready detection and hood selection
     * from distance tables. Pure logic, no hardware, unit-tested on a PC. NOT verified on the robot.
     *
     * Static nested classes: DistanceTable, ShotTables, FlywheelController, HoodSelector.
     * ShotLog (data-collection tuning OpMode) and ThresholdCapture (ball sensor tuning) are nested
     * at the end of this file, followed by the legacy DECODE Interpolator (used only by the legacy
     * robot/Turret.java); each was its own file in Utils/ before the Utils merge. The legacy
     * ShooterTables that fills the Interpolator is its own file again: Utils/ShooterTables.java.
     * Speeds are encoder ticks per second (as the old robot's Turret used). Distances are inches
     * from the turret pivot to the target (TurretSystem.TurretLogic.TurretAiming.TurretAim.distanceToTargetIn).
     * The legacy Interpolator (below), ShooterTables and robot/Turret are NOT used by the V2 classes.
     *
     * Run 2 consolidation (12/2026): this class was Utils/ShooterLogic and is now Shooter.ShooterLogicV2
     * (renamed only because the legacy holder must keep the name). The legacy Interpolator mentioned
     * above stayed in Utils/ShooterLogic.java, where the legacy robot/Turret.java imports it.
     */
    public static final class ShooterLogicV2 {

        /** Not instantiable: static members only. */
        private ShooterLogicV2() {}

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

            /** True if the table has no points. */
            public boolean isEmpty() { return points.isEmpty(); }
            /** Number of points in the table. */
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

            /** Not instantiable: static members only. */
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
         * power (OVERSPEED). Readings differing by more than mismatchTps show ENCODER_MISMATCH (never
         * READY); power is cut only once that lasted mismatchHoldSec (review Run 4; NaN = never cut).
         *
         * Spin-up check (review Run 4): power 1 commanded for spinupTimeoutSec while the faster reading
         * stays <= minSpinupTps (both encoders dead: nothing else would ever cut power) gives power 0 and
         * ENCODER_DEAD, latched until the mode leaves SHOOT.
         *
         * Status priority (first match wins):
         *   NOT_SHOOT_MODE (also clears the ENCODER_DEAD latch), ENCODER_DEAD (latched: power 0, target
         *   NaN), TABLE_EMPTY (no data at all: always off), NO_TARGET_DISTANCE (distance
         *   unknown and fallbackTps NaN; with fallbackTps set, it is the target instead),
         *   CONFIG_UNSET (band, maxTps, minSpinupTps or spinupTimeoutSec unset: power 0),
         *   TARGET_ABOVE_MAX (target > maxTps: power 0),
         *   SPINNING_UP (both readings NaN: power 0), ENCODER_MISMATCH (one reading NaN: power 0),
         *   OVERSPEED (a reading > maxTps: power 0), ENCODER_MISMATCH (|v1 - v2| > mismatchTps for at
         *   least mismatchHoldSec: power 0, not latched), then bang-bang on the faster reading,
         *   ENCODER_DEAD (spin-up timeout: power 0, latches), ENCODER_MISMATCH (mismatch shorter than
         *   the hold, or hold NaN: bang-bang power, not READY), then CONFIG_UNSET (ready settings or mismatchTps unset: runs, never READY), SPINNING_UP or READY.
         */
        public static final class FlywheelController {

            /** Flywheel status: why the flywheel is off, spinning up or ready. */
            public enum Status {
                /** Mode is not SHOOT: flywheel off. */
                NOT_SHOOT_MODE,
                /** No valid distance to the target and no fallbackTps: flywheel off. */
                NO_TARGET_DISTANCE,
                /** Speed table has no points: flywheel off. */
                TABLE_EMPTY,
                /**
                 * A Config value is NaN: off if the band, maxTps, minSpinupTps or spinupTimeoutSec is
                 * unset; runs but never READY if a ready setting or mismatchTps is unset.
                 */
                CONFIG_UNSET,
                /** Target speed is above maxTps (table or fallback value too high): flywheel off. */
                TARGET_ABOVE_MAX,
                /** A speed reading is above maxTps: power 0 this loop. */
                OVERSPEED,
                /**
                 * One reading is NaN (power 0 this loop), or they differ by more than mismatchTps: not
                 * READY; power 0 only once the difference lasted mismatchHoldSec (review Run 4).
                 */
                ENCODER_MISMATCH,
                /**
                 * Review Run 4: power 1 was commanded for spinupTimeoutSec and neither reading rose above
                 * minSpinupTps (both encoders dead or unplugged, or the wheel is jammed). Power 0,
                 * LATCHED until the mode leaves SHOOT.
                 */
                ENCODER_DEAD,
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
                /**
                 * Spin-up check (review Run 4), ticks/s: while power 1 is commanded, the FASTER reading
                 * must rise above this within spinupTimeoutSec, else power 0 and ENCODER_DEAD (latched
                 * until SHOOT is left). Keep it well below the lowest table / fallback speed.
                 * NaN = the flywheel refuses to run (power 0, CONFIG_UNSET).
                 */
                public double minSpinupTps = Double.NaN;
                /** Spin-up check time limit, seconds (> 0). NaN = the flywheel refuses to run (CONFIG_UNSET). */
                public double spinupTimeoutSec = Double.NaN;
                /**
                 * Mismatch hold (review Run 4), seconds (>= 0): |v1 - v2| > mismatchTps must persist this
                 * long before power is cut. Shorter mismatches (spin-up transients) only show
                 * ENCODER_MISMATCH and block READY. Never latched. 0 = cut on the first mismatch loop.
                 * NaN = never cut (status only: ENCODER_MISMATCH, not READY, bang-bang keeps running).
                 */
                public double mismatchHoldSec = Double.NaN;
            }

            /** Flywheel output for one loop: status, target speed, power, ready and fallback flags. */
            public static final class Output {
                public final Status status;
                /** Target speed, ticks/s, or NaN when there is none. */
                public final double targetTps;
                /** 0 or 1. */
                public final double power;
                public final boolean ready;
                /** True when the target is fallbackTps because the distance is unknown. */
                public final boolean usingFallback;

                /** Builds one loop's flywheel output. */
                Output(Status status, double targetTps, double power, boolean ready, boolean usingFallback) {
                    this.status = status;
                    this.targetTps = targetTps;
                    this.power = power;
                    this.ready = ready;
                    this.usingFallback = usingFallback;
                }

                /** Short text for telemetry and test messages. */
                @Override
                public String toString() {
                    return "Output{" + status + ", target=" + targetTps + ", power=" + power + ", ready=" + ready
                            + (usingFallback ? ", fallback" : "") + "}";
                }
            }

            private final double band, readyTol, dropTol, holdSec, fallbackTps, maxTps, mismatchTps;
            private final double minSpinupTps, spinupTimeoutSec, mismatchHoldSec;
            private final DistanceTable speedTable;
            /** Start of the current mismatch (NaN = readings agree or not checked). Review Run 4. */
            private double mismatchSince = Double.NaN;

            private double lastPower = 0;
            private boolean ready = false;
            private double inBandSince = Double.NaN;
            /** Start of the current run of "power 1 and faster reading <= minSpinupTps" (NaN = none). */
            private double spinupSince = Double.NaN;
            /** ENCODER_DEAD latch (review Run 4); cleared only when the mode leaves SHOOT. */
            private boolean deadLatched = false;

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
                minSpinupTps = checkPositive(c.minSpinupTps, "minSpinupTps");
                spinupTimeoutSec = checkPositive(c.spinupTimeoutSec, "spinupTimeoutSec");
                if (!Double.isNaN(c.mismatchHoldSec) && (Double.isInfinite(c.mismatchHoldSec) || c.mismatchHoldSec < 0)) {
                    throw new IllegalArgumentException("mismatchHoldSec must be NaN (never cut) or finite >= 0, got "
                            + c.mismatchHoldSec);
                }
                mismatchHoldSec = c.mismatchHoldSec;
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

                if (mode != RobotMode.SHOOT) {
                    deadLatched = false; // the only way to clear ENCODER_DEAD (review Run 4)
                    return off(Status.NOT_SHOOT_MODE, Double.NaN, false);
                }
                if (deadLatched) return off(Status.ENCODER_DEAD, Double.NaN, false);
                if (speedTable.isEmpty()) return off(Status.TABLE_EMPTY, Double.NaN, false); // before get()
                boolean fb = !isFinite(distanceIn);
                if (fb && Double.isNaN(fallbackTps)) return off(Status.NO_TARGET_DISTANCE, Double.NaN, false);
                double target = fb ? fallbackTps : speedTable.get(distanceIn);
                if (Double.isNaN(band) || Double.isNaN(maxTps)
                        || Double.isNaN(minSpinupTps) || Double.isNaN(spinupTimeoutSec)) {
                    return off(Status.CONFIG_UNSET, target, fb);
                }
                if (!(target <= maxTps)) return off(Status.TARGET_ABOVE_MAX, target, fb);

                boolean ok1 = isFinite(tps1), ok2 = isFinite(tps2);
                if (!ok1 && !ok2) return off(Status.SPINNING_UP, target, fb);
                if (!ok1 || !ok2) return off(Status.ENCODER_MISMATCH, target, fb); // can't check one motor
                double fast = Math.max(tps1, tps2);
                // Mismatch timer (review Run 4): tracked on every loop with two valid readings.
                boolean mismatch = !Double.isNaN(mismatchTps) && Math.abs(tps1 - tps2) > mismatchTps;
                if (!mismatch) mismatchSince = Double.NaN;
                else if (Double.isNaN(mismatchSince)) mismatchSince = nowSec;
                if (fast > maxTps) return cut(Status.OVERSPEED, target, fb);
                if (mismatch && !Double.isNaN(mismatchHoldSec) && nowSec - mismatchSince >= mismatchHoldSec) {
                    return cut(Status.ENCODER_MISMATCH, target, fb); // persisted: power 0, re-checked every loop
                }

                // Bang-bang (old robot style) on the FASTER reading: a low or dead reading can't raise power.
                if (fast < target - band) lastPower = 1;
                else if (fast > target + band) lastPower = 0;

                // Spin-up check (review Run 4): power 1 for spinupTimeoutSec with the FASTER reading
                // never above minSpinupTps = both encoders dead (or the wheel jammed). Latch until SHOOT is left.
                if (lastPower > 0 && fast <= minSpinupTps) {
                    if (Double.isNaN(spinupSince)) spinupSince = nowSec;
                    if (nowSec - spinupSince >= spinupTimeoutSec) {
                        deadLatched = true;
                        return off(Status.ENCODER_DEAD, target, fb);
                    }
                } else {
                    spinupSince = Double.NaN;
                }

                // Mismatch not (yet) persisted for mismatchHoldSec, or hold NaN: status only. Bang-bang
                // keeps running on the faster reading; never READY while the readings disagree.
                if (mismatch) {
                    ready = false;
                    inBandSince = Double.NaN;
                    return new Output(Status.ENCODER_MISMATCH, target, lastPower, false, fb);
                }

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

            /** True when the flywheel is at speed. */
            public boolean isReady() { return ready; }

            /** True while ENCODER_DEAD is latched (review Run 4); cleared when the mode leaves SHOOT. */
            public boolean isEncoderDeadLatched() { return deadLatched; }

            /** Power 0 and forget the mismatch timer (no two valid readings this loop, or not running). */
            private Output off(Status s, double target, boolean fb) {
                mismatchSince = Double.NaN;
                return cut(s, target, fb);
            }

            /** Power 0, keeping the mismatch timer (OVERSPEED and the mismatch cut: readings were valid). */
            private Output cut(Status s, double target, boolean fb) {
                lastPower = 0;
                spinupSince = Double.NaN; // power 0 = nothing commanded: the spin-up run restarts
                ready = false;
                inBandSince = Double.NaN;
                return new Output(s, target, 0, false, fb);
            }

            /** Checks a value: NaN (unset) or finite > 0. */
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

            /** Hood status: why a hood position is (or is not) sent. */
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

            /** Hood result: a status and the servo position (NaN = send nothing). */
            public static final class Result {
                public final Status status;
                /** Servo position 0-1, or NaN = send nothing. */
                public final double position;

                /** Builds a hood result. */
                private Result(Status status, double position) {
                    this.status = status;
                    this.position = position;
                }

                /** Short text for telemetry and test messages. */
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

            /** Checks a servo position: NaN (unset) or within 0-1. */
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

            /** Builds one shooter cycle's combined result. */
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

        /** True if v is neither NaN nor infinite. */
        private static boolean isFinite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }

        // ════════════════════════════════════════════════════════════════════════
        // SHOT LOG   (was Utils/ShotLog.java)
        // ════════════════════════════════════════════════════════════════════════

        // Moved out of ShooterLogic.java in Stage F5 (no behavior change).
        /**
         * Logged shot points for the data-collection tuning OpMode (Stage F Part 3).
         * Each point is distance (in), flywheel speed (ticks/s) and hood position (0-1). Distances are
         * rounded to 0.1 in; logging the same rounded distance again REPLACES the old point, so the
         * printed lines never hold a duplicate distance (DistanceTable.addPoint would throw on one).
         * Lines are sorted by distance and formatted with Locale.US, ready to paste into ShotTables.
         */
        public static final class ShotLog {

            /** One logged shot point: distance, flywheel speed, hood position. */
            private static final class Point {
                final double distIn, tps, hoodPos;

                /** Builds a logged shot point. */
                Point(double distIn, double tps, double hoodPos) {
                    this.distIn = distIn;
                    this.tps = tps;
                    this.hoodPos = hoodPos;
                }
            }

            private final List<Point> points = new ArrayList<>();   // sorted by distIn
            private final List<Double> order = new ArrayList<>();   // rounded distances, in logging order

            /**
             * Adds a point (distance rounded to 0.1 in).
             * @return true if it replaced a point at the same rounded distance
             * @throws IllegalArgumentException if distIn is not finite or < 0, tps is not finite or <= 0,
             *         or hoodPos is not finite or outside 0-1
             */
            public boolean add(double distIn, double tps, double hoodPos) {
                if (!isFinite(distIn) || distIn < 0) {
                    throw new IllegalArgumentException("distIn must be finite >= 0, got " + distIn);
                }
                if (!isFinite(tps) || tps <= 0) throw new IllegalArgumentException("tps must be finite > 0, got " + tps);
                if (!isFinite(hoodPos) || hoodPos < 0 || hoodPos > 1) {
                    throw new IllegalArgumentException("hoodPos must be within 0-1, got " + hoodPos);
                }
                double d = roundDist(distIn);
                boolean replaced = removeAt(d);
                int i = 0;
                while (i < points.size() && points.get(i).distIn < d) i++;
                points.add(i, new Point(d, tps, hoodPos));
                order.add(d);
                return replaced;
            }

            /** Removes the most recently logged point. @return false if the log is empty */
            public boolean undo() {
                if (order.isEmpty()) return false;
                removeAt(order.get(order.size() - 1));
                return true;
            }

            /** Number of logged points. */
            public int size() { return points.size(); }

            /** "t.addPoint(dist, tps);" lines for ShotTables.loadSpeed, sorted by distance. */
            public List<String> speedLines() {
                List<String> out = new ArrayList<>();
                for (Point p : points) out.add(String.format(java.util.Locale.US, "t.addPoint(%.1f, %.0f);", p.distIn, p.tps));
                return out;
            }

            /** "t.addPoint(dist, hood);" lines for ShotTables.loadHood, sorted by distance. */
            public List<String> hoodLines() {
                List<String> out = new ArrayList<>();
                for (Point p : points) out.add(String.format(java.util.Locale.US, "t.addPoint(%.1f, %.3f);", p.distIn, p.hoodPos));
                return out;
            }

            /** Distance rounded to 0.1 in, as used in the lines. */
            public static double roundDist(double distIn) {
                return Math.round(distIn * 10.0) / 10.0;
            }

            /** Removes the point at exactly distance d; true if one was removed. */
            private boolean removeAt(double d) {
                boolean found = false;
                for (int i = 0; i < points.size(); i++) {
                    if (points.get(i).distIn == d) {
                        points.remove(i);
                        found = true;
                        break;
                    }
                }
                order.remove(Double.valueOf(d));
                return found;
            }

            /** True if v is neither NaN nor infinite. */
            private static boolean isFinite(double v) {
                return !Double.isNaN(v) && !Double.isInfinite(v);
            }
        }

        // ════════════════════════════════════════════════════════════════════════
        // THRESHOLD CAPTURE   (was Utils/ThresholdCapture.java)
        // ════════════════════════════════════════════════════════════════════════

        /**
         * Helps pick a "ball present" distance threshold (Stage E Part 3): pure logic, no hardware,
         * unit-tested on a PC. Used by tuning/V2BallSensorTuning.
         *
         * Collect distance samples with the sensor empty and with a ball present. If every ball
         * reading is below every empty reading, the suggested threshold is the midpoint of the gap.
         * The suggestion is only a starting point (UNVERIFIED); a person decides the real value.
         */
        public static final class ThresholdCapture {

            private double emptyMin = Double.NaN, emptyMax = Double.NaN;
            private double ballMin = Double.NaN, ballMax = Double.NaN;
            private int emptyCount = 0, ballCount = 0;

            /** Adds a sample taken with no ball. NaN/infinite samples are ignored. */
            public void addEmpty(double distIn) {
                if (!isFinite(distIn)) return;
                emptyMin = emptyCount == 0 ? distIn : Math.min(emptyMin, distIn);
                emptyMax = emptyCount == 0 ? distIn : Math.max(emptyMax, distIn);
                emptyCount++;
            }

            /** Adds a sample taken with a ball present. NaN/infinite samples are ignored. */
            public void addBall(double distIn) {
                if (!isFinite(distIn)) return;
                ballMin = ballCount == 0 ? distIn : Math.min(ballMin, distIn);
                ballMax = ballCount == 0 ? distIn : Math.max(ballMax, distIn);
                ballCount++;
            }

            /** Forgets every sample. */
            public void reset() {
                emptyMin = emptyMax = ballMin = ballMax = Double.NaN;
                emptyCount = ballCount = 0;
            }

            /** Smallest empty sample, or NaN. */
            public double getEmptyMin() { return emptyMin; }
            /** Largest empty sample, or NaN. */
            public double getEmptyMax() { return emptyMax; }
            /** Smallest ball sample, or NaN. */
            public double getBallMin() { return ballMin; }
            /** Largest ball sample, or NaN. */
            public double getBallMax() { return ballMax; }
            /** Number of empty samples. */
            public int getEmptyCount() { return emptyCount; }
            /** Number of ball samples. */
            public int getBallCount() { return ballCount; }

            /** True if both sets have samples and the largest ball reading is not below the smallest empty one. */
            public boolean hasOverlap() {
                return emptyCount > 0 && ballCount > 0 && ballMax >= emptyMin;
            }

            /** Midpoint of the gap between ball and empty readings, or NaN (no samples, or overlap). */
            public double suggestThresholdIn() {
                if (emptyCount == 0 || ballCount == 0 || ballMax >= emptyMin) return Double.NaN;
                return (ballMax + emptyMin) / 2.0;
            }

            /** Half the gap (distance from the suggested threshold to either side), or NaN. */
            public double marginIn() {
                if (Double.isNaN(suggestThresholdIn())) return Double.NaN;
                return (emptyMin - ballMax) / 2.0;
            }

            /** True if v is neither NaN nor infinite. */
            private static boolean isFinite(double v) {
                return !Double.isNaN(v) && !Double.isInfinite(v);
            }
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: HARDWARE
    // Hardware wrappers: these talk to the SDK. Compiles; NOT verified on the robot.
    // ════════════════════════════════════════════════════════════════════════

    // ────────────────────────────────────────────────────────────────────────
    // SHOOTER HARDWARE   (was robot/ShooterHardware.java)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * V2 shooter hardware (Stage F Part 2): two flywheel motors and the hood servo.
     * Compiles; NOT verified on hardware. Used by teleop/V2TeleOp and tuning/V2ShooterDataCollection.
     * Control decisions live in Shooter.ShooterLogicV2; these wrappers only send and read.
     * No FTC Dashboard. A missing config never throws: the part reports "not configured".
     */
    public static final class ShooterHardware {

        /** Not instantiable: a holder for the nested classes below. */
        private ShooterHardware() {}

        /**
         * Two flywheel motors (DcMotorEx with encoders). Speed is read from BOTH motors (change from the
         * old robot, which read motor 1 only). Control gets BOTH readings (review Fix 2:
         * FlywheelController controls on the faster one); the average is for telemetry only, because
         * with one dead encoder it reads half the real speed (review R1).
         *
         * Safety:
         * - init() sends power 0 only (G403) and sets FLOAT, directions and RUN_WITHOUT_ENCODER.
         * - If either motor is missing, nothing is ever sent (never one motor alone).
         * - Encoder mismatch beyond MISMATCH_TPS: FlywheelController shows ENCODER_MISMATCH (never READY)
         *   and gives power 0 once it lasted MISMATCH_HOLD_SEC (review Run 4; NaN = never cut, status
         *   only); while MISMATCH_TPS is NaN the flywheel runs but is never READY.
         * - Both encoders dead: power 1 with no reading above MIN_SPINUP_TPS for SPINUP_TIMEOUT_SEC gives
         *   power 0 (ENCODER_DEAD, latched until SHOOT is left); while either is NaN the flywheel refuses
         *   to run (review Run 4).
         */
        public static final class Flywheel {

            // ── Config (ALL UNVERIFIED placeholders) ──
            public static final String MOTOR1_NAME = "shoot1"; // old robot's name
            public static final String MOTOR2_NAME = "shoot2"; // old robot's name
            /** Same effect as the old robot's -power on motor 1. One constant per motor, no sign tricks. */
            public static final DcMotorSimple.Direction MOTOR1_DIRECTION = DcMotorSimple.Direction.REVERSE;
            /** Same effect as the old robot's +power on motor 2. */
            public static final DcMotorSimple.Direction MOTOR2_DIRECTION = DcMotorSimple.Direction.FORWARD;
            /** Encoder ticks per flywheel revolution; telemetry RPM only. NaN = RPM shows NaN. */
            public static final double TICKS_PER_REV = Double.NaN;
            /**
             * Max allowed |v1 - v2|, ticks/s, before the readings are distrusted. REQUIRED (review Fix 2):
             * NaN = the flywheel runs but is never READY in V2TeleOp. UNVERIFIED; the Mechanism Test
             * FLYWHEEL step 2 shows the largest difference seen.
             */
            public static final double MISMATCH_TPS = Double.NaN;
            /**
             * Spin-up check (review Run 4), ticks/s: with power 1, the faster encoder must read above this
             * within SPINUP_TIMEOUT_SEC, else FlywheelController gives power 0 and ENCODER_DEAD (latched
             * until SHOOT is left). Catches BOTH encoders dead. Keep it well below the lowest table /
             * fallback speed. REQUIRED: NaN = the flywheel refuses to run (CONFIG_UNSET). UNVERIFIED.
             */
            public static final double MIN_SPINUP_TPS = Double.NaN;
            /**
             * Mismatch hold (review Run 4), seconds (>= 0): a difference beyond MISMATCH_TPS must last
             * this long before power is cut (longer than the spin-up transient). Not latched.
             * NaN = never cut (status ENCODER_MISMATCH and never READY only). UNVERIFIED.
             */
            public static final double MISMATCH_HOLD_SEC = Double.NaN;
            /**
             * Spin-up check time limit, seconds (> 0). Longer than the slowest healthy time to pass
             * MIN_SPINUP_TPS (low battery). REQUIRED: NaN = the flywheel refuses to run. UNVERIFIED.
             */
            public static final double SPINUP_TIMEOUT_SEC = Double.NaN;

            public static final Flywheel INSTANCE = new Flywheel();
            /** Singleton constructor: use INSTANCE. */
            private Flywheel() {}

            private DcMotorEx m1, m2;
            private boolean configured = false;
            private String error = "";
            private double v1 = Double.NaN, v2 = Double.NaN, measured = Double.NaN;
            private double signed1 = Double.NaN, signed2 = Double.NaN; // before Math.abs (bring-up check only)
            private double lastPower = 0;

            /** Gets both motors; never throws for a missing one. Sends power 0 only (G403). */
            public void init(HardwareMap hardwareMap) {
                configured = false;
                error = "";
                m1 = null;
                m2 = null;
                v1 = v2 = measured = Double.NaN;
                signed1 = signed2 = Double.NaN;
                lastPower = 0;
                try {
                    DcMotorEx a = hardwareMap.get(DcMotorEx.class, MOTOR1_NAME);
                    DcMotorEx b = hardwareMap.get(DcMotorEx.class, MOTOR2_NAME);
                    for (DcMotorEx m : new DcMotorEx[] { a, b }) {
                        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // as the old robot
                        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // direct power; encoder still read
                    }
                    a.setDirection(MOTOR1_DIRECTION);
                    b.setDirection(MOTOR2_DIRECTION);
                    a.setPower(0);
                    b.setPower(0);
                    m1 = a;
                    m2 = b;
                    configured = true;
                } catch (RuntimeException e) {
                    error = String.valueOf(e.getMessage());
                }
            }

            /** Reads both encoder speeds once per loop. NaN if not configured. */
            public void update() {
                if (!configured) {
                    v1 = v2 = measured = Double.NaN;
                    signed1 = signed2 = Double.NaN;
                    return;
                }
                signed1 = m1.getVelocity();
                signed2 = m2.getVelocity();
                v1 = Math.abs(signed1);
                v2 = Math.abs(signed2);
                measured = measuredTps(v1, v2, MISMATCH_TPS);
            }

            /** Sends power 0..1 to both motors (directions handle the sign). Nothing if not configured. */
            public void setPower(double p) {
                double out = powerFor(p);
                if (!configured) return;
                m1.setPower(out);
                m2.setPower(out);
                lastPower = out;
            }

            /** Stop: sends power 0 to both flywheel motors. */
            public void stop() { setPower(0); }

            /** Configured: true if both flywheel motors were found. */
            public boolean isConfigured() { return configured; }
            /** Error: why the flywheel is not configured, or empty. */
            public String getError() { return error; }
            /** Motor 1 speed: ticks per second (no sign). */
            public double getVelocity1Tps() { return v1; }
            /** Motor 2 speed: ticks per second (no sign). */
            public double getVelocity2Tps() { return v2; }
            /**
             * Motor 1 / 2 speed WITH its sign (getVelocity() before Math.abs), NaN if not configured.
             * Only for the bring-up direction check (tuning/V2MechanismTest); control uses the values above.
             */
            public double getSignedVelocity1Tps() { return signed1; }
            /** Motor 2 signed speed: see getSignedVelocity1Tps(). */
            public double getSignedVelocity2Tps() { return signed2; }
            /**
             * Average of both, or NaN (not configured, or encoder mismatch). TELEMETRY ONLY: never use it
             * for control or a speed cap (one dead encoder halves it, review R1). Use getFasterTps().
             */
            public double getMeasuredTps() { return measured; }
            /** The faster of the two readings (review Fix 2), for speed caps; NaN if not configured. */
            public double getFasterTps() { return fasterTps(v1, v2); }
            /** True when both readings exist but differ by more than MISMATCH_TPS. */
            public boolean isMismatch() { return isMismatch(v1, v2, MISMATCH_TPS); }
            /** RPM: the measured average speed in revolutions per minute. */
            public double getRpm() { return rpm(measured, TICKS_PER_REV); }
            /** Last power: the power last sent to the flywheel. */
            public double getLastPower() { return lastPower; }

            /** Pure: average of v1 and v2; NaN if either is NaN or they differ by more than mismatchTps. */
            public static double measuredTps(double v1, double v2, double mismatchTps) {
                if (Double.isNaN(v1) || Double.isNaN(v2)) return Double.NaN;
                if (isMismatch(v1, v2, mismatchTps)) return Double.NaN;
                return (v1 + v2) / 2.0;
            }

            /**
             * Pure: the faster of v1 and v2 (review Fix 2). One NaN reading = the other one; both NaN = NaN.
             * A dead encoder (reading 0) can't lower it, so a cap on it can't be fooled.
             */
            public static double fasterTps(double v1, double v2) {
                if (Double.isNaN(v1)) return v2;
                if (Double.isNaN(v2)) return v1;
                return Math.max(v1, v2);
            }

            /** Pure: mismatch check; false if mismatchTps is NaN (disabled) or a reading is NaN. */
            public static boolean isMismatch(double v1, double v2, double mismatchTps) {
                if (Double.isNaN(mismatchTps) || Double.isNaN(v1) || Double.isNaN(v2)) return false;
                return Math.abs(v1 - v2) > mismatchTps;
            }

            /**
             * Pure: the power to send. NaN gives 0.
             * @throws IllegalArgumentException if p is outside 0..1
             */
            public static double powerFor(double p) {
                if (Double.isNaN(p)) return 0;
                if (p < 0 || p > 1) throw new IllegalArgumentException("power must be 0..1, got " + p);
                return p;
            }

            /** Pure: ticks/s to RPM; NaN if either is NaN or ticksPerRev <= 0. */
            public static double rpm(double tps, double ticksPerRev) {
                if (Double.isNaN(tps) || Double.isNaN(ticksPerRev) || ticksPerRev <= 0) return Double.NaN;
                return tps * 60.0 / ticksPerRev;
            }
        }

        /**
         * Hood servo. Plain Servo: no position feedback, so the code cannot detect the gear hard stop.
         * MIN_POS / MAX_POS are the only protection and must be measured INSIDE the gear-contact range,
         * with margin from the hard stop.
         *
         * Safety:
         * - init() sends NO position (G403). The OpMode must not call command() in init / init_loop,
         *   so the first hood command is sent on Start.
         * - While MIN_POS or MAX_POS is NaN, nothing is ever sent.
         * - Every command is clamped to [MIN_POS, MAX_POS] here as well (second guard after HoodSelector).
         */
        public static final class Hood {

            // ── Config (ALL UNVERIFIED placeholders) ──
            public static final String NAME = "hood"; // old robot's name
            /** Servo limits inside the gear-contact range. NaN = unset = nothing sent. */
            public static final double MIN_POS = Double.NaN;
            public static final double MAX_POS = Double.NaN;

            public static final Hood INSTANCE = new Hood();
            /** Singleton constructor: use INSTANCE. */
            private Hood() {}

            private Servo servo;
            private String error = "";
            private double lastPos = Double.NaN;

            /** Gets the servo; sends no position. Never throws for a missing servo. */
            public void init(HardwareMap hardwareMap) {
                servo = null;
                error = "";
                lastPos = Double.NaN;
                try {
                    servo = hardwareMap.get(Servo.class, NAME);
                } catch (RuntimeException e) {
                    error = String.valueOf(e.getMessage());
                }
            }

            /** Servo found and both limits set. */
            public boolean isConfigured() {
                return servo != null && !Double.isNaN(MIN_POS) && !Double.isNaN(MAX_POS);
            }

            /** Sends the clamped position if configured and pos is not NaN, and only when it changes. */
            public void command(double pos) {
                if (!isConfigured()) return;
                double p = positionFor(pos, MIN_POS, MAX_POS);
                if (Double.isNaN(p) || p == lastPos) return;
                servo.setPosition(p);
                lastPos = p;
            }

            /** Present: true if the hood servo was found in the config. */
            public boolean isPresent() { return servo != null; }
            /** Error: why the hood servo is missing, or empty. */
            public String getError() { return error; }
            /** Last position actually sent, NaN if none. */
            public double getLastPosition() { return lastPos; }

            /**
             * Pure: pos clamped to [min, max]; NaN if any input is NaN.
             * @throws IllegalArgumentException if min > max
             */
            public static double positionFor(double pos, double min, double max) {
                if (Double.isNaN(pos) || Double.isNaN(min) || Double.isNaN(max)) return Double.NaN;
                if (min > max) throw new IllegalArgumentException("min (" + min + ") > max (" + max + ")");
                return Math.max(min, Math.min(max, pos));
            }
        }
    }
}
