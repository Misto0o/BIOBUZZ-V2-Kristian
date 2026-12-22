// ════════════════════════════════════════════════════════════════════════
// SHOOTER: flywheel and hood. The turret is in V2Turret.java.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.Automation.RobotMode;

import java.util.ArrayList;
import java.util.List;

public final class Shooter {
    private Shooter() {}

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: PURE LOGIC, NO HARDWARE
    // No SDK hardware types here (checked by MatchRuleSourceTest).
    // ════════════════════════════════════════════════════════════════════════

    /** Speeds are encoder ticks/s, distances are inches from the turret pivot to the target. */
    public static final class ShooterLogicV2 {
        private ShooterLogicV2() {}

        /** Distance to value, linear between points, end values outside them. NaN if empty. */
        public static final class DistanceTable {
            private final List<double[]> points = new ArrayList<>(); // {distIn, value}, sorted by distIn

            /** Throws on a duplicate distance. */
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
            public double minDistIn() { return isEmpty() ? Double.NaN : points.get(0)[0]; }
            public double maxDistIn() { return isEmpty() ? Double.NaN : points.get(points.size() - 1)[0]; }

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
                return last[1];
            }
        }

        /** Paste the lines from Tune: V2 Shooter Data here. Empty = flywheel off and hood not moved. */
        public static final class ShotTables {
            private ShotTables() {}

            /** Ticks/s by distance: t.addPoint(distIn, tps); */
            public static void loadSpeed(DistanceTable t) {
            }

            /** Servo position by distance: t.addPoint(distIn, pos); */
            public static void loadHood(DistanceTable t) {
            }
        }

        /**
         * Bang-bang: full power below the target band, off above it. Uses the FASTER encoder, so a dead one can't cause
         * overspeed. READY needs BOTH encoders in tolerance. A NaN setting keeps it off or never READY (see Config).
         */
        public static final class FlywheelController {
            public enum Status {
                NOT_SHOOT_MODE,
                NO_TARGET_DISTANCE,
                TABLE_EMPTY,
                /** A setting is NaN: off, or running but never READY. */
                CONFIG_UNSET,
                /** Table or fallback speed is above maxTps. */
                TARGET_ABOVE_MAX,
                OVERSPEED,
                /** Encoders disagree or one is missing: never READY. */
                ENCODER_MISMATCH,
                /** Full power but no speed reading (encoders dead or wheel jammed). Latched until SHOOT is left. */
                ENCODER_DEAD,
                SPINNING_UP,
                READY
            }

            /** NaN = unset. All UNVERIFIED. */
            public static final class Config {
                /** Half band, ticks/s. */
                public double bangBandTps = Double.NaN;
                /** READY within this error, ticks/s. */
                public double readyTolTps = Double.NaN;
                /** Not READY beyond this error, ticks/s. Must be >= readyTolTps. */
                public double dropTolTps = Double.NaN;
                /** Seconds within tolerance before READY. */
                public double readyHoldSec = Double.NaN;
                /** Speed when the distance is unknown. NaN = off. */
                public double fallbackTps = Double.NaN;
                /** Overspeed cutoff, ticks/s. NaN = flywheel off. */
                public double maxTps = Double.NaN;
                /** Max encoder difference, ticks/s. NaN = never READY. */
                public double mismatchTps = Double.NaN;
                /** At full power the speed must pass this within spinupTimeoutSec. NaN = flywheel off. */
                public double minSpinupTps = Double.NaN;
                /** Seconds. NaN = flywheel off. */
                public double spinupTimeoutSec = Double.NaN;
                /** Seconds a mismatch lasts before power is cut. NaN = never cut. */
                public double mismatchHoldSec = Double.NaN;
            }

            public static final class Output {
                public final Status status;
                public final double targetTps;
                public final double power;
                public final boolean ready;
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
            private final double minSpinupTps, spinupTimeoutSec, mismatchHoldSec;
            private final DistanceTable speedTable;
            /** NaN = no mismatch now. */
            private double mismatchSince = Double.NaN;

            private double lastPower = 0;
            private boolean ready = false;
            private double inBandSince = Double.NaN;
            /** NaN = no spin-up being timed. */
            private double spinupSince = Double.NaN;
            /** Cleared only by leaving SHOOT. */
            private boolean deadLatched = false;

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

            /** Single-encoder version. Never pass an average of two encoders: it hides a dead one. */
            public Output update(RobotMode mode, double nowSec, double distanceIn, double measuredTps) {
                return update(mode, nowSec, distanceIn, measuredTps, measuredTps);
            }

            /** tps1 / tps2: motor speeds, ticks/s, >= 0, NaN = no reading. */
            public Output update(RobotMode mode, double nowSec, double distanceIn, double tps1, double tps2) {
                if (mode == null) throw new IllegalArgumentException("mode must not be null");
                if (!isFinite(nowSec)) throw new IllegalArgumentException("nowSec must be finite, got " + nowSec);

                if (mode != RobotMode.SHOOT) {
                    deadLatched = false;
                    return off(Status.NOT_SHOOT_MODE, Double.NaN, false);
                }
                if (deadLatched) return off(Status.ENCODER_DEAD, Double.NaN, false);
                if (speedTable.isEmpty()) return off(Status.TABLE_EMPTY, Double.NaN, false);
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
                boolean mismatch = !Double.isNaN(mismatchTps) && Math.abs(tps1 - tps2) > mismatchTps;
                if (!mismatch) mismatchSince = Double.NaN;
                else if (Double.isNaN(mismatchSince)) mismatchSince = nowSec;
                if (fast > maxTps) return cut(Status.OVERSPEED, target, fb);
                if (mismatch && !Double.isNaN(mismatchHoldSec) && nowSec - mismatchSince >= mismatchHoldSec) {
                    return cut(Status.ENCODER_MISMATCH, target, fb);
                }

                // Bang-bang on the faster encoder.
                if (fast < target - band) lastPower = 1;
                else if (fast > target + band) lastPower = 0;

                // Full power with no speed: stop and latch.
                if (lastPower > 0 && fast <= minSpinupTps) {
                    if (Double.isNaN(spinupSince)) spinupSince = nowSec;
                    if (nowSec - spinupSince >= spinupTimeoutSec) {
                        deadLatched = true;
                        return off(Status.ENCODER_DEAD, target, fb);
                    }
                } else {
                    spinupSince = Double.NaN;
                }

                // Short mismatch: keep running, never READY.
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

                // Both motors must be in tolerance.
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

            /** Power 0 and forget the mismatch timer. */
            private Output off(Status s, double target, boolean fb) {
                mismatchSince = Double.NaN;
                return cut(s, target, fb);
            }

            /** Power 0 but keep the mismatch timer. */
            private Output cut(Status s, double target, boolean fb) {
                lastPower = 0;
                spinupSince = Double.NaN;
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

        /** Hood position from the table, kept inside the limits. NaN = send nothing. */
        public static final class HoodSelector {
            public enum Status {
                NOT_SHOOT_MODE,
                LIMITS_UNSET,
                NO_TARGET_DISTANCE,
                TABLE_EMPTY,
                OK,
                CLAMPED
            }

            public static final class Result {
                public final Status status;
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

            public HoodSelector(double minPos, double maxPos) {
                this.minPos = checkPos(minPos, "minPos");
                this.maxPos = checkPos(maxPos, "maxPos");
                if (!Double.isNaN(minPos) && !Double.isNaN(maxPos) && minPos > maxPos) {
                    throw new IllegalArgumentException("minPos (" + minPos + ") > maxPos (" + maxPos + ")");
                }
            }

            public Result select(RobotMode mode, double distanceIn, DistanceTable table) {
                if (mode == null) throw new IllegalArgumentException("mode must not be null");
                if (table == null) throw new IllegalArgumentException("table must not be null");
                if (mode != RobotMode.SHOOT) return new Result(Status.NOT_SHOOT_MODE, Double.NaN);
                if (Double.isNaN(minPos) || Double.isNaN(maxPos)) return new Result(Status.LIMITS_UNSET, Double.NaN);
                if (!isFinite(distanceIn)) return new Result(Status.NO_TARGET_DISTANCE, Double.NaN);
                if (table.isEmpty()) return new Result(Status.TABLE_EMPTY, Double.NaN);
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

        private static boolean isFinite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: HARDWARE
    // ════════════════════════════════════════════════════════════════════════

    /** A missing part never throws; it reports "not configured". */
    public static final class ShooterHardware {
        private ShooterHardware() {}

        /** Two motors, both encoders read. If either motor is missing, nothing is sent. init() sends power 0 only (G403). */
        public static final class Flywheel {
            // UNVERIFIED placeholders. NaN = unset.
            public static final String MOTOR1_NAME = "shoot1";
            public static final String MOTOR2_NAME = "shoot2";
            public static final DcMotorSimple.Direction MOTOR1_DIRECTION = DcMotorSimple.Direction.REVERSE;
            public static final DcMotorSimple.Direction MOTOR2_DIRECTION = DcMotorSimple.Direction.FORWARD;
            /** Only for the RPM on the screen. */
            public static final double TICKS_PER_REV = Double.NaN;
            /** Max encoder difference, ticks/s. NaN = never READY. */
            public static final double MISMATCH_TPS = Double.NaN;
            /**
             * At full power the speed must pass this within SPINUP_TIMEOUT_SEC. Keep it well below the lowest table speed.
             * NaN = flywheel off.
             */
            public static final double MIN_SPINUP_TPS = Double.NaN;
            /** Seconds a mismatch lasts before power is cut; longer than a normal spin-up difference. NaN = never cut. */
            public static final double MISMATCH_HOLD_SEC = Double.NaN;
            /** Seconds, longer than the slowest healthy spin-up. NaN = flywheel off. */
            public static final double SPINUP_TIMEOUT_SEC = Double.NaN;

            public static final Flywheel INSTANCE = new Flywheel();
            private Flywheel() {}

            private DcMotorEx m1, m2;
            private boolean configured = false;
            private String error = "";
            private double v1 = Double.NaN, v2 = Double.NaN, measured = Double.NaN;
            private double signed1 = Double.NaN, signed2 = Double.NaN;
            private double lastPower = 0;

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
                        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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

            public void setPower(double p) {
                double out = powerFor(p);
                if (!configured) return;
                m1.setPower(out);
                m2.setPower(out);
                lastPower = out;
            }

            public void stop() { setPower(0); }

            public boolean isConfigured() { return configured; }
            public String getError() { return error; }
            public double getVelocity1Tps() { return v1; }
            public double getVelocity2Tps() { return v2; }
            /** With sign, to check motor directions by hand. */
            public double getSignedVelocity1Tps() { return signed1; }
            public double getSignedVelocity2Tps() { return signed2; }
            /** Average, for the screen ONLY: one dead encoder halves it, so never control with it. */
            public double getMeasuredTps() { return measured; }
            public boolean isMismatch() { return isMismatch(v1, v2, MISMATCH_TPS); }
            public double getRpm() { return rpm(measured, TICKS_PER_REV); }
            public double getLastPower() { return lastPower; }

            public static double measuredTps(double v1, double v2, double mismatchTps) {
                if (Double.isNaN(v1) || Double.isNaN(v2)) return Double.NaN;
                if (isMismatch(v1, v2, mismatchTps)) return Double.NaN;
                return (v1 + v2) / 2.0;
            }

            public static double fasterTps(double v1, double v2) {
                if (Double.isNaN(v1)) return v2;
                if (Double.isNaN(v2)) return v1;
                return Math.max(v1, v2);
            }

            public static boolean isMismatch(double v1, double v2, double mismatchTps) {
                if (Double.isNaN(mismatchTps) || Double.isNaN(v1) || Double.isNaN(v2)) return false;
                return Math.abs(v1 - v2) > mismatchTps;
            }

            public static double powerFor(double p) {
                if (Double.isNaN(p)) return 0;
                if (p < 0 || p > 1) throw new IllegalArgumentException("power must be 0..1, got " + p);
                return p;
            }

            public static double rpm(double tps, double ticksPerRev) {
                if (Double.isNaN(tps) || Double.isNaN(ticksPerRev) || ticksPerRev <= 0) return Double.NaN;
                return tps * 60.0 / ticksPerRev;
            }
        }

        /**
         * The servo gives no feedback, so MIN_POS / MAX_POS are the only protection from the hard stop.
         * Measure them with margin. init() sends no position (G403).
         */
        public static final class Hood {
            // UNVERIFIED. NaN = nothing is sent.
            public static final String NAME = "hood";
            public static final double MIN_POS = Double.NaN;
            public static final double MAX_POS = Double.NaN;

            public static final Hood INSTANCE = new Hood();
            private Hood() {}

            private Servo servo;
            private String error = "";
            private double lastPos = Double.NaN;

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

            public boolean isConfigured() {
                return servo != null && !Double.isNaN(MIN_POS) && !Double.isNaN(MAX_POS);
            }

            /** Sends only when the clamped position changes. */
            public void command(double pos) {
                if (!isConfigured()) return;
                double p = positionFor(pos, MIN_POS, MAX_POS);
                if (Double.isNaN(p) || p == lastPos) return;
                servo.setPosition(p);
                lastPos = p;
            }

            public boolean isPresent() { return servo != null; }
            public String getError() { return error; }
            public double getLastPosition() { return lastPos; }

            public static double positionFor(double pos, double min, double max) {
                if (Double.isNaN(pos) || Double.isNaN(min) || Double.isNaN(max)) return Double.NaN;
                if (min > max) throw new IllegalArgumentException("min (" + min + ") > max (" + max + ")");
                return Math.max(min, Math.min(max, pos));
            }
        }
    }
}
