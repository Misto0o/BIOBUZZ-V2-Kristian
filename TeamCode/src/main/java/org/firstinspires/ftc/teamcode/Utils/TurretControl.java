package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.TurretAiming.TurretAim;

/**
 * V2 turret control: angle tracking, PD control and the control loop. Pure logic, no
 * hardware, unit-tested on a PC. NOT verified on the robot.
 *
 * Merged file (no behavior change): RawAngleSource, PowerOutput, TurretEncoderTracker,
 * TurretController, TurretLoop (Stage C, D1), each kept unchanged as a nested type.
 * Review Fix 3 added GuardConfig and GuardStatus, and the runaway / stale guard inside TurretLoop.
 */
public final class TurretControl {

    private TurretControl() {}

    /**
     * A raw absolute-encoder reading in degrees (0-360), from any kind of sensor.
     * Keeps the turret math hardware-free: the hardware wrapper implements this for
     * whatever the V2 encoder turns out to be (sensor type UNVERIFIED).
     */
    public interface RawAngleSource {
        /** Raw encoder angle in degrees, 0-360. Return NaN if the reading is unavailable. */
        double readRawDegrees();
    }

    /**
     * Where a control loop sends its power (-1 to 1). Keeps the loop logic hardware-free:
     * the hardware class implements this (e.g. setting several servos to the same power).
     */
    public interface PowerOutput {
        void setPower(double power);
    }

    /**
     * Turns a raw absolute-encoder angle (0-360) into a turret angle, for an encoder
     * geared faster than the turret (Stage C, pure logic). NOT verified on the robot.
     *
     * Why tracking + homing is needed: with a 100T:16T pulley the encoder turns 6.25 times
     * per turret turn, so the same raw reading repeats every 360 / 6.25 = 57.6 deg of turret.
     * One reading can't tell which 57.6 deg section the turret is in. This class counts encoder
     * motion from a known position instead, and that count is lost on power-up, so the turret
     * must be homed with {@link #setHome} every time. Before homing, the angle is NaN (never a guess).
     *
     * update() must run every loop: shortest-path unwrapping fails if the encoder moves more than
     * 180 encoder deg (180 / ratio = 28.8 turret deg at 6.25:1) between two updates.
     *
     * Turret angle is degrees, counter-clockwise positive, 0 = robot forward (same as TurretAim),
     * and continuous (not wrapped), so it can go past +/-180 if the turret's limits allow.
     */
    public static final class TurretEncoderTracker {

        /** Encoder turns per turret turn for a 100T turret pulley and 16T encoder pulley. */
        public static final double DEFAULT_RATIO = 100.0 / 16.0;

        /**
         * Turret angle when homed: turret facing robot-forward (the intake side).
         * UNVERIFIED on V2.
         */
        public static final double HOME_ANGLE_DEG = 0.0;

        /**
         * Saved homed state for handing off between OpModes (e.g. AUTO to TELEOP).
         * Check {@link #isPresent()} before reading values.
         */
        public static final class Snapshot {
            /** "No snapshot": the tracker was not homed. */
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

            /** @throws IllegalStateException if this is NONE */
            public double turretAngleDeg() {
                requirePresent();
                return turretAngleDeg;
            }

            /** Raw encoder reading (0-360) when saved. @throws IllegalStateException if this is NONE */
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

        /**
         * @param encoderTurnsPerTurretTurn e.g. {@link #DEFAULT_RATIO}; must be finite and > 0
         * @param sign +1 or -1, so that turret angle increases counter-clockwise (direction UNVERIFIED)
         */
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

        /**
         * Feed the latest raw encoder reading (degrees). Call every loop.
         * Values outside 0-360 are wrapped into it. NaN/infinite readings are ignored.
         */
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

        /**
         * Declares that the turret is physically at knownTurretAngleDeg right now.
         * Called by the OpMode (on INIT or a button), never automatically.
         * @throws IllegalStateException if no valid reading has been received yet
         * @throws IllegalArgumentException if the angle is NaN or infinite
         */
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

        /**
         * Saves the current turret angle and last raw reading, or {@link Snapshot#NONE} if not homed.
         */
        public Snapshot snapshot() {
            if (!homed) return Snapshot.NONE;
            return new Snapshot(true, getTurretAngleDeg(), lastRawDeg);
        }

        /**
         * Restores the homed state from a snapshot taken earlier (e.g. at the end of AUTO),
         * but only if the encoder hasn't moved more than toleranceDeg (ENCODER degrees,
         * shortest path) since then. The small change found is applied to the angle.
         *
         * Returns false and leaves this tracker completely unchanged if: snap is null/NONE,
         * currentRawDeg is NaN/infinite, toleranceDeg is NaN/negative/>= 180, or the raw
         * reading moved more than toleranceDeg.
         *
         * Limitation: a move of a whole encoder turn (57.6 turret deg at 6.25:1, or any
         * multiple) gives the same raw reading and cannot be detected.
         *
         * @param toleranceDeg no default; UNVERIFIED for V2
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

        /** Turret angle in degrees, or NaN if not homed. */
        public double getTurretAngleDeg() {
            return homed ? rawTurretDeg() + offsetDeg : Double.NaN;
        }

        /** False if the most recent update() got a NaN/infinite reading. */
        public boolean lastReadingValid() { return lastReadingValid; }

        /** Total encoder motion counted since the first reading, degrees (for telemetry/debug). */
        public double getUnwrappedEncoderDeg() { return unwrappedEncoderDeg; }

        public double getRatio() { return ratio; }

        public int getSign() { return sign; }

        private double rawTurretDeg() {
            return sign * unwrappedEncoderDeg / ratio;
        }
    }

    /**
     * PD controller for turret angle (Stage C, pure logic). NOT verified on the robot.
     * Gains have no defaults and are UNTUNED for V2.
     *
     * Sign convention: positive power must make the turret angle INCREASE (counter-clockwise).
     * The hardware wrapper is responsible for servo directions that make this true; if it is
     * wrong, the limit guard below protects the wrong side.
     *
     * No wrap-around: the error is a plain difference, so the turret always moves directly to
     * the clamped target and never takes a "shortcut" across the area outside its limits.
     */
    public static final class TurretController {

        private final double kP;
        private final double kD;
        private final double maxPower;

        private boolean hasLast = false;
        private double lastCurrentDeg = 0;

        /**
         * @param kP proportional gain (power per degree), finite and >= 0. UNTUNED.
         * @param kD derivative gain (power per degree/second), finite and >= 0. UNTUNED.
         * @param maxPower output limit, 0 to 1. UNTUNED.
         */
        public TurretController(double kP, double kD, double maxPower) {
            if (!isFinite(kP) || kP < 0) throw new IllegalArgumentException("kP must be finite and >= 0");
            if (!isFinite(kD) || kD < 0) throw new IllegalArgumentException("kD must be finite and >= 0");
            if (!isFinite(maxPower) || maxPower < 0 || maxPower > 1) {
                throw new IllegalArgumentException("maxPower must be between 0 and 1");
            }
            this.kP = kP;
            this.kD = kD;
            this.maxPower = maxPower;
        }

        /**
         * @param homed      false = output 0 (angle unknown)
         * @param currentDeg turret angle now (continuous degrees)
         * @param targetDeg  desired turret angle; clamped into [minDeg, maxDeg]
         * @param minDeg     lower software limit; NaN = unset = output 0
         * @param maxDeg     upper software limit; NaN = unset = output 0
         * @param dtSec      seconds since the previous call; D term is 0 if not > 0
         * @return power in [-maxPower, maxPower]; positive = angle increases
         */
        public double calculate(boolean homed, double currentDeg, double targetDeg,
                                double minDeg, double maxDeg, double dtSec) {
            if (!homed || !isFinite(currentDeg) || !isFinite(targetDeg)
                    || !isFinite(minDeg) || !isFinite(maxDeg) || minDeg > maxDeg) {
                reset();
                return 0.0;
            }

            double clampedTarget = Math.max(minDeg, Math.min(maxDeg, targetDeg));
            double error = clampedTarget - currentDeg;

            // Derivative on measurement: no jolt when the target jumps.
            double rate = 0.0;
            if (hasLast && isFinite(dtSec) && dtSec > 0) {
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

        /** Forget the previous angle (D term restarts at 0). */
        public void reset() {
            hasLast = false;
        }

        public double getKP() { return kP; }
        public double getKD() { return kD; }
        public double getMaxPower() { return maxPower; }

        private static boolean isFinite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }
    }

    /**
     * Runaway / stale thresholds for the match-path turret loop (review Fix 3). Same meaning as the
     * tuning OpMode's: {@link TurretTuning.RunawayDetector} (opposite motion, error growing) and
     * {@link TurretTuning.StallDetector} (power but no motion). All UNVERIFIED; if any is NaN or
     * invalid, the loop refuses to move the turret (power 0, THRESHOLDS_UNSET).
     */
    public static final class GuardConfig {
        public static final GuardConfig UNSET = new GuardConfig(
                Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);

        public final double oppositeDeg, errorGrowthDeg, stallSec, stallMinMoveDeg, stallMinPower;
        /**
         * Settle exemption (review Run 4), turret degrees: while |angle - target| <= this, the stall
         * check is suspended (a turret parked just short of the target, still pushed by the P term,
         * is not a stale encoder). NaN = no exemption, the stall check applies everywhere.
         */
        public final double settledDeadbandDeg;

        /** No settle exemption (settledDeadbandDeg NaN): the stall check applies everywhere. */
        public GuardConfig(double oppositeDeg, double errorGrowthDeg,
                           double stallSec, double stallMinMoveDeg, double stallMinPower) {
            this(oppositeDeg, errorGrowthDeg, stallSec, stallMinMoveDeg, stallMinPower, Double.NaN);
        }

        /** @param settledDeadbandDeg NaN (no exemption) or finite > 0 */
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

        /** True only if every threshold is set and valid. */
        public boolean isValid() {
            return TurretTuning.RunawayDetector.thresholdsValid(oppositeDeg, errorGrowthDeg)
                    && TurretTuning.StallDetector.thresholdsValid(stallSec, stallMinMoveDeg, stallMinPower)
                    && (Double.isNaN(settledDeadbandDeg) // optional; a set value must be finite > 0
                        || (!Double.isInfinite(settledDeadbandDeg) && settledDeadbandDeg > 0));
        }

        /** True when the settle exemption is set and |angleDeg - targetDeg| is within it. */
        boolean isSettled(double angleDeg, double targetDeg) {
            return !Double.isNaN(settledDeadbandDeg) && !Double.isNaN(angleDeg) && !Double.isNaN(targetDeg)
                    && Math.abs(angleDeg - targetDeg) <= settledDeadbandDeg;
        }
    }

    /** Safety status of a {@link TurretLoop} (review Fix 3). Anything but OK means power 0. */
    public enum GuardStatus {
        OK,
        /** A runaway / stale threshold is NaN or invalid: the turret refuses to move. */
        THRESHOLDS_UNSET,
        /** Latched: the angle moved against the power (wrong direction or sign). */
        RUNAWAY_OPPOSITE_MOTION,
        /** Latched: the error grew while pushing toward the target. */
        RUNAWAY_ERROR_GROWING,
        /** Latched: power applied but the angle did not move (stale / unplugged encoder, jam). */
        STALE_NO_MOTION,
        /** Latched: the encoder gave an invalid (NaN) reading while homed; the turn count can't be trusted. */
        STALE_ENCODER_INVALID
    }

    /**
     * One turret control loop (Stage C Part 2, pure logic). NOT verified on the robot.
     *
     * Each update(): read the raw encoder, update the tracker, compute power with the
     * controller, send it to the output. Nothing moves unless the turret is homed and the
     * limits and target are set (the controller returns 0 otherwise).
     *
     * Runaway / stale guard (review Fix 3): while homed, every update() first checks the reading
     * is valid, then runs the RunawayDetector and StallDetector with the power sent on the
     * previous loop. A trip sends power 0 and LATCHES (status shown by {@link #getGuardStatus()})
     * until a successful home() or restore(), or a new loop (OpMode restart). If the GuardConfig is
     * not valid (NaN thresholds, the default), the loop sends power 0 every time: THRESHOLDS_UNSET.
     * Within GuardConfig.settledDeadbandDeg of the (clamped) target the stall check is suspended and
     * its window restarts (review Run 4; NaN = no exemption). The runaway checks always run.
     *
     * Target and limits start as NaN (unset).
     */
    public static final class TurretLoop {

        private final RawAngleSource source;
        private final TurretEncoderTracker tracker;
        private final TurretController controller;
        private final PowerOutput output;
        private final GuardConfig guard;
        private final TurretTuning.RunawayDetector runaway = new TurretTuning.RunawayDetector();
        private final TurretTuning.StallDetector stall = new TurretTuning.StallDetector();

        private double targetDeg = Double.NaN;
        private double minDeg = Double.NaN;
        private double maxDeg = Double.NaN;
        private double lastPower = 0.0;
        private GuardStatus latched = GuardStatus.OK;

        /** No guard thresholds ({@link GuardConfig#UNSET}): the turret never moves (THRESHOLDS_UNSET). */
        public TurretLoop(RawAngleSource source, TurretEncoderTracker tracker,
                          TurretController controller, PowerOutput output) {
            this(source, tracker, controller, output, GuardConfig.UNSET);
        }

        /** @param guard runaway / stale thresholds; null = UNSET */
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

        /** Desired turret angle (degrees, CCW positive, 0 = robot forward). NaN = no target. */
        public void setTargetDeg(double deg) { targetDeg = deg; }

        /** Software limits in turret degrees. NaN = unset (turret won't move). */
        public void setLimits(double minDeg, double maxDeg) {
            this.minDeg = minDeg;
            this.maxDeg = maxDeg;
        }

        /**
         * Runs one loop: read, track, control, output. Call every loop.
         * @param dtSec seconds since the previous call (D term is 0 if not > 0)
         * @return the power sent
         */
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

        /** Runs the stale and runaway checks with the power sent on the previous loop; latches a trip. */
        private void checkGuard(double dtSec) {
            if (!tracker.lastReadingValid()) {
                latched = GuardStatus.STALE_ENCODER_INVALID;
                return;
            }
            double angle = tracker.getTurretAngleDeg();
            if (runaway.update(angle, clampedTarget(), lastPower, guard.oppositeDeg, guard.errorGrowthDeg)) {
                latched = runaway.getReason() == TurretTuning.RunawayDetector.Reason.OPPOSITE_MOTION
                        ? GuardStatus.RUNAWAY_OPPOSITE_MOTION : GuardStatus.RUNAWAY_ERROR_GROWING;
                return;
            }
            if (guard.isSettled(angle, clampedTarget())) {
                // Settle exemption (review Run 4): parked within the deadband of the target, still
                // pushed by the P term. No stall check, and the window restarts so pushing time from
                // before the deadband never counts after leaving it. Runaway checks still ran above.
                stall.reset(); // not tripped here (latched would be set), so this only clears the window
                return;
            }
            if (stall.update(angle, lastPower, dtSec, guard.stallSec, guard.stallMinMoveDeg, guard.stallMinPower)) {
                latched = GuardStatus.STALE_NO_MOTION;
            }
        }

        /** The target the controller actually pushes toward (clamped into the limits), or NaN. */
        private double clampedTarget() {
            if (!isFiniteD(targetDeg) || !isFiniteD(minDeg) || !isFiniteD(maxDeg) || minDeg > maxDeg) {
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

        /** OK, THRESHOLDS_UNSET (guard config not valid), or the latched trip. */
        public GuardStatus getGuardStatus() {
            if (!guard.isValid()) return GuardStatus.THRESHOLDS_UNSET;
            return latched;
        }

        public GuardConfig getGuardConfig() { return guard; }

        private static boolean isFiniteD(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }

        /**
         * Reads the raw encoder and updates the tracker only. No controller call, no output call,
         * so it is safe in init_loop (G403). Does not home by itself.
         */
        public void observe() {
            tracker.update(source.readRawDegrees());
        }

        /** Sends 0 power and clears the controller's D memory. */
        public void stop() {
            controller.reset();
            send(0.0);
        }

        /**
         * Homes the turret at knownDeg using a fresh encoder reading.
         * The turret must physically be at knownDeg. Called by the OpMode, never automatically.
         * A successful home also clears a latched runaway / stale trip (review Fix 3).
         * @return false (and stays as before, trip included) if the fresh reading is NaN/invalid
         */
        public boolean home(double knownDeg) {
            tracker.update(source.readRawDegrees());
            if (!tracker.lastReadingValid()) return false;
            tracker.setHome(knownDeg);
            controller.reset();
            clearGuard();
            return true;
        }

        /** See {@link TurretEncoderTracker#snapshot()}. */
        public TurretEncoderTracker.Snapshot snapshot() {
            return tracker.snapshot();
        }

        /**
         * Restores the homed state from a snapshot using a fresh encoder reading.
         * See {@link TurretEncoderTracker#restoreFrom}. toleranceDeg is in encoder degrees, UNVERIFIED.
         * A successful restore counts as a re-home and clears a latched trip (review Fix 3).
         */
        public boolean restore(TurretEncoderTracker.Snapshot snap, double toleranceDeg) {
            boolean ok = tracker.restoreFrom(snap, source.readRawDegrees(), toleranceDeg);
            if (ok) {
                controller.reset();
                clearGuard();
            }
            return ok;
        }

        public boolean isHomed() { return tracker.isHomed(); }

        /** Turret angle in degrees, or NaN if not homed. */
        public double getAngleDeg() { return tracker.getTurretAngleDeg(); }

        public double getTargetDeg() { return targetDeg; }
        public double getMinDeg() { return minDeg; }
        public double getMaxDeg() { return maxDeg; }

        /** The last power sent to the output. */
        public double getLastPower() { return lastPower; }

        private void send(double power) {
            lastPower = power;
            output.setPower(power);
        }
    }
}
