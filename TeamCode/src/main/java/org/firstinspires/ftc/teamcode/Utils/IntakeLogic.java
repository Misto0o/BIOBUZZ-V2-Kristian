package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.GateLogic.GateCommand;

/**
 * V2 intake / transfer / gate logic. Pure logic, no hardware, unit-tested on a PC.
 * NOT verified on the robot.
 *
 * Merged file (no behavior change): BallPassCounter, GateLogic, IntakeTransferController
 * (Stage E Part 1), each a static nested class. SensorPairCombiner added in Stage E1 (4 ball
 * sensors); IntakeTransferController's transferStartDelaySec added in Stage F Part 1.
 */
public final class IntakeLogic {

    private IntakeLogic() {}

    /**
     * Debounced ball-pass counter for the intake entry sensor (Stage E Part 1): pure logic,
     * no hardware, unit-tested on a PC. NOT verified on the robot.
     *
     * One count per pass: "present" must hold for presentDebounceSec to count (+1, capped at
     * MAX_BALLS), then "absent" must hold for absentDebounceSec before the next count can happen.
     * Debounce times are UNVERIFIED placeholders chosen by the caller; NaN = unset, and then
     * update() never counts (isConfigured() is false).
     */
    public static final class BallPassCounter {

        /** Robot may control at most 4 balls (rule G407, as given by the team; not checked here). */
        public static final int MAX_BALLS = 4;

        private final double presentDebounceSec;
        private final double absentDebounceSec;

        private int count = 0;
        private boolean armed = true;
        private double presentSince = Double.NaN;
        private double absentSince = Double.NaN;

        /**
         * @param presentDebounceSec seconds "present" must hold to count; NaN = unset
         * @param absentDebounceSec  seconds "absent" must hold to re-arm; NaN = unset
         * @throws IllegalArgumentException if a value is negative or infinite
         */
        public BallPassCounter(double presentDebounceSec, double absentDebounceSec) {
            this.presentDebounceSec = checkDebounce(presentDebounceSec, "presentDebounceSec");
            this.absentDebounceSec = checkDebounce(absentDebounceSec, "absentDebounceSec");
        }

        /** True if both debounce times are set (not NaN). */
        public boolean isConfigured() {
            return !Double.isNaN(presentDebounceSec) && !Double.isNaN(absentDebounceSec);
        }

        /**
         * Feeds one sensor sample. Does nothing if not configured.
         * @return the count after this sample
         * @throws IllegalArgumentException if nowSec is NaN or infinite
         */
        public int update(boolean present, double nowSec) {
            return step(present, nowSec, +1);
        }

        /**
         * Same as update() with the same debounces and the same armed state, but a counted pass
         * DECREASES the count (floor 0): for the intake running in reverse, a ball pushed back out
         * past the entry sensor (review R5). A ball that was counted in and is still at the sensor
         * when reverse starts is not counted down (the counter is disarmed): the count stays high,
         * never low.
         * @return the count after this sample
         * @throws IllegalArgumentException if nowSec is NaN or infinite
         */
        public int updateReverse(boolean present, double nowSec) {
            return step(present, nowSec, -1);
        }

        private int step(boolean present, double nowSec, int delta) {
            checkTime(nowSec);
            if (!isConfigured()) return count;

            if (present) {
                absentSince = Double.NaN;
                if (Double.isNaN(presentSince)) presentSince = nowSec;
                if (armed && nowSec - presentSince >= presentDebounceSec) {
                    if (delta > 0 && count < MAX_BALLS) count++;
                    if (delta < 0 && count > 0) count--;
                    armed = false;
                }
            } else {
                presentSince = Double.NaN;
                if (Double.isNaN(absentSince)) absentSince = nowSec;
                if (!armed && nowSec - absentSince >= absentDebounceSec) {
                    armed = true;
                }
            }
            return count;
        }

        public int getCount() { return count; }

        public boolean isFull() { return count >= MAX_BALLS; }

        /** Count back to 0 and ready to count the next ball. */
        public void reset() {
            count = 0;
            armed = true;
            presentSince = Double.NaN;
            absentSince = Double.NaN;
        }

        /**
         * Forgets when "present" / "absent" started, keeping the count and the armed state (review
         * R4). Call on every loop that does not feed a sample (other mode, unconfigured, invalid
         * reading): otherwise the first sample after the gap is timed from before the gap and can
         * pass the debounce at once.
         */
        public void clearTimers() {
            presentSince = Double.NaN;
            absentSince = Double.NaN;
        }

        /** @throws IllegalArgumentException if n is not 0..MAX_BALLS */
        public void setCount(int n) {
            if (n < 0 || n > MAX_BALLS) {
                throw new IllegalArgumentException("count must be 0.." + MAX_BALLS + ", got " + n);
            }
            count = n;
        }

        public double getPresentDebounceSec() { return presentDebounceSec; }
        public double getAbsentDebounceSec() { return absentDebounceSec; }

        static double checkDebounce(double v, String name) {
            if (!Double.isNaN(v) && (v < 0 || Double.isInfinite(v))) {
                throw new IllegalArgumentException(name + " must be NaN (unset) or finite >= 0, got " + v);
            }
            return v;
        }

        static void checkTime(double nowSec) {
            if (Double.isNaN(nowSec) || Double.isInfinite(nowSec)) {
                throw new IllegalArgumentException("nowSec must be finite, got " + nowSec);
            }
        }
    }

    /**
     * Ball gate open/closed decision (Stage E Part 1): pure logic, no hardware, unit-tested on a PC.
     * NOT verified on the robot.
     *
     * - INTAKE: CLOSED immediately.
     * - SHOOT: OPEN once openDelaySec has passed since entering SHOOT AND (if required)
     *   shooterReady is true. Once open it stays open (latched) until INTAKE, even if
     *   shooterReady drops, because closing on a ball could jam it.
     */
    public static final class GateLogic {

        public enum GateCommand { OPEN, CLOSED }

        private final double openDelaySec;
        private final boolean requireShooterReady;

        private RobotMode lastMode = null;
        private double shootStart = Double.NaN;
        private boolean open = false;

        /**
         * @param openDelaySec        seconds after entering SHOOT before opening (UNVERIFIED; may be 0)
         * @param requireShooterReady if true, also wait for shooterReady
         * @throws IllegalArgumentException if openDelaySec is NaN, infinite or negative
         */
        public GateLogic(double openDelaySec, boolean requireShooterReady) {
            if (Double.isNaN(openDelaySec) || Double.isInfinite(openDelaySec) || openDelaySec < 0) {
                throw new IllegalArgumentException("openDelaySec must be finite >= 0, got " + openDelaySec);
            }
            this.openDelaySec = openDelaySec;
            this.requireShooterReady = requireShooterReady;
        }

        /**
         * @throws IllegalArgumentException if mode is null or nowSec is not finite
         */
        public GateCommand update(RobotMode mode, double nowSec, boolean shooterReady) {
            if (mode == null) throw new IllegalArgumentException("mode must not be null");
            BallPassCounter.checkTime(nowSec);

            if (mode == RobotMode.INTAKE) {
                open = false;
                shootStart = Double.NaN;
                lastMode = RobotMode.INTAKE;
                return GateCommand.CLOSED;
            }
            if (lastMode != RobotMode.SHOOT) {
                shootStart = nowSec;
                open = false;
            }
            lastMode = RobotMode.SHOOT;
            if (!open && nowSec - shootStart >= openDelaySec && (!requireShooterReady || shooterReady)) {
                open = true;
            }
            return open ? GateCommand.OPEN : GateCommand.CLOSED;
        }

        /**
         * Manual fire override (Stage F5): latch the gate open now, skipping the delay and shooterReady.
         * Only after an update() in SHOOT; it then stays open until INTAKE, like a normal opening.
         * @return true if the gate is open
         */
        public boolean forceOpen() {
            if (lastMode == RobotMode.SHOOT) open = true;
            return open;
        }

        public boolean isOpen() { return open; }
        public double getOpenDelaySec() { return openDelaySec; }
        public boolean isShooterReadyRequired() { return requireShooterReady; }
    }

    /**
     * Intake + transfer + gate decisions for one loop (Stage E Part 1): pure logic, no hardware,
     * unit-tested on a PC. NOT verified on the robot.
     *
     * Sensor 1 (intake entry) counts balls in both modes (in SHOOT since review Run 4; the count is
     * kept across mode switches and reset only by EMPTIED or resetCount()); sensor 2 (top of
     * magazine) detects empty. A ball is
     * "present" when distance <= threshold (the REV Color Sensor V3 reads 6.0 in when it sees
     * nothing). All thresholds and debounces are UNVERIFIED placeholders; NaN = unset.
     *
     * Status priority (first match wins): MANUAL_REVERSE, then per mode (see README).
     * The caller must adopt Output.requestedMode as its mode for the next loop.
     */
    public static final class IntakeTransferController {

        public enum Status {
            /**
             * A reverse button is held (review R5: the count is NOT reset). Intake reverse counts
             * passes at the entry sensor down (floor 0); transfer reverse alone keeps the count.
             */
            MANUAL_REVERSE,
            /** The sensor this mode needs has a NaN threshold/debounce/reading. Manual only. */
            SENSOR_UNCONFIGURED,
            /** INTAKE, fewer than MAX_BALLS counted: intake and transfer run. */
            INTAKING,
            /** INTAKE, MAX_BALLS counted: intake stopped; transfer runs on for runOnSec. */
            FULL,
            /** SHOOT: transfer held until the gate is open and its start delay passed (and shooterReady, if required). */
            WAITING_FOR_GATE,
            /** SHOOT: gate not configured; transfer runs anyway (not held up). */
            GATE_UNCONFIGURED,
            /**
             * SHOOT: transfer running until sensor 2 reads empty for emptyDebounceSec. The empty timer
             * only runs after sensor 2 has read "present" at least once this SHOOT session (review R14,
             * see isTopBallSeen()); until then this status stays and only the driver can leave SHOOT.
             */
            WAITING_FOR_EMPTY,
            /** SHOOT: empty confirmed this loop. Count reset; requestedMode = INTAKE. */
            EMPTIED,
            /** SHOOT, fire override held (Stage F5): gate OPEN (latched), transfer +1, no auto-switch. */
            FIRE_OVERRIDE
        }

        /** Configuration. Defaults: unknowns NaN (unset); team-given defaults as stated. */
        public static final class Config {
            /** Sensor 1 "ball present" distance, inches. UNVERIFIED; NaN = unset. */
            public double sensor1ThresholdIn = Double.NaN;
            /** Sensor 2 "ball present" distance, inches. UNVERIFIED; NaN = unset. */
            public double sensor2ThresholdIn = Double.NaN;
            /** Counter debounces, seconds. UNVERIFIED; NaN = unset. */
            public double presentDebounceSec = Double.NaN;
            public double absentDebounceSec = Double.NaN;
            /** Sensor 2 must read empty this long before switching to INTAKE. UNVERIFIED; NaN = unset. */
            public double emptyDebounceSec = Double.NaN;
            /** Transfer keeps running this long after the intake auto-stops. Team default 0, UNVERIFIED. */
            public double runOnSec = 0.0;
            /** Gate open delay after entering SHOOT. 0.0, UNVERIFIED. */
            public double gateOpenDelaySec = 0.0;
            /** Gate and transfer also wait for shooterReady. Default false (shooter is a later stage). */
            public boolean requireShooterReady = false;
            /** Transfer waits for the gate to open. Default true. */
            public boolean transferWaitsForGate = true;
            /**
             * Delay from the gate opening to the transfer starting, once per SHOOT entry (Stage F).
             * Only used when the transfer waits for a configured gate. 0.0 = no delay, UNVERIFIED.
             */
            public double transferStartDelaySec = 0.0;
        }

        /** One loop's inputs. Fill every field each loop. */
        public static final class Inputs {
            public RobotMode mode = RobotMode.INTAKE;
            public double nowSec = 0.0;
            /** Distances in inches; NaN if the sensor is missing or unreadable. */
            public double sensor1DistIn = Double.NaN;
            public double sensor2DistIn = Double.NaN;
            public boolean gateConfigured = false;
            public boolean shooterReady = false;
            /** Held buttons. */
            public boolean manualIntake = false;
            public boolean intakeReverse = false;
            public boolean transferReverse = false;
            public boolean feed = false;
            /**
             * Held manual fire override (Stage F5). In SHOOT: gate open and transfer +1 regardless of
             * shooterReady, sensor 2, the gate delay and the transfer start delay. Ignored in INTAKE.
             */
            public boolean fireOverride = false;
        }

        public static final class Output {
            /** -1, 0 or +1 (Intake.reverse / idle / on). */
            public final double intakePower;
            /** -1, 0 or +1; the hardware wrapper scales this by its own power. */
            public final int transferDir;
            public final GateCommand gate;
            public final RobotMode requestedMode;
            public final Status status;
            public final int count;

            Output(double intakePower, int transferDir, GateCommand gate,
                   RobotMode requestedMode, Status status, int count) {
                this.intakePower = intakePower;
                this.transferDir = transferDir;
                this.gate = gate;
                this.requestedMode = requestedMode;
                this.status = status;
                this.count = count;
            }

            @Override
            public String toString() {
                return "Output{" + status + ", intake=" + intakePower + ", transfer=" + transferDir
                        + ", gate=" + gate + ", mode=" + requestedMode + ", count=" + count + "}";
            }
        }

        private final double t1, t2, emptyDebounceSec, runOnSec;
        private final boolean requireShooterReady, transferWaitsForGate;
        private final BallPassCounter counter;
        private final GateLogic gateLogic;

        private RobotMode lastMode = null;
        private double fullSince = Double.NaN;
        private double emptySince = Double.NaN;
        private final double transferStartDelaySec;
        private double gateOpenSince = Double.NaN;
        private boolean startDelayDone = false;
        /** Review R14: the empty timer only arms once the top pair has seen a ball this SHOOT session. */
        private boolean topBallSeen = false;
        /** Review R5: set by resetCount(), cleared by EMPTIED. */
        private boolean countResetWarning = false;

        /** @throws IllegalArgumentException if a value is out of range (NaN allowed where "unset" is) */
        public IntakeTransferController(Config c) {
            if (c == null) throw new IllegalArgumentException("config must not be null");
            t1 = checkThreshold(c.sensor1ThresholdIn, "sensor1ThresholdIn");
            t2 = checkThreshold(c.sensor2ThresholdIn, "sensor2ThresholdIn");
            emptyDebounceSec = BallPassCounter.checkDebounce(c.emptyDebounceSec, "emptyDebounceSec");
            if (Double.isNaN(c.runOnSec) || Double.isInfinite(c.runOnSec) || c.runOnSec < 0) {
                throw new IllegalArgumentException("runOnSec must be finite >= 0, got " + c.runOnSec);
            }
            runOnSec = c.runOnSec;
            if (Double.isNaN(c.transferStartDelaySec) || Double.isInfinite(c.transferStartDelaySec)
                    || c.transferStartDelaySec < 0) {
                throw new IllegalArgumentException(
                        "transferStartDelaySec must be finite >= 0, got " + c.transferStartDelaySec);
            }
            transferStartDelaySec = c.transferStartDelaySec;
            requireShooterReady = c.requireShooterReady;
            transferWaitsForGate = c.transferWaitsForGate;
            counter = new BallPassCounter(c.presentDebounceSec, c.absentDebounceSec);
            gateLogic = new GateLogic(c.gateOpenDelaySec, c.requireShooterReady);
        }

        /**
         * Manual count reset (caller detects the button edge). Sets the count-reset warning
         * ({@link #isCountResetWarning()}) until the next EMPTIED.
         */
        public void resetCount() {
            counter.reset();
            fullSince = Double.NaN;
            countResetWarning = true;
        }

        public int getCount() { return counter.getCount(); }

        /** Telemetry line while {@link #isCountResetWarning()} is true (review R5). */
        public static final String COUNT_RESET_WARNING = "count reset: balls may still be held, G407";

        /**
         * True after a manual {@link #resetCount()} until the next EMPTIED (review R5): the reset
         * count may be lower than the balls really held (G407). Reverse does not set it.
         */
        public boolean isCountResetWarning() { return countResetWarning; }

        /**
         * True once the top pair has read "ball present" (valid reading <= threshold) in the current
         * SHOOT session, including while waiting for the gate or during the fire override (review
         * R14). Only then can the empty timer arm. Cleared on any mode change and on EMPTIED.
         */
        public boolean isTopBallSeen() { return topBallSeen; }

        /** @throws IllegalArgumentException if in or in.mode is null, or nowSec is not finite */
        public Output update(Inputs in) {
            if (in == null) throw new IllegalArgumentException("inputs must not be null");
            if (in.mode == null) throw new IllegalArgumentException("mode must not be null");
            double now = in.nowSec;
            BallPassCounter.checkTime(now);
            RobotMode mode = in.mode;

            if (mode != lastMode) {
                fullSince = Double.NaN;
                emptySince = Double.NaN;
                resetStartDelay();
                topBallSeen = false;
            }
            lastMode = mode;
            if (mode == RobotMode.SHOOT && isFinite(t2) && isFinite(in.sensor2DistIn) && in.sensor2DistIn <= t2) {
                topBallSeen = true;
            }
            GateCommand gate = gateLogic.update(mode, now, in.shooterReady);
            if (gate == GateCommand.OPEN && Double.isNaN(gateOpenSince)) gateOpenSince = now;

            // Manual reverse overrides everything, only while held (review R5: no count reset).
            // Intake reverse: a ball pushed back out past the entry sensor counts DOWN (floor 0),
            // in either mode. Transfer reverse alone never changes the count.
            if (in.intakeReverse || in.transferReverse) {
                if (in.intakeReverse && counter.isConfigured() && isFinite(t1) && isFinite(in.sensor1DistIn)) {
                    counter.updateReverse(in.sensor1DistIn <= t1, now);
                } else {
                    counter.clearTimers(); // R4: no sample this loop
                }
                fullSince = Double.NaN;
                emptySince = Double.NaN;
                return out(in.intakeReverse ? -1 : 0, in.transferReverse ? -1 : 0,
                        gate, mode, Status.MANUAL_REVERSE);
            }

            if (mode == RobotMode.INTAKE) {
                if (!counter.isConfigured() || !isFinite(t1) || !isFinite(in.sensor1DistIn)) {
                    counter.clearTimers(); // R4: no sample this loop
                    int p = in.manualIntake ? 1 : 0;
                    return out(p, p, gate, mode, Status.SENSOR_UNCONFIGURED);
                }
                counter.update(in.sensor1DistIn <= t1, now);
                if (!counter.isFull()) {
                    fullSince = Double.NaN;
                    return out(1, 1, gate, mode, Status.INTAKING);
                }
                if (Double.isNaN(fullSince)) fullSince = now;
                int t = (now - fullSince < runOnSec) ? 1 : 0;
                return out(0, t, gate, mode, Status.FULL); // manual intake ignored (G407)
            }

            // SHOOT. Review Run 4: entry-sensor passes count here too (same debounces), so balls taken
            // with Right trigger in SHOOT are counted (G407). Reverse returned above, so no count-up
            // while a reverse is held. Only EMPTIED (below) and resetCount() reset the count.
            if (counter.isConfigured() && isFinite(t1) && isFinite(in.sensor1DistIn)) {
                counter.update(in.sensor1DistIn <= t1, now);
            } else {
                counter.clearTimers(); // R4: no sample this loop
            }
            int intake = in.manualIntake ? 1 : 0;

            // Manual fire override (Stage F5): only while held; manual reverse above still wins.
            // Latches the gate open (stays open after release until INTAKE), skips every wait, and
            // holds off the automatic EMPTIED switch while held.
            if (in.fireOverride) {
                gateLogic.forceOpen();
                if (Double.isNaN(gateOpenSince)) gateOpenSince = now;
                startDelayDone = true;
                emptySince = Double.NaN;
                return out(intake, 1, GateCommand.OPEN, mode, Status.FIRE_OVERRIDE);
            }
            boolean gateOk = !transferWaitsForGate || !in.gateConfigured || gate == GateCommand.OPEN;
            boolean readyOk = !requireShooterReady || in.shooterReady;
            // Transfer start delay after the gate opens: once per SHOOT entry, latched (not repeated
            // when shooterReady drops and returns). Only when the transfer waits for a configured gate.
            boolean delayOk = true;
            if (transferWaitsForGate && in.gateConfigured && gate == GateCommand.OPEN) {
                if (!startDelayDone && now - gateOpenSince >= transferStartDelaySec) startDelayDone = true;
                delayOk = startDelayDone;
            }
            boolean allowed = gateOk && delayOk && readyOk;

            if (!isFinite(t2) || !isFinite(emptyDebounceSec) || !isFinite(in.sensor2DistIn)) {
                emptySince = Double.NaN;
                int t = (allowed && in.feed) ? 1 : 0;
                return out(intake, t, gate, mode, Status.SENSOR_UNCONFIGURED);
            }
            if (!allowed) {
                emptySince = Double.NaN;
                return out(intake, 0, gate, mode, Status.WAITING_FOR_GATE);
            }

            if (in.sensor2DistIn <= t2 || !topBallSeen) {
                // Ball at the top, or none seen yet this session (R14: balls may still be on the way).
                emptySince = Double.NaN;
            } else {
                if (Double.isNaN(emptySince)) emptySince = now;
                if (now - emptySince >= emptyDebounceSec) {
                    counter.reset();
                    countResetWarning = false; // R5: the magazine was confirmed empty
                    emptySince = Double.NaN;
                    fullSince = Double.NaN;
                    lastMode = RobotMode.INTAKE;
                    resetStartDelay();
                    topBallSeen = false;
                    GateCommand closed = gateLogic.update(RobotMode.INTAKE, now, in.shooterReady);
                    return out(0, 0, closed, RobotMode.INTAKE, Status.EMPTIED);
                }
            }
            return out(intake, 1, gate, mode,
                    in.gateConfigured ? Status.WAITING_FOR_EMPTY : Status.GATE_UNCONFIGURED);
        }

        private void resetStartDelay() {
            gateOpenSince = Double.NaN;
            startDelayDone = false;
        }

        private Output out(double intake, int transfer, GateCommand gate, RobotMode mode, Status s) {
            return new Output(intake, transfer, gate, mode, s, counter.getCount());
        }

        private static double checkThreshold(double v, String name) {
            if (!Double.isNaN(v) && (v <= 0 || Double.isInfinite(v))) {
                throw new IllegalArgumentException(name + " must be NaN (unset) or finite > 0, got " + v);
            }
            return v;
        }

        private static boolean isFinite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }
    }

    /**
     * Combines the two ball sensors at one position into one distance (Stage E1): pure logic,
     * unit-tested on a PC. NOT verified on the robot.
     *
     * The result goes into IntakeTransferController.Inputs.sensor1DistIn / sensor2DistIn unchanged,
     * so both sensors at a position share that position's threshold ("present" = distance <= threshold):
     * - ANY: smaller valid distance, so present if at least one sensor sees a ball.
     * - ALL: larger valid distance, so present only if both sensors see a ball.
     * A reading is invalid if it is NaN, infinite or negative (a missing sensor reads NaN).
     * With ignoreInvalid, an invalid sensor falls back to the other one; without it, any invalid
     * reading gives NaN (the controller then reports SENSOR_UNCONFIGURED). Both invalid gives NaN.
     * Single sensor: combine(a, NaN, mode, true) returns exactly a.
     */
    public static final class SensorPairCombiner {

        public enum Mode { ANY, ALL }

        public enum Status {
            /** Both readings valid. */
            BOTH_OK,
            /** Only sensor A valid (B ignored, or result NaN if ignoreInvalid is false). */
            ONLY_A,
            /** Only sensor B valid (A ignored, or result NaN if ignoreInvalid is false). */
            ONLY_B,
            /** Neither reading valid: result NaN. */
            BOTH_INVALID
        }

        public static final class Result {
            /** Combined distance in inches, or NaN. */
            public final double distIn;
            public final Status status;

            private Result(double distIn, Status status) {
                this.distIn = distIn;
                this.status = status;
            }

            /** distIn <= thresholdIn; false if either is NaN. For telemetry. */
            public boolean present(double thresholdIn) {
                return !Double.isNaN(distIn) && !Double.isNaN(thresholdIn) && distIn <= thresholdIn;
            }

            @Override
            public String toString() {
                return "Result{" + status + ", distIn=" + distIn + "}";
            }
        }

        private SensorPairCombiner() {}

        /** @throws IllegalArgumentException if mode is null */
        public static Result combine(double aIn, double bIn, Mode mode, boolean ignoreInvalid) {
            if (mode == null) throw new IllegalArgumentException("mode must not be null");
            boolean aOk = isValid(aIn);
            boolean bOk = isValid(bIn);
            if (aOk && bOk) {
                return new Result(mode == Mode.ANY ? Math.min(aIn, bIn) : Math.max(aIn, bIn),
                        Status.BOTH_OK);
            }
            if (aOk) return new Result(ignoreInvalid ? aIn : Double.NaN, Status.ONLY_A);
            if (bOk) return new Result(ignoreInvalid ? bIn : Double.NaN, Status.ONLY_B);
            return new Result(Double.NaN, Status.BOTH_INVALID);
        }

        /** Valid = finite and >= 0. */
        public static boolean isValid(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v) && v >= 0;
        }
    }
}
