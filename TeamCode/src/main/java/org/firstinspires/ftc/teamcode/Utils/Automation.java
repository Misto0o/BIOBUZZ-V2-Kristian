// ════════════════════════════════════════════════════════════════════════
// AUTOMATION: everything the robot does by itself. Pure logic, no hardware, unit-tested.
// The gate / transfer safety rule lives here, in one place: IntakeTransferController.out().
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.Automation.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.HoodSelector;

import java.util.Locale;

public final class Automation {
    private Automation() {}

    // ════════════════════════════════════════════════════════════════════════
    // 1. ROBOT MODE
    // ════════════════════════════════════════════════════════════════════════

    /** INTAKE = collecting, turret parked. SHOOT = turret aims. */
    public enum RobotMode {
        INTAKE,
        SHOOT
    }

    // ════════════════════════════════════════════════════════════════════════
    // 2. BALL COUNTING
    // ════════════════════════════════════════════════════════════════════════

    // Seconds, UNVERIFIED. NaN = that rule does nothing. Find them with Tune: V2 Ball Sensors.
    public static final double ENTRY_DEBOUNCE_SEC     = Double.NaN;
    public static final double ENTRY_MIN_CLEAR_SEC    = Double.NaN;
    public static final double ENTRY_STUCK_SEC        = Double.NaN;
    public static final double EXIT_DEBOUNCE_SEC      = Double.NaN;
    public static final double EXIT_MERGE_WINDOW_SEC  = Double.NaN;
    public static final double DRIFT_FIX_SEC          = Double.NaN;

    public static BallCounter.Config counterConfig() {
        BallCounter.Config c = new BallCounter.Config();
        c.entryDebounceSec = ENTRY_DEBOUNCE_SEC;
        c.entryMinClearSec = ENTRY_MIN_CLEAR_SEC;
        c.entryStuckSec = ENTRY_STUCK_SEC;
        c.exitDebounceSec = EXIT_DEBOUNCE_SEC;
        c.exitMergeWindowSec = EXIT_MERGE_WINDOW_SEC;
        c.driftFixSec = DRIFT_FIX_SEC;
        return c;
    }

    /**
     * Debounced counter for a distance sensor: +1 per pass. NaN debounce = never counts.
     * The robot now uses BallCounter; this one stays for the controller's distance path and its tests.
     */
    public static final class BallPassCounter {
        /** G407: at most 4 balls. */
        public static final int MAX_BALLS = 4;

        private final double presentDebounceSec;
        private final double absentDebounceSec;

        private int count = 0;
        private boolean armed = true;
        private double presentSince = Double.NaN;
        private double absentSince = Double.NaN;

        public BallPassCounter(double presentDebounceSec, double absentDebounceSec) {
            this.presentDebounceSec = checkDebounce(presentDebounceSec, "presentDebounceSec");
            this.absentDebounceSec = checkDebounce(absentDebounceSec, "absentDebounceSec");
        }

        public boolean isConfigured() {
            return !Double.isNaN(presentDebounceSec) && !Double.isNaN(absentDebounceSec);
        }

        public int update(boolean present, double nowSec) {
            return step(present, nowSec, +1);
        }

        /** Intake in reverse: a pass counts down. A ball already at the sensor is not counted, so the count is never too low. */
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

        public void reset() {
            count = 0;
            armed = true;
            presentSince = Double.NaN;
            absentSince = Double.NaN;
        }

        /** Call when no sample is fed this loop, or the next one is timed from before the gap. */
        public void clearTimers() {
            presentSince = Double.NaN;
            absentSince = Double.NaN;
        }

        public void setCount(int n) {
            if (n < 0 || n > MAX_BALLS) {
                throw new IllegalArgumentException("count must be 0.." + MAX_BALLS + ", got " + n);
            }
            count = n;
        }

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
     * Ball count from the digital entry beam and 1 to 4 exit sensors, always 0..4 (G407).
     * - Entry: +1 when the beam is clear, then blocked. In reverse, -1 when a ball clears it.
     * - Exit: -1 when a ball LEAVES the sensor with the gate open. Two sensors at once = one ball.
     * - Entry beam missing or stuck: the count is "unavailable", which is not zero. Check isCountAvailable().
     */
    public static final class BallCounter {
        public static final int MAX_BALLS = BallPassCounter.MAX_BALLS;
        public static final int MAX_EXIT_SENSORS = 4;

        /** Seconds. NaN = that rule does nothing. */
        public static final class Config {
            /** Blocked this long = a ball. */
            public double entryDebounceSec = Double.NaN;
            /** Clear this long before the next ball can count. */
            public double entryMinClearSec = Double.NaN;
            /** Blocked longer than this = stuck, counting stops. */
            public double entryStuckSec = Double.NaN;
            public double exitDebounceSec = Double.NaN;
            /** Different exit sensors within this window = the same ball. */
            public double exitMergeWindowSec = Double.NaN;
            /** Count is 0 but an exit sensor sees a ball this long: count = 1. */
            public double driftFixSec = Double.NaN;
        }

        /** "Detected" states, not raw pin levels. */
        public static final class Readings {
            public boolean entryAvailable = false;
            public boolean entryBlocked = false;
            public final boolean[] exitAvailable = new boolean[MAX_EXIT_SENSORS];
            public final boolean[] exitSeen = new boolean[MAX_EXIT_SENSORS];
        }

        public static boolean detected(boolean pinHigh, boolean activeLow) {
            return activeLow ? !pinHigh : pinHigh;
        }

        private enum Beam { UNKNOWN, CLEAR, BLOCKED }

        private final double entryDebounceSec, entryMinClearSec, entryStuckSec;
        private final double exitDebounceSec, exitMergeWindowSec, driftFixSec;

        private int count = 0;

        private boolean entryAvailable = false;
        private Beam entryState = Beam.UNKNOWN;
        private boolean entryRaw = false;
        private double entryRawSince = Double.NaN;
        private boolean clearStartedReversing = false;
        private boolean entryStuck = false;

        private final boolean[] exitAvailable = new boolean[MAX_EXIT_SENSORS];
        private final boolean[] exitRaw = new boolean[MAX_EXIT_SENSORS];
        private final double[] exitRawSince = { Double.NaN, Double.NaN, Double.NaN, Double.NaN };
        private final boolean[] exitStable = new boolean[MAX_EXIT_SENSORS];
        private double lastExitSec = Double.NaN;
        private int exitClaimed = 0; // bit i = sensor i already saw the last counted ball

        private int entryEvents, entryReverseEvents, entryIgnoredFull, exitEvents, exitMerged,
                exitIgnoredClosed, driftFixes;

        public BallCounter(Config c) {
            if (c == null) throw new IllegalArgumentException("config must not be null");
            entryDebounceSec = BallPassCounter.checkDebounce(c.entryDebounceSec, "entryDebounceSec");
            entryMinClearSec = BallPassCounter.checkDebounce(c.entryMinClearSec, "entryMinClearSec");
            entryStuckSec = BallPassCounter.checkDebounce(c.entryStuckSec, "entryStuckSec");
            exitDebounceSec = BallPassCounter.checkDebounce(c.exitDebounceSec, "exitDebounceSec");
            exitMergeWindowSec = BallPassCounter.checkDebounce(c.exitMergeWindowSec, "exitMergeWindowSec");
            driftFixSec = BallPassCounter.checkDebounce(c.driftFixSec, "driftFixSec");
        }

        public boolean isEntryConfigured() {
            return !Double.isNaN(entryDebounceSec) && !Double.isNaN(entryMinClearSec);
        }

        public boolean isExitConfigured() {
            return !Double.isNaN(exitDebounceSec) && !Double.isNaN(exitMergeWindowSec);
        }

        /** False = the count can't be trusted. It does not mean zero. */
        public boolean isCountAvailable() {
            return entryAvailable && isEntryConfigured() && !entryStuck;
        }

        public boolean isEntryStuck() { return entryStuck; }

        public boolean isAnyExitSeen() {
            for (int i = 0; i < MAX_EXIT_SENSORS; i++) if (exitAvailable[i] && exitRaw[i]) return true;
            return false;
        }

        public boolean isAnyExitAvailable() {
            for (boolean a : exitAvailable) if (a) return true;
            return false;
        }

        /** exitEnabled = gate open. entryHold = watch the beam but don't count up (transfer reverse alone). */
        public int update(double nowSec, Readings r, boolean reversing, boolean entryHold, boolean exitEnabled) {
            BallPassCounter.checkTime(nowSec);
            if (r == null) throw new IllegalArgumentException("readings must not be null");
            updateEntry(nowSec, r.entryAvailable, r.entryBlocked, reversing, entryHold);
            for (int i = 0; i < MAX_EXIT_SENSORS; i++) {
                updateExit(i, nowSec, r.exitAvailable[i], r.exitSeen[i], exitEnabled);
            }
            return count;
        }

        private void updateEntry(double now, boolean available, boolean blocked, boolean reversing, boolean hold) {
            entryAvailable = available;
            if (!available || !isEntryConfigured()) {
                // A sensor that comes back must read clear before it counts.
                entryState = Beam.UNKNOWN;
                entryRawSince = Double.NaN;
                entryStuck = false;
                return;
            }
            if (Double.isNaN(entryRawSince) || blocked != entryRaw) {
                entryRaw = blocked;
                entryRawSince = now;
                if (!blocked) clearStartedReversing = reversing;
            }
            double held = now - entryRawSince;
            if (blocked) {
                if (!Double.isNaN(entryStuckSec) && held > entryStuckSec && count < MAX_BALLS) entryStuck = true;
                if (entryState == Beam.CLEAR && held >= entryDebounceSec && !entryStuck) {
                    entryState = Beam.BLOCKED;
                    if (!reversing && !hold) {
                        if (count < MAX_BALLS) {
                            count++;
                            entryEvents++;
                        } else {
                            entryIgnoredFull++;
                        }
                    }
                }
            } else if (held >= entryMinClearSec) {
                if (entryState == Beam.BLOCKED && !entryStuck && clearStartedReversing) {
                    if (count > 0) count--;
                    entryReverseEvents++;
                }
                entryState = Beam.CLEAR;
                entryStuck = false;
            }
        }

        private void updateExit(int i, double now, boolean available, boolean seen, boolean enabled) {
            exitAvailable[i] = available;
            if (!available) {
                exitRaw[i] = false;
                exitRawSince[i] = Double.NaN;
                exitStable[i] = false;
                return;
            }
            if (Double.isNaN(exitRawSince[i]) || seen != exitRaw[i]) {
                exitRaw[i] = seen;
                exitRawSince[i] = now;
            }
            double held = now - exitRawSince[i];
            if (seen && !Double.isNaN(driftFixSec) && held >= driftFixSec && count == 0) {
                count = 1;
                driftFixes++;
            }
            if (!isExitConfigured() || held < exitDebounceSec || seen == exitStable[i]) return;
            exitStable[i] = seen;
            if (seen) return; // the ball is still in the robot
            if (!enabled) {
                exitIgnoredClosed++;
                return;
            }
            int bit = 1 << i;
            if (!Double.isNaN(lastExitSec) && now - lastExitSec <= exitMergeWindowSec && (exitClaimed & bit) == 0) {
                exitClaimed |= bit; // same ball, another sensor
                exitMerged++;
                return;
            }
            if (count > 0) count--;
            exitEvents++;
            lastExitSec = now;
            exitClaimed = bit;
        }

        public int getCount() { return count; }

        public boolean isFull() { return count >= MAX_BALLS; }

        /** Sensor states are kept, so a blocked beam does not count again. */
        public void resetCount() {
            count = 0;
            lastExitSec = Double.NaN;
            exitClaimed = 0;
        }

        public void setCount(int n) {
            if (n < 0 || n > MAX_BALLS) throw new IllegalArgumentException("count must be 0.." + MAX_BALLS + ", got " + n);
            count = n;
        }

        public int getEntryEvents() { return entryEvents; }
        public int getEntryReverseEvents() { return entryReverseEvents; }
        public int getEntryIgnoredFull() { return entryIgnoredFull; }
        public int getExitEvents() { return exitEvents; }
        public int getExitMerged() { return exitMerged; }
        public int getExitIgnoredClosed() { return exitIgnoredClosed; }
        public int getDriftFixes() { return driftFixes; }

        public void resetEvents() {
            entryEvents = entryReverseEvents = entryIgnoredFull = exitEvents = exitMerged = exitIgnoredClosed = driftFixes = 0;
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // 3. GATE DELAY
    // ════════════════════════════════════════════════════════════════════════

    /** Times the delay after entering SHOOT. Once open it stays open until INTAKE. */
    public static final class GateLogic {
        public enum GateCommand { OPEN, CLOSED }

        private final double openDelaySec;
        private final boolean requireShooterReady;

        private RobotMode lastMode = null;
        private double shootStart = Double.NaN;
        private boolean open = false;

        public GateLogic(double openDelaySec, boolean requireShooterReady) {
            if (Double.isNaN(openDelaySec) || Double.isInfinite(openDelaySec) || openDelaySec < 0) {
                throw new IllegalArgumentException("openDelaySec must be finite >= 0, got " + openDelaySec);
            }
            this.openDelaySec = openDelaySec;
            this.requireShooterReady = requireShooterReady;
        }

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

        public boolean forceOpen() {
            if (lastMode == RobotMode.SHOOT) open = true;
            return open;
        }

        public boolean isOpen() { return open; }
    }

    // ════════════════════════════════════════════════════════════════════════
    // 4. INTAKE / TRANSFER / GATE CONTROLLER
    // ════════════════════════════════════════════════════════════════════════

    /**
     * Decides intake, transfer and gate each loop.
     * The closed gate can't hold 4 balls against full power, so the transfer is FULL only while the gate is OPEN:
     * - INTAKE: gate closed, transfer LOW.
     * - SHOOT and firing: gate open and transfer FULL in the same loop.
     * - SHOOT, not firing: gate closed, transfer stopped (LOW after a shot).
     * - Unjam held (either mode): gate closed, intake and transfer reversed, nothing fires.
     * Firing = override held, or (Square + READY + gate delay). With EMPTY debounce set it fires without Square.
     * The caller must use Output.requestedMode as its mode for the next loop.
     */
    public static final class IntakeTransferController {
        /** Transfer reverse power while unjamming, 0..1. From the team, UNVERIFIED. Used even while the other powers are unset. */
        public static final double UNJAM_TRANSFER_POWER = 0.2;

        public enum Status {
            /** Unjam held: intake and transfer reversed, gate closed. */
            UNJAM,
            /** Reverse held. The gate still follows the fire condition. */
            MANUAL_REVERSE,
            SENSOR_UNCONFIGURED,
            INTAKING,
            /** 4 balls: intake stopped. */
            FULL,
            WAITING_FOR_GATE,
            /** Wants to fire but the gate has no open position, so firing is blocked. */
            GATE_UNCONFIGURED,
            /** Firing until the top sensor reads empty. It must see a ball first, so balls still on the way are not missed. */
            WAITING_FOR_EMPTY,
            /** Magazine empty: count reset, back to INTAKE. */
            EMPTIED,
            FIRE_OVERRIDE
        }

        public enum TransferLevel {
            /** Not limited by the gate. Unjam uses UNJAM_TRANSFER_POWER. */
            REVERSE,
            STOP,
            /** Allowed with the gate closed. */
            LOW,
            /** Only with the gate open. */
            FULL
        }

        /** NaN = unset. All UNVERIFIED. */
        public static final class Config {
            /** Inches (distance path only). */
            public double sensor1ThresholdIn = Double.NaN;
            public double sensor2ThresholdIn = Double.NaN;
            public double presentDebounceSec = Double.NaN;
            public double absentDebounceSec = Double.NaN;
            /** Seconds. Setting this makes SHOOT fire automatically. */
            public double emptyDebounceSec = Double.NaN;
            /** Seconds the transfer keeps running after the intake stops. */
            public double runOnSec = 0.0;
            /** Seconds after entering SHOOT before firing is allowed. */
            public double gateOpenDelaySec = 0.0;
            public boolean requireShooterReady = false;
            public boolean transferWaitsForGate = true;
            /** Seconds from the gate opening to FULL transfer. */
            public double transferStartDelaySec = 0.0;
            /** 0..1. NaN = 0. */
            public double transferFullPower = Double.NaN;
            /** 0..1, must be <= transferFullPower. NaN = 0. */
            public double transferLowPower = Double.NaN;
            /** Set = count with the digital sensors (V2 TeleOp). Null = the old distance sensors, kept for the tests. */
            public BallCounter.Config digitalCounter = null;
        }

        /** Fill every field each loop. */
        public static final class Inputs {
            public RobotMode mode = RobotMode.INTAKE;
            public double nowSec = 0.0;
            public double sensor1DistIn = Double.NaN;
            public double sensor2DistIn = Double.NaN;
            /** True only if both gate positions are set. */
            public boolean gateConfigured = false;
            public boolean shooterReady = false;
            public boolean manualIntake = false;
            public boolean intakeReverse = false;
            public boolean transferReverse = false;
            /** Reverses both and keeps the gate closed. Wins over every other input. */
            public boolean unjam = false;
            public boolean feed = false;
            /** Fires in SHOOT without waiting for READY or the delays. Still needs a gate that can open. */
            public boolean fireOverride = false;
            public final BallCounter.Readings digital = new BallCounter.Readings();
        }

        public static final class Output {
            /** -1, 0 or +1. */
            public final double intakePower;
            /** Direction only; send transferPower. */
            public final int transferDir;
            public final TransferLevel transferLevel;
            /** The power to send, already limited by the safety rule. */
            public final double transferPower;
            public final GateCommand gate;
            public final RobotMode requestedMode;
            public final Status status;
            public final int count;
            /** False = the count can't be trusted; not zero. */
            public final boolean countAvailable;
            public final boolean fireCondition;

            Output(double intakePower, TransferLevel transferLevel, double transferPower, GateCommand gate,
                   RobotMode requestedMode, Status status, int count, boolean countAvailable,
                   boolean fireCondition) {
                this.intakePower = intakePower;
                this.transferLevel = transferLevel;
                this.transferDir = transferLevel == TransferLevel.REVERSE ? -1
                        : transferLevel == TransferLevel.STOP ? 0 : 1;
                this.transferPower = transferPower;
                this.gate = gate;
                this.requestedMode = requestedMode;
                this.status = status;
                this.count = count;
                this.countAvailable = countAvailable;
                this.fireCondition = fireCondition;
            }

            @Override
            public String toString() {
                return "Output{" + status + ", intake=" + intakePower + ", transfer=" + transferLevel
                        + String.format(Locale.US, " %.2f", transferPower)
                        + ", gate=" + gate + ", fire=" + fireCondition + ", mode=" + requestedMode
                        + ", count=" + count + (countAvailable ? "" : " (unavailable)") + "}";
            }
        }

        private final double t1, t2, emptyDebounceSec, runOnSec;
        private final double transferFullPower, transferLowPower;
        private final boolean requireShooterReady, transferWaitsForGate;
        private final BallPassCounter counter;
        private final BallCounter ballCounter;
        /** Only times the delay after entering SHOOT. */
        private final GateLogic gateDelay;
        private boolean entryOk = false, topValid = false, topPresent = false;
        private boolean gateConfiguredNow = false;

        private RobotMode lastMode = null;
        private double fullSince = Double.NaN;
        private double emptySince = Double.NaN;
        private final double transferStartDelaySec;
        private double gateOpenSince = Double.NaN;
        private boolean startDelayDone = false;
        /** After a shot the transfer goes back to LOW, not STOP. */
        private boolean firedThisSession = false;
        /** The empty timer starts only after a ball was seen at the top. */
        private boolean topBallSeen = false;
        private boolean countResetWarning = false;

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
            transferFullPower = checkPower(c.transferFullPower, "transferFullPower");
            transferLowPower = checkPower(c.transferLowPower, "transferLowPower");
            if (!Double.isNaN(transferFullPower) && !Double.isNaN(transferLowPower)
                    && transferLowPower > transferFullPower) {
                throw new IllegalArgumentException("transferLowPower (" + transferLowPower
                        + ") must be <= transferFullPower (" + transferFullPower + ")");
            }
            requireShooterReady = c.requireShooterReady;
            transferWaitsForGate = c.transferWaitsForGate;
            counter = new BallPassCounter(c.presentDebounceSec, c.absentDebounceSec);
            ballCounter = c.digitalCounter == null ? null : new BallCounter(c.digitalCounter);
            gateDelay = new GateLogic(c.gateOpenDelaySec, false);
        }

        /** THE safety rule: above lowPower only with the gate OPEN. Reverse is never limited. */
        public static double interlockedTransferPower(double requested, GateCommand gate, double lowPower) {
            if (Double.isNaN(requested)) return 0.0;
            if (requested <= 0.0) return requested;
            if (gate == GateCommand.OPEN) return requested;
            double cap = (Double.isNaN(lowPower) || lowPower < 0.0) ? 0.0 : lowPower;
            return Math.min(requested, cap);
        }

        public double getTransferLowPower() { return Double.isNaN(transferLowPower) ? 0.0 : transferLowPower; }
        public double getTransferFullPower() { return Double.isNaN(transferFullPower) ? 0.0 : transferFullPower; }

        /** Also shows a warning, because balls may still be inside (G407). */
        public void resetCount() {
            resetCounter();
            fullSince = Double.NaN;
            countResetWarning = true;
        }

        public int getCount() { return ballCounter != null ? ballCounter.getCount() : counter.getCount(); }

        public boolean isCountAvailable() { return ballCounter == null || ballCounter.isCountAvailable(); }

        public boolean isEntryStuck() { return ballCounter != null && ballCounter.isEntryStuck(); }

        public BallCounter getBallCounter() { return ballCounter; }

        private void resetCounter() {
            if (ballCounter != null) ballCounter.resetCount();
            else counter.reset();
        }

        private boolean isFull() {
            return ballCounter != null ? ballCounter.isFull() : counter.isFull();
        }

        private boolean topValidFromInputs(Inputs in) {
            if (ballCounter != null) {
                for (boolean a : in.digital.exitAvailable) if (a) return true;
                return false;
            }
            return isFinite(t2) && isFinite(in.sensor2DistIn);
        }

        /** The one counting step per loop. Exits count only while the gate is open. */
        private void stepCounter(Inputs in, double now, RobotMode mode, GateCommand gate) {
            boolean intakeReverse = in.intakeReverse || in.unjam;
            boolean reverse = intakeReverse || in.transferReverse;
            if (ballCounter != null) {
                boolean exitEnabled = mode == RobotMode.SHOOT && gate == GateCommand.OPEN;
                ballCounter.update(now, in.digital, intakeReverse, in.transferReverse && !intakeReverse,
                        exitEnabled);
                entryOk = ballCounter.isCountAvailable();
                topValid = ballCounter.isAnyExitAvailable();
                topPresent = ballCounter.isAnyExitSeen();
                return;
            }
            entryOk = counter.isConfigured() && isFinite(t1) && isFinite(in.sensor1DistIn);
            if (reverse ? intakeReverse && entryOk : entryOk) {
                if (reverse) counter.updateReverse(in.sensor1DistIn <= t1, now);
                else         counter.update(in.sensor1DistIn <= t1, now);
            } else {
                counter.clearTimers();
            }
            topValid = isFinite(t2) && isFinite(in.sensor2DistIn);
            topPresent = topValid && in.sensor2DistIn <= t2;
        }

        public static final String COUNT_RESET_WARNING = "count reset: balls may still be held, G407";

        /** After a manual reset the real count may be higher (G407). Cleared when the magazine is confirmed empty. */
        public boolean isCountResetWarning() { return countResetWarning; }

        public boolean isTopBallSeen() { return topBallSeen; }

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
                firedThisSession = false;
            }
            lastMode = mode;
            gateConfiguredNow = in.gateConfigured;

            // Decided before counting, so exits use this loop's gate.
            boolean delayDone = gateDelay.update(mode, now, true) == GateCommand.OPEN;
            boolean reverse = in.intakeReverse || in.transferReverse;
            boolean autoPath = topValidFromInputs(in) && isFinite(emptyDebounceSec);
            boolean readyOk = !requireShooterReady || in.shooterReady;
            boolean override = mode == RobotMode.SHOOT && in.fireOverride;
            // Reverse wins for the motors but does not change the gate.
            boolean fire = mode == RobotMode.SHOOT && !in.unjam
                    && (override || ((autoPath || in.feed) && readyOk && delayDone));
            GateCommand gate = (fire && in.gateConfigured) ? GateCommand.OPEN : GateCommand.CLOSED;
            if (gate == GateCommand.OPEN && Double.isNaN(gateOpenSince)) gateOpenSince = now;

            stepCounter(in, now, mode, gate); // the only counting step per loop
            if (mode == RobotMode.SHOOT && topPresent) topBallSeen = true;

            if (in.unjam) {
                fullSince = Double.NaN;
                emptySince = Double.NaN;
                resetStartDelay(); // the gate closed, so the transfer waits for it again
                topBallSeen = false; // balls moved down: not seeing one at the top is not "empty"
                return out(-1, TransferLevel.REVERSE, GateCommand.CLOSED, mode, Status.UNJAM, false);
            }

            // Never forward while a reverse is held.
            if (reverse) {
                fullSince = Double.NaN;
                emptySince = Double.NaN;
                return out(in.intakeReverse ? -1 : 0,
                        in.transferReverse ? TransferLevel.REVERSE : TransferLevel.STOP,
                        gate, mode, Status.MANUAL_REVERSE, fire);
            }

            if (mode == RobotMode.INTAKE) {
                if (!entryOk) {
                    boolean m = in.manualIntake;
                    return out(m ? 1 : 0, m ? TransferLevel.LOW : TransferLevel.STOP,
                            GateCommand.CLOSED, mode, Status.SENSOR_UNCONFIGURED, false);
                }
                if (!isFull()) {
                    fullSince = Double.NaN;
                    return out(1, TransferLevel.LOW, GateCommand.CLOSED, mode, Status.INTAKING, false);
                }
                if (Double.isNaN(fullSince)) fullSince = now;
                TransferLevel t = (now - fullSince < runOnSec) ? TransferLevel.LOW : TransferLevel.STOP;
                return out(0, t, GateCommand.CLOSED, mode, Status.FULL, false); // no manual intake when full (G407)
            }

            // Balls taken in during SHOOT count too (G407).
            int manual = in.manualIntake ? 1 : 0;
            TransferLevel idle = firedThisSession ? TransferLevel.LOW : TransferLevel.STOP;

            // Skips every wait, and does not switch to INTAKE while held.
            if (override) {
                startDelayDone = true;
                emptySince = Double.NaN;
                return out(1, TransferLevel.FULL, gate, mode, Status.FIRE_OVERRIDE, true);
            }

            if (!autoPath) {
                // No top sensor: fire with Square.
                emptySince = Double.NaN;
                return fire
                        ? out(1, firingLevel(gate, now, idle), gate, mode, Status.SENSOR_UNCONFIGURED, true)
                        : out(manual, idle, GateCommand.CLOSED, mode, Status.SENSOR_UNCONFIGURED, false);
            }
            if (!fire) {
                emptySince = Double.NaN;
                return out(manual, idle, GateCommand.CLOSED, mode, Status.WAITING_FOR_GATE, false);
            }
            if (gate != GateCommand.OPEN) {
                // The gate can't open: the transfer stays at LOW.
                emptySince = Double.NaN;
                return out(1, TransferLevel.FULL, gate, mode, Status.GATE_UNCONFIGURED, true);
            }
            TransferLevel level = firingLevel(gate, now, idle);
            if (level != TransferLevel.FULL) {
                emptySince = Double.NaN;
                return out(1, level, gate, mode, Status.WAITING_FOR_GATE, true);
            }

            if (topPresent || !topBallSeen) {
                // A ball is at the top, or none has arrived yet.
                emptySince = Double.NaN;
            } else {
                if (Double.isNaN(emptySince)) emptySince = now;
                if (now - emptySince >= emptyDebounceSec) {
                    resetCounter();
                    countResetWarning = false;
                    emptySince = Double.NaN;
                    fullSince = Double.NaN;
                    lastMode = RobotMode.INTAKE;
                    resetStartDelay();
                    topBallSeen = false;
                    firedThisSession = false;
                    gateDelay.update(RobotMode.INTAKE, now, true);
                    return out(0, TransferLevel.STOP, GateCommand.CLOSED, RobotMode.INTAKE, Status.EMPTIED, false);
                }
            }
            return out(1, TransferLevel.FULL, gate, mode, Status.WAITING_FOR_EMPTY, true);
        }

        /** FULL, except during the start delay. */
        private TransferLevel firingLevel(GateCommand gate, double now, TransferLevel idle) {
            if (gate != GateCommand.OPEN || !transferWaitsForGate) return TransferLevel.FULL;
            if (!startDelayDone && now - gateOpenSince >= transferStartDelaySec) startDelayDone = true;
            return startDelayDone ? TransferLevel.FULL : idle;
        }

        private void resetStartDelay() {
            gateOpenSince = Double.NaN;
            startDelayDone = false;
        }

        /** THE ONLY place an Output is built, so nothing can skip the gate / transfer safety rule. */
        private Output out(double intake, TransferLevel requested, GateCommand gate, RobotMode outMode,
                           Status s, boolean fire) {
            GateCommand g = (gate == GateCommand.OPEN && fire && gateConfiguredNow
                    && lastMode == RobotMode.SHOOT && outMode == RobotMode.SHOOT)
                    ? GateCommand.OPEN : GateCommand.CLOSED;
            TransferLevel level = (requested == TransferLevel.FULL && g != GateCommand.OPEN)
                    ? TransferLevel.LOW : requested;
            double wanted = s == Status.UNJAM ? -UNJAM_TRANSFER_POWER : levelPower(level);
            double power = interlockedTransferPower(wanted, g, transferLowPower);
            if (level == TransferLevel.FULL) firedThisSession = true;
            return new Output(intake, level, power, g, outMode, s, getCount(), isCountAvailable(), fire);
        }

        private double levelPower(TransferLevel level) {
            switch (level) {
                case FULL:    return getTransferFullPower();
                case LOW:     return getTransferLowPower();
                case REVERSE: return -getTransferFullPower();
                default:      return 0.0;
            }
        }

        private static double checkPower(double v, String name) {
            if (!Double.isNaN(v) && (v < 0 || v > 1)) {
                throw new IllegalArgumentException(name + " must be NaN (unset) or 0..1, got " + v);
            }
            return v;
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

    // ════════════════════════════════════════════════════════════════════════
    // 5. SHOOT SEQUENCE
    // ════════════════════════════════════════════════════════════════════════

    /**
     * Button states: Square = spin up, then hold a NEW Square press to fire once READY.
     * Triangle = intake, Circle = stop. A Square held since the spin-up does not fire.
     */
    public static final class ShootSequence {
        public enum State { IDLE, INTAKE, REVVING, READY, FIRING }

        private final double revSeconds;
        private State state = State.IDLE;
        private double revStartSec = Double.NaN;
        private boolean killed = false;

        /** Fake spin-up time for a robot without flywheels. Invalid = never READY. */
        public ShootSequence(double revSeconds) {
            this.revSeconds = revSeconds;
        }

        public State update(double nowSec, boolean trianglePress, boolean circlePress,
                            boolean squarePress, boolean squareHeld) {
            return update(nowSec, trianglePress, circlePress, squarePress, squareHeld, null);
        }

        /** flywheelReady null = no flywheels, use the fake timer. */
        public State update(double nowSec, boolean trianglePress, boolean circlePress,
                            boolean squarePress, boolean squareHeld, Boolean flywheelReady) {
            if (circlePress) {
                leaveShoot(State.IDLE);
                killed = true;
                return state;
            }
            if (trianglePress) {
                leaveShoot(State.INTAKE);
                return state;
            }
            switch (state) {
                case IDLE:
                case INTAKE:
                    if (squarePress) startRev(nowSec);
                    break;
                case REVVING:
                    if (flywheelReady != null ? flywheelReady : revTimeDone(nowSec)) state = State.READY;
                    break;
                case READY:
                    if (squarePress && squareHeld) state = State.FIRING;
                    break;
                case FIRING:
                    if (!squareHeld) state = State.READY;
                    break;
            }
            return state;
        }

        public void toggleShootMode(double nowSec) {
            if (isShootMode()) leaveShoot(State.IDLE);
            else startRev(nowSec);
        }

        /** The magazine is empty. */
        public void shootEnded() {
            if (isShootMode()) leaveShoot(State.IDLE);
        }

        private void startRev(double nowSec) {
            state = State.REVVING;
            revStartSec = nowSec;
            killed = false;
        }

        private void leaveShoot(State next) {
            state = next;
            revStartSec = Double.NaN;
            killed = false;
        }

        public State getState() { return state; }

        /** Circle was pressed; the turret gets no target. */
        public boolean isKilled() { return killed; }

        public RobotMode mode() { return isShootMode() ? RobotMode.SHOOT : RobotMode.INTAKE; }

        public boolean isShootMode() {
            return state == State.REVVING || state == State.READY || state == State.FIRING;
        }

        public boolean isRevDone() {
            return state == State.READY || state == State.FIRING;
        }

        public double revRemainingSec(double nowSec) {
            if (state != State.REVVING || !validRev() || !finite(nowSec) || !finite(revStartSec)) {
                return Double.NaN;
            }
            return Math.max(0.0, revSeconds - (nowSec - revStartSec));
        }

        public boolean validRev() {
            return finite(revSeconds) && revSeconds >= 0.0;
        }

        private boolean revTimeDone(double nowSec) {
            return validRev() && finite(nowSec) && finite(revStartSec) && nowSec - revStartSec >= revSeconds;
        }

        private static boolean finite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }
    }

    /** The unjam button: on while held. A kill press stops it until it is released and held again. */
    public static final class UnjamHold {
        private boolean blocked = true; // one held through Start does not count

        public boolean update(boolean held, boolean killPress) {
            if (!held) blocked = false;
            else if (killPress) blocked = true;
            return held && !blocked;
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // 6. ONE LOOP
    // ════════════════════════════════════════════════════════════════════════

    public static final class CycleResult {
        /** Mode for the next loop. */
        public final RobotMode mode;
        public final IntakeTransferController.Output intake;
        /** Null without a shooter. */
        public final FlywheelController.Output flywheel;
        /** 0 unless still in SHOOT. */
        public final double flywheelPower;
        /** Null without a shooter. Position NaN = send nothing. */
        public final HoodSelector.Result hood;
        public final boolean shooterReady;

        CycleResult(RobotMode mode, IntakeTransferController.Output intake,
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

    /** Flywheel, then controller, then hood. V2 TeleOp and the cycle test both use this order. */
    public static CycleResult cycleStep(RobotMode mode, double nowSec, double distanceIn, double measuredTps,
                                        IntakeTransferController.Inputs in,
                                        IntakeTransferController itc,
                                        FlywheelController flywheel, HoodSelector hood, DistanceTable hoodTable) {
        return cycleStep(mode, nowSec, distanceIn, measuredTps, measuredTps, in, itc, flywheel, hood, hoodTable);
    }

    public static CycleResult cycleStep(RobotMode mode, double nowSec, double distanceIn, double tps1, double tps2,
                                        IntakeTransferController.Inputs in,
                                        IntakeTransferController itc,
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
        IntakeTransferController.Output io = itc.update(in);
        RobotMode next = io.requestedMode;

        double power = (fly != null && next == RobotMode.SHOOT) ? fly.power : 0;
        HoodSelector.Result h = shooter ? hood.select(next, distanceIn, hoodTable) : null;
        return new CycleResult(next, io, fly, power, h, ready);
    }

    /** Without flywheels, feedWithoutShooter = true feeds without waiting; false never feeds. */
    public static boolean requireShooterReady(boolean require, boolean flywheelConfigured,
                                              boolean feedWithoutShooter) {
        return require && (flywheelConfigured || !feedWithoutShooter);
    }
}
