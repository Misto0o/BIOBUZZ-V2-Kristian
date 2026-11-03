package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.GateLogic.GateCommand;

/**
 * Intake + transfer + gate decisions for one loop (Stage E Part 1): pure logic, no hardware,
 * unit-tested on a PC. NOT verified on the robot.
 *
 * Sensor 1 (intake entry) counts balls; sensor 2 (top of magazine) detects empty. A ball is
 * "present" when distance <= threshold (the REV Color Sensor V3 reads 6.0 in when it sees
 * nothing). All thresholds and debounces are UNVERIFIED placeholders; NaN = unset.
 *
 * Status priority (first match wins): MANUAL_REVERSE, then per mode (see README).
 * The caller must adopt Output.requestedMode as its mode for the next loop.
 */
public final class IntakeTransferController {

    public enum Status {
        /** A reverse button is held. Count reset to 0. */
        MANUAL_REVERSE,
        /** The sensor this mode needs has a NaN threshold/debounce/reading. Manual only. */
        SENSOR_UNCONFIGURED,
        /** INTAKE, fewer than MAX_BALLS counted: intake and transfer run. */
        INTAKING,
        /** INTAKE, MAX_BALLS counted: intake stopped; transfer runs on for runOnSec. */
        FULL,
        /** SHOOT: transfer held until the gate is open (and shooterReady, if required). */
        WAITING_FOR_GATE,
        /** SHOOT: gate not configured; transfer runs anyway (not held up). */
        GATE_UNCONFIGURED,
        /** SHOOT: transfer running until sensor 2 reads empty for emptyDebounceSec. */
        WAITING_FOR_EMPTY,
        /** SHOOT: empty confirmed this loop. Count reset; requestedMode = INTAKE. */
        EMPTIED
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
        requireShooterReady = c.requireShooterReady;
        transferWaitsForGate = c.transferWaitsForGate;
        counter = new BallPassCounter(c.presentDebounceSec, c.absentDebounceSec);
        gateLogic = new GateLogic(c.gateOpenDelaySec, c.requireShooterReady);
    }

    /** Manual count reset (caller detects the button edge). */
    public void resetCount() {
        counter.reset();
        fullSince = Double.NaN;
    }

    public int getCount() { return counter.getCount(); }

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
        }
        lastMode = mode;
        GateCommand gate = gateLogic.update(mode, now, in.shooterReady);

        // Manual reverse overrides everything, only while held. Resets the count.
        if (in.intakeReverse || in.transferReverse) {
            counter.reset();
            fullSince = Double.NaN;
            emptySince = Double.NaN;
            return out(in.intakeReverse ? -1 : 0, in.transferReverse ? -1 : 0,
                    gate, mode, Status.MANUAL_REVERSE);
        }

        if (mode == RobotMode.INTAKE) {
            if (!counter.isConfigured() || !isFinite(t1) || !isFinite(in.sensor1DistIn)) {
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

        // SHOOT
        int intake = in.manualIntake ? 1 : 0;
        boolean gateOk = !transferWaitsForGate || !in.gateConfigured || gate == GateCommand.OPEN;
        boolean readyOk = !requireShooterReady || in.shooterReady;
        boolean allowed = gateOk && readyOk;

        if (!isFinite(t2) || !isFinite(emptyDebounceSec) || !isFinite(in.sensor2DistIn)) {
            emptySince = Double.NaN;
            int t = (allowed && in.feed) ? 1 : 0;
            return out(intake, t, gate, mode, Status.SENSOR_UNCONFIGURED);
        }
        if (!allowed) {
            emptySince = Double.NaN;
            return out(intake, 0, gate, mode, Status.WAITING_FOR_GATE);
        }

        if (in.sensor2DistIn <= t2) {
            emptySince = Double.NaN;
        } else {
            if (Double.isNaN(emptySince)) emptySince = now;
            if (now - emptySince >= emptyDebounceSec) {
                counter.reset();
                emptySince = Double.NaN;
                fullSince = Double.NaN;
                lastMode = RobotMode.INTAKE;
                GateCommand closed = gateLogic.update(RobotMode.INTAKE, now, in.shooterReady);
                return out(0, 0, closed, RobotMode.INTAKE, Status.EMPTIED);
            }
        }
        return out(intake, 1, gate, mode,
                in.gateConfigured ? Status.WAITING_FOR_EMPTY : Status.GATE_UNCONFIGURED);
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
