package org.firstinspires.ftc.teamcode.Utils;

/**
 * One turret control loop (Stage C Part 2, pure logic). NOT verified on the robot.
 *
 * Each update(): read the raw encoder, update the tracker, compute power with the
 * controller, send it to the output. Nothing moves unless the turret is homed and the
 * limits and target are set (the controller returns 0 otherwise).
 *
 * Target and limits start as NaN (unset).
 */
public final class TurretLoop {

    private final RawAngleSource source;
    private final TurretEncoderTracker tracker;
    private final TurretController controller;
    private final PowerOutput output;

    private double targetDeg = Double.NaN;
    private double minDeg = Double.NaN;
    private double maxDeg = Double.NaN;
    private double lastPower = 0.0;

    public TurretLoop(RawAngleSource source, TurretEncoderTracker tracker,
                      TurretController controller, PowerOutput output) {
        if (source == null || tracker == null || controller == null || output == null) {
            throw new IllegalArgumentException("TurretLoop arguments must not be null");
        }
        this.source = source;
        this.tracker = tracker;
        this.controller = controller;
        this.output = output;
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
        double power = controller.calculate(tracker.isHomed(), tracker.getTurretAngleDeg(),
                targetDeg, minDeg, maxDeg, dtSec);
        send(power);
        return power;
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
     * @return false (and stays as before) if the fresh reading is NaN/invalid
     */
    public boolean home(double knownDeg) {
        tracker.update(source.readRawDegrees());
        if (!tracker.lastReadingValid()) return false;
        tracker.setHome(knownDeg);
        controller.reset();
        return true;
    }

    /** See {@link TurretEncoderTracker#snapshot()}. */
    public TurretEncoderTracker.Snapshot snapshot() {
        return tracker.snapshot();
    }

    /**
     * Restores the homed state from a snapshot using a fresh encoder reading.
     * See {@link TurretEncoderTracker#restoreFrom}. toleranceDeg is in encoder degrees, UNVERIFIED.
     */
    public boolean restore(TurretEncoderTracker.Snapshot snap, double toleranceDeg) {
        boolean ok = tracker.restoreFrom(snap, source.readRawDegrees(), toleranceDeg);
        if (ok) controller.reset();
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
