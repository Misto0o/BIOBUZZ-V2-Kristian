package org.firstinspires.ftc.teamcode.Utils;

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
public final class TurretEncoderTracker {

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
