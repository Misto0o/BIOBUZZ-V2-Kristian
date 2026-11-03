package org.firstinspires.ftc.teamcode.Utils;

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
public final class TurretController {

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
