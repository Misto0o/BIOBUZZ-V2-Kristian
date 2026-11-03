package org.firstinspires.ftc.teamcode.Utils;

/**
 * Helps pick a "ball present" distance threshold (Stage E Part 3): pure logic, no hardware,
 * unit-tested on a PC. Used by tuning/V2BallSensorTuning.
 *
 * Collect distance samples with the sensor empty and with a ball present. If every ball
 * reading is below every empty reading, the suggested threshold is the midpoint of the gap.
 * The suggestion is only a starting point (UNVERIFIED); a person decides the real value.
 */
public final class ThresholdCapture {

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

    public void reset() {
        emptyMin = emptyMax = ballMin = ballMax = Double.NaN;
        emptyCount = ballCount = 0;
    }

    public double getEmptyMin() { return emptyMin; }
    public double getEmptyMax() { return emptyMax; }
    public double getBallMin() { return ballMin; }
    public double getBallMax() { return ballMax; }
    public int getEmptyCount() { return emptyCount; }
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

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
