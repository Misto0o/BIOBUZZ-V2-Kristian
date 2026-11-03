package org.firstinspires.ftc.teamcode.Utils;

/**
 * Debounced ball-pass counter for the intake entry sensor (Stage E Part 1): pure logic,
 * no hardware, unit-tested on a PC. NOT verified on the robot.
 *
 * One count per pass: "present" must hold for presentDebounceSec to count (+1, capped at
 * MAX_BALLS), then "absent" must hold for absentDebounceSec before the next count can happen.
 * Debounce times are UNVERIFIED placeholders chosen by the caller; NaN = unset, and then
 * update() never counts (isConfigured() is false).
 */
public final class BallPassCounter {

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
        checkTime(nowSec);
        if (!isConfigured()) return count;

        if (present) {
            absentSince = Double.NaN;
            if (Double.isNaN(presentSince)) presentSince = nowSec;
            if (armed && nowSec - presentSince >= presentDebounceSec) {
                if (count < MAX_BALLS) count++;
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
