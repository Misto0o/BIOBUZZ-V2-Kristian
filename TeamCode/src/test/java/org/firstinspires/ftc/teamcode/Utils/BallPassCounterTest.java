package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.BallPassCounter;

// Debounce times below are arbitrary TEST values, not robot values.
public class BallPassCounterTest {

    private static final double DEB = 0.05;

    /** One full pass starting at t: present, then absent, each held for 2*DEB. Returns end time. */
    private static double pass(BallPassCounter c, double t) {
        c.update(true, t);
        c.update(true, t + 2 * DEB);
        c.update(false, t + 3 * DEB);
        c.update(false, t + 5 * DEB);
        return t + 6 * DEB;
    }

    @Test
    public void shortBlipDoesNotCount() {
        BallPassCounter c = new BallPassCounter(DEB, DEB);
        c.update(true, 0.0);
        c.update(true, 0.02);
        c.update(false, 0.04);
        c.update(false, 1.0);
        assertEquals(0, c.getCount());
    }

    @Test
    public void heldBallCountsOnce() {
        BallPassCounter c = new BallPassCounter(DEB, DEB);
        for (int i = 0; i <= 100; i++) c.update(true, i * 0.01);
        assertEquals(1, c.getCount());
    }

    @Test
    public void noSecondCountUntilRearmedByAbsentPeriod() {
        BallPassCounter c = new BallPassCounter(DEB, DEB);
        c.update(true, 0.0);
        c.update(true, 0.06);      // count 1
        c.update(false, 0.07);     // absent, but not long enough
        c.update(true, 0.08);
        c.update(true, 0.20);
        assertEquals(1, c.getCount());
        c.update(false, 0.30);
        c.update(false, 0.36);     // re-armed
        c.update(true, 0.40);
        c.update(true, 0.46);
        assertEquals(2, c.getCount());
    }

    @Test
    public void fourPassesIsFullAndFifthIsCapped() {
        BallPassCounter c = new BallPassCounter(DEB, DEB);
        double t = 0;
        for (int i = 0; i < 4; i++) t = pass(c, t);
        assertEquals(4, c.getCount());
        assertTrue(c.isFull());
        pass(c, t);
        assertEquals(BallPassCounter.MAX_BALLS, c.getCount());
    }

    @Test
    public void zeroDebounceCountsImmediately() {
        BallPassCounter c = new BallPassCounter(0, 0);
        c.update(true, 0);
        assertEquals(1, c.getCount());
        c.update(false, 0.01);
        c.update(true, 0.02);
        assertEquals(2, c.getCount());
    }

    @Test
    public void resetClearsCountAndRearms() {
        BallPassCounter c = new BallPassCounter(DEB, DEB);
        c.update(true, 0);
        c.update(true, 2 * DEB); // count 1, disarmed
        c.reset();
        assertEquals(0, c.getCount());
        c.update(true, 1.0);
        c.update(true, 1.0 + 2 * DEB);
        assertEquals(1, c.getCount());
    }

    @Test
    public void setCount() {
        BallPassCounter c = new BallPassCounter(DEB, DEB);
        c.setCount(3);
        assertEquals(3, c.getCount());
        c.setCount(4);
        assertTrue(c.isFull());
    }

    @Test(expected = IllegalArgumentException.class)
    public void setCountAboveMaxThrows() {
        new BallPassCounter(DEB, DEB).setCount(5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void setCountNegativeThrows() {
        new BallPassCounter(DEB, DEB).setCount(-1);
    }

    @Test
    public void nanDebounceIsUnconfiguredAndNeverCounts() {
        BallPassCounter a = new BallPassCounter(Double.NaN, DEB);
        BallPassCounter b = new BallPassCounter(DEB, Double.NaN);
        assertFalse(a.isConfigured());
        assertFalse(b.isConfigured());
        for (int i = 0; i < 50; i++) {
            a.update(i % 2 == 0, i * 0.1);
            b.update(i % 2 == 0, i * 0.1);
        }
        assertEquals(0, a.getCount());
        assertEquals(0, b.getCount());
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeDebounceThrows() {
        new BallPassCounter(-0.1, DEB);
    }

    @Test(expected = IllegalArgumentException.class)
    public void infiniteDebounceThrows() {
        new BallPassCounter(DEB, Double.POSITIVE_INFINITY);
    }

    // ── Run 3, review R4: clearTimers() for loops that skip update() ──

    @Test
    public void clearTimersRestartsThePresentDebounce() {
        BallPassCounter c = new BallPassCounter(DEB, DEB);
        c.update(true, 0.0);            // present timer starts at 0
        c.clearTimers();                // e.g. a SHOOT or invalid-reading gap
        c.update(true, 1.0);            // one sample after the gap must NOT count at once
        assertEquals(0, c.getCount());
        c.update(true, 1.0 + 2 * DEB);  // held for the debounce: counts
        assertEquals(1, c.getCount());
    }

    @Test
    public void clearTimersRestartsTheAbsentDebounce() {
        BallPassCounter c = new BallPassCounter(DEB, DEB);
        c.update(true, 0.0);
        c.update(true, 0.06);           // count 1, disarmed
        c.update(false, 0.10);          // absent timer starts at 0.10
        c.clearTimers();
        c.update(false, 1.0);           // must not re-arm on one sample after the gap
        c.update(true, 1.01);
        c.update(true, 1.20);
        assertEquals(1, c.getCount());
    }

    @Test
    public void clearTimersKeepsCountAndArmedState() {
        BallPassCounter c = new BallPassCounter(0, 0);
        c.update(true, 0);
        c.clearTimers();
        assertEquals(1, c.getCount());
        c.update(true, 0.01);           // still disarmed: same ball, no second count
        assertEquals(1, c.getCount());
    }

    // ── Run 3, review R5: updateReverse() counts DOWN with the same debounces ──

    @Test
    public void reversePassCountsDownOnceWithFloorZero() {
        BallPassCounter c = new BallPassCounter(DEB, DEB);
        c.setCount(2);
        c.updateReverse(true, 0.0);
        c.updateReverse(true, 2 * DEB);               // held: -1
        assertEquals(1, c.getCount());
        c.updateReverse(true, 4 * DEB);               // same ball still there: no second -1
        assertEquals(1, c.getCount());
        c.updateReverse(false, 5 * DEB);
        c.updateReverse(false, 7 * DEB);              // re-armed
        c.updateReverse(true, 8 * DEB);
        c.updateReverse(true, 10 * DEB);
        assertEquals(0, c.getCount());
        c.updateReverse(false, 11 * DEB);
        c.updateReverse(false, 13 * DEB);
        c.updateReverse(true, 14 * DEB);
        c.updateReverse(true, 16 * DEB);
        assertEquals(0, c.getCount());                // floor 0
    }

    @Test
    public void reverseBlipDoesNotCountDown() {
        BallPassCounter c = new BallPassCounter(DEB, DEB);
        c.setCount(2);
        c.updateReverse(true, 0.0);
        c.updateReverse(true, 0.02);
        c.updateReverse(false, 0.04);
        c.updateReverse(false, 1.0);
        assertEquals(2, c.getCount());
    }

    @Test
    public void reverseUnconfiguredNeverCountsDown() {
        BallPassCounter c = new BallPassCounter(Double.NaN, DEB);
        c.setCount(3);
        for (int i = 0; i < 50; i++) c.updateReverse(i % 2 == 0, i * 0.1);
        assertEquals(3, c.getCount());
    }

    @Test(expected = IllegalArgumentException.class)
    public void reverseNanTimeThrows() {
        new BallPassCounter(DEB, DEB).updateReverse(true, Double.NaN);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanTimeThrows() {
        new BallPassCounter(DEB, DEB).update(true, Double.NaN);
    }
}
