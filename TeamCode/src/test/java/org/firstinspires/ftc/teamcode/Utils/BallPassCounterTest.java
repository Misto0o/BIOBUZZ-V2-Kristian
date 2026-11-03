package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.BallPassCounter;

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

    @Test(expected = IllegalArgumentException.class)
    public void nanTimeThrows() {
        new BallPassCounter(DEB, DEB).update(true, Double.NaN);
    }
}
