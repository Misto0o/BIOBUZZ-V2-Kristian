package org.firstinspires.ftc.teamcode.tuning.throwaway;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.tuning.throwaway.V2PinpointCheck.PushLogic;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2PinpointCheck.PushLogic.PushTest;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2PinpointCheck.PushLogic.Trend;
import org.junit.Test;

// Thresholds and readings are arbitrary TEST values. Moved from BringUpLogicTest with the code.
public class PushTestTest {

    private static final double EPS = 1e-9;
    private static final double NAN = Double.NaN;

    // ── PushTest ────────────────────────────────────────────────────────────

    @Test
    public void trend() {
        assertEquals(Trend.UNSET, PushLogic.trend(5, NAN));
        assertEquals(Trend.RISING, PushLogic.trend(2, 2));
        assertEquals(Trend.FALLING, PushLogic.trend(-3, 2));
        assertEquals(Trend.TOO_SMALL, PushLogic.trend(1, 2));
        assertEquals(Trend.UNSET, PushLogic.trend(NAN, 2));
    }

    @Test
    public void angleDiff() {
        assertEquals(20, PushLogic.angleDiffDeg(10, -10), EPS);
        assertEquals(20, PushLogic.angleDiffDeg(-170, 170), EPS);
        assertEquals(-20, PushLogic.angleDiffDeg(170, -170), EPS);
        assertEquals(180, PushLogic.angleDiffDeg(180, 0), EPS);
    }

    @Test
    public void pushForward() {
        PushTest t = new PushTest();
        assertEquals(Trend.UNSET, t.verdict(1, 5));
        t.begin(PushTest.Kind.PUSH_FORWARD, 10, 20, 0);
        t.update(13, 20.2, 0);
        assertEquals(3, t.getDx(), EPS);
        assertEquals(Trend.RISING, t.verdict(1, 5));
        assertEquals("OK", t.advice(1, 5));
        t.update(7, 20, 0);
        assertEquals(Trend.FALLING, t.verdict(1, 5));
        assertTrue(t.advice(1, 5).contains("X (first) argument"));
    }

    @Test
    public void pushLeftFalling() {
        PushTest t = new PushTest();
        t.begin(PushTest.Kind.PUSH_LEFT, 0, 0, 0);
        t.update(0, -4, 0);
        assertEquals(Trend.FALLING, t.verdict(1, 5));
        assertTrue(t.advice(1, 5).contains("Y (second) argument"));
    }

    @Test
    public void swappedAxes() {
        PushTest t = new PushTest();
        t.begin(PushTest.Kind.PUSH_FORWARD, 0, 0, 0);
        t.update(0.2, 5, 0);
        assertTrue(t.axesLookSwapped(1));
        assertTrue(t.advice(1, 5).contains("swapped"));
        assertFalse(t.axesLookSwapped(NAN));
    }

    @Test
    public void rotateAcrossWrap() {
        PushTest t = new PushTest();
        t.begin(PushTest.Kind.ROTATE_CCW, 0, 0, 170);
        t.update(0, 0, 179);
        t.update(0, 0, -175);   // crossed 180: +6
        t.update(0, 0, -100);   // +75
        assertEquals(90, t.getDHeading(), EPS);
        assertEquals(Trend.RISING, t.verdict(1, 5));
        PushTest u = new PushTest();
        u.begin(PushTest.Kind.ROTATE_CCW, 0, 0, 0);
        u.update(0, 0, -30);
        assertTrue(u.advice(1, 5).contains("no fix in code"));
    }

    @Test
    public void unsetThresholdsGiveNoVerdict() {
        PushTest t = new PushTest();
        t.begin(PushTest.Kind.PUSH_FORWARD, 0, 0, 0);
        t.update(5, 0, 0);
        assertEquals(Trend.UNSET, t.verdict(NAN, NAN));
        assertTrue(t.advice(NAN, NAN).contains("MIN_MOVE_IN"));
    }



}
