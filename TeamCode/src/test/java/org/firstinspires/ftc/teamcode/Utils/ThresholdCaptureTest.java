package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.ThresholdCapture;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

// Distances below are arbitrary TEST values, not robot values.
public class ThresholdCaptureTest {

    private static final double EPS = 1e-9;

    @Test
    public void tracksMinMaxAndCounts() {
        ThresholdCapture c = new ThresholdCapture();
        c.addEmpty(5.0);
        c.addEmpty(6.0);
        c.addEmpty(4.5);
        c.addBall(1.2);
        c.addBall(0.8);
        assertEquals(4.5, c.getEmptyMin(), EPS);
        assertEquals(6.0, c.getEmptyMax(), EPS);
        assertEquals(0.8, c.getBallMin(), EPS);
        assertEquals(1.2, c.getBallMax(), EPS);
        assertEquals(3, c.getEmptyCount());
        assertEquals(2, c.getBallCount());
    }

    @Test
    public void ignoresNaNAndInfinite() {
        ThresholdCapture c = new ThresholdCapture();
        c.addEmpty(Double.NaN);
        c.addBall(Double.POSITIVE_INFINITY);
        assertEquals(0, c.getEmptyCount());
        assertEquals(0, c.getBallCount());
        assertTrue(Double.isNaN(c.getEmptyMin()));
        assertTrue(Double.isNaN(c.getBallMax()));
    }

    @Test
    public void suggestsMidpointOfGap() {
        ThresholdCapture c = new ThresholdCapture();
        c.addEmpty(5.0);
        c.addEmpty(6.0);
        c.addBall(1.0);
        c.addBall(2.0);
        assertEquals(3.5, c.suggestThresholdIn(), EPS);
        assertEquals(1.5, c.marginIn(), EPS);
        assertFalse(c.hasOverlap());
    }

    @Test
    public void noSuggestionWithoutBothSets() {
        ThresholdCapture c = new ThresholdCapture();
        assertTrue(Double.isNaN(c.suggestThresholdIn()));
        c.addEmpty(5.0);
        assertTrue(Double.isNaN(c.suggestThresholdIn()));
        assertTrue(Double.isNaN(c.marginIn()));
        assertFalse(c.hasOverlap());

        ThresholdCapture d = new ThresholdCapture();
        d.addBall(1.0);
        assertTrue(Double.isNaN(d.suggestThresholdIn()));
    }

    @Test
    public void overlapGivesNoSuggestion() {
        ThresholdCapture c = new ThresholdCapture();
        c.addEmpty(3.0);
        c.addBall(4.0);
        assertTrue(c.hasOverlap());
        assertTrue(Double.isNaN(c.suggestThresholdIn()));
        assertTrue(Double.isNaN(c.marginIn()));
    }

    @Test
    public void touchingRangesCountAsOverlap() {
        ThresholdCapture c = new ThresholdCapture();
        c.addEmpty(3.0);
        c.addBall(3.0);
        assertTrue(c.hasOverlap());
        assertTrue(Double.isNaN(c.suggestThresholdIn()));
    }

    @Test
    public void resetClearsEverything() {
        ThresholdCapture c = new ThresholdCapture();
        c.addEmpty(5.0);
        c.addBall(1.0);
        c.reset();
        assertEquals(0, c.getEmptyCount());
        assertEquals(0, c.getBallCount());
        assertTrue(Double.isNaN(c.suggestThresholdIn()));
        assertTrue(Double.isNaN(c.getEmptyMin()));
    }
}
