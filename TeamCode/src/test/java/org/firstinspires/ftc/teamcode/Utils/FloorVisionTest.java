package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Vision.Vision.FloorVision.FloorPoint;
import org.firstinspires.ftc.teamcode.Vision.Vision.FloorVision.Target;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.Vision.Vision.FloorVision;

/** FloorVision pure logic. The numbers here are test inputs, not robot values. */
public class FloorVisionTest {

    private static final double NAN = Double.NaN, EPS = 1e-9;

    private static Target t(double x, double r, double area, double circ) {
        return new Target(x, 240, r, area, circ, 640);
    }

    // ── brightness ──

    @Test
    public void brightnessWindowValidation() {
        assertTrue(FloorVision.validBrightnessWindow(170, 255));
        assertTrue(FloorVision.validBrightnessWindow(0, 0));
        assertFalse(FloorVision.validBrightnessWindow(NAN, 255));
        assertFalse(FloorVision.validBrightnessWindow(170, NAN));
        assertFalse(FloorVision.validBrightnessWindow(200, 100));
        assertFalse(FloorVision.validBrightnessWindow(-1, 255));
        assertFalse(FloorVision.validBrightnessWindow(0, 256));
        assertFalse(FloorVision.validBrightnessWindow(Double.NEGATIVE_INFINITY, 255));
    }

    @Test
    public void inBrightnessWindow() {
        assertTrue(FloorVision.inBrightnessWindow(170, 170, 255));
        assertTrue(FloorVision.inBrightnessWindow(255, 170, 255));
        assertFalse(FloorVision.inBrightnessWindow(169.9, 170, 255));
        assertFalse(FloorVision.inBrightnessWindow(NAN, 170, 255));
        assertFalse(FloorVision.inBrightnessWindow(200, NAN, 255));
    }

    // ── area / circularity ──

    @Test
    public void areaFilter() {
        assertTrue(FloorVision.passesArea(120, 120, 30000));
        assertTrue(FloorVision.passesArea(30000, 120, 30000));
        assertFalse(FloorVision.passesArea(119, 120, 30000));
        assertFalse(FloorVision.passesArea(30001, 120, 30000));
        assertFalse(FloorVision.passesArea(500, NAN, 30000));
        assertFalse(FloorVision.passesArea(500, 120, NAN));
        assertFalse(FloorVision.passesArea(NAN, 120, 30000));
        assertFalse("min > max", FloorVision.passesArea(500, 1000, 100));
    }

    @Test
    public void circularityFilter() {
        assertTrue(FloorVision.passesCircularity(0.6, 0.6));
        assertTrue(FloorVision.passesCircularity(1.0, 0.6));
        assertFalse(FloorVision.passesCircularity(0.59, 0.6));
        assertFalse(FloorVision.passesCircularity(0.9, NAN));
        assertFalse(FloorVision.passesCircularity(NAN, 0.6));
    }

    // ── selection ──

    @Test
    public void selectFiltersAndSortsLargestRadiusFirst() {
        Target small = t(100, 10, 300, 0.8);
        Target big = t(300, 40, 5000, 0.9);
        Target notRound = t(200, 50, 7000, 0.3);
        Target tooSmall = t(50, 3, 30, 0.95);
        List<Target> out = FloorVision.select(Arrays.asList(small, notRound, big, tooSmall), 120, 30000, 0.6);
        assertEquals(2, out.size());
        assertSame(big, out.get(0));
        assertSame(small, out.get(1));
    }

    @Test
    public void selectWithAnyNaNLimitIsEmpty() {
        List<Target> c = Collections.singletonList(t(320, 20, 1000, 0.9));
        assertTrue(FloorVision.select(c, NAN, 30000, 0.6).isEmpty());
        assertTrue(FloorVision.select(c, 120, NAN, 0.6).isEmpty());
        assertTrue(FloorVision.select(c, 120, 30000, NAN).isEmpty());
    }

    @Test
    public void selectHandlesNullAndBadRadius() {
        assertTrue(FloorVision.select(null, 0, 1, 0).isEmpty());
        List<Target> c = Arrays.asList(null, t(1, NAN, 500, 0.9), t(1, 0, 500, 0.9), t(1, -2, 500, 0.9));
        assertTrue(FloorVision.select(c, 0, 1000, 0.0).isEmpty());
    }

    @Test
    public void nearestIsLargestRadius() {
        Target a = t(10, 5, 100, 1), b = t(20, 30, 100, 1), c = t(30, 12, 100, 1);
        assertSame(b, FloorVision.nearest(Arrays.asList(a, b, c)));
        assertNull(FloorVision.nearest(Collections.<Target>emptyList()));
        assertNull(FloorVision.nearest(null));
        assertNull(FloorVision.nearest(Arrays.asList(null, t(1, NAN, 1, 1))));
    }

    // ── xError ──

    @Test
    public void xErrorRangeAndClamp() {
        assertEquals(0.0, FloorVision.xError(320, 640), EPS);
        assertEquals(-1.0, FloorVision.xError(0, 640), EPS);
        assertEquals(1.0, FloorVision.xError(640, 640), EPS);
        assertEquals(0.5, FloorVision.xError(480, 640), EPS);
        assertEquals(-1.0, FloorVision.xError(-50, 640), EPS);
        assertEquals(1.0, FloorVision.xError(9999, 640), EPS);
        assertTrue(Double.isNaN(FloorVision.xError(NAN, 640)));
        assertTrue(Double.isNaN(FloorVision.xError(320, 0)));
        assertTrue(Double.isNaN(FloorVision.xError(320, NAN)));
    }

    @Test
    public void targetCarriesXError() {
        assertEquals(-0.5, new Target(160, 0, 10, 100, 0.9, 640).xError, EPS);
    }

    // ── distance from radius ──

    @Test
    public void distanceFromRadius() {
        double k = FloorVision.radiusCalibration(24, 30); // 24 in at 30 px -> k = 720
        assertEquals(720, k, EPS);
        assertEquals(24, FloorVision.distanceFromRadius(30, k), EPS);
        assertEquals(48, FloorVision.distanceFromRadius(15, k), EPS);
        assertTrue("NaN calibration -> NaN", Double.isNaN(FloorVision.distanceFromRadius(30, NAN)));
        assertTrue(Double.isNaN(FloorVision.distanceFromRadius(0, k)));
        assertTrue(Double.isNaN(FloorVision.distanceFromRadius(NAN, k)));
        assertTrue(Double.isNaN(FloorVision.radiusCalibration(NAN, 30)));
        assertTrue(Double.isNaN(FloorVision.radiusCalibration(24, 0)));
    }

    // ── pixel to floor ──

    @Test
    public void projectionPrincipalPointLooksAlongTilt() {
        // Camera 10 in up, tilted 45 deg down: the image centre hits the floor 10 in ahead, 0 right.
        FloorPoint p = FloorVision.pixelToFloor(320, 240, 10, 45, 500, 500, 320, 240, 0);
        assertTrue(p.isValid());
        assertEquals(10, p.forwardIn, 1e-6);
        assertEquals(0, p.rightIn, 1e-6);
    }

    @Test
    public void projectionStraightDown() {
        // Tilt 90 (straight down): a pixel 100 px right of centre at f=500 is h*0.2 to the right.
        // Image "up" (smaller v) is robot forward when looking straight down.
        FloorPoint p = FloorVision.pixelToFloor(420, 140, 10, 90, 500, 500, 320, 240, 0);
        assertTrue(p.isValid());
        assertEquals(2.0, p.rightIn, 1e-6);
        assertEquals(2.0, p.forwardIn, 1e-6);
    }

    @Test
    public void projectionUsesTargetHeight() {
        // Ball centre 1.4 in up: effective drop 8.6 in at 45 deg -> 8.6 in ahead.
        FloorPoint p = FloorVision.pixelToFloor(320, 240, 10, 45, 500, 500, 320, 240, 1.4);
        assertEquals(8.6, p.forwardIn, 1e-6);
    }

    @Test
    public void projectionLowerInImageIsCloser() {
        FloorPoint near = FloorVision.pixelToFloor(320, 400, 10, 30, 500, 500, 320, 240, 0);
        FloorPoint far = FloorVision.pixelToFloor(320, 260, 10, 30, 500, 500, 320, 240, 0);
        assertTrue(near.forwardIn < far.forwardIn);
    }

    @Test
    public void projectionNaNInGivesNaNOut() {
        double[] good = {320, 240, 10, 45, 500, 500, 320, 240, 0};
        for (int i = 0; i < good.length; i++) {
            double[] a = good.clone();
            a[i] = NAN;
            FloorPoint p = FloorVision.pixelToFloor(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8]);
            assertFalse("NaN at index " + i, p.isValid());
            assertTrue(Double.isNaN(p.forwardIn) && Double.isNaN(p.rightIn));
        }
    }

    @Test
    public void projectionAboveHorizonOrBadGeometryIsInvalid() {
        // Level camera (tilt 0): the centre ray never reaches the floor.
        assertFalse(FloorVision.pixelToFloor(320, 240, 10, 0, 500, 500, 320, 240, 0).isValid());
        // Pixel above centre with a level camera: above the horizon.
        assertFalse(FloorVision.pixelToFloor(320, 100, 10, 0, 500, 500, 320, 240, 0).isValid());
        // Target higher than the camera.
        assertFalse(FloorVision.pixelToFloor(320, 240, 1, 45, 500, 500, 320, 240, 2).isValid());
        // Bad focal length.
        assertFalse(FloorVision.pixelToFloor(320, 240, 10, 45, 0, 500, 320, 240, 0).isValid());
    }

    @Test
    public void sameSettingTreatsNaNAsEqual() {
        assertTrue(FloorVision.sameSetting(NAN, NAN));
        assertTrue(FloorVision.sameSetting(1.5, 1.5));
        assertFalse(FloorVision.sameSetting(NAN, 1.5));
        assertFalse(FloorVision.sameSetting(1.5, 1.6));
    }
}
