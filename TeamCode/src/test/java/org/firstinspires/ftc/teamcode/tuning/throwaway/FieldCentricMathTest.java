package org.firstinspires.ftc.teamcode.tuning.throwaway;

import org.firstinspires.ftc.teamcode.tuning.throwaway.V2FieldCentricTest.FieldCentricMath;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * V2FieldCentricTest.FieldCentricMath: rotation by -heading (gm0), heading zero offset, NaN = zero motion.
 * Convention: y = forward, x = strafe right, heading CCW positive.
 */
public class FieldCentricMathTest {

    private static final double EPS = 1e-9;
    private static final double[] ZERO2 = {0.0, 0.0};
    private static final double[] ZERO3 = {0.0, 0.0, 0.0};

    @Test
    public void heading0LeavesSticksUnchanged() {
        assertArrayEquals(new double[]{0.0, 1.0}, FieldCentricMath.rotate(0.0, 1.0, 0.0), EPS);
        assertArrayEquals(new double[]{0.3, -0.7}, FieldCentricMath.rotate(0.3, -0.7, 0.0), EPS);
    }

    @Test
    public void heading90ForwardBecomesStrafeRight() {
        // Robot turned 90 deg left (CCW): the original forward is now on the robot's right.
        assertArrayEquals(new double[]{1.0, 0.0}, FieldCentricMath.rotate(0.0, 1.0, Math.toRadians(90)), EPS);
        // Field-right (x = 1) is now the robot's backward.
        assertArrayEquals(new double[]{0.0, -1.0}, FieldCentricMath.rotate(1.0, 0.0, Math.toRadians(90)), EPS);
    }

    @Test
    public void heading180ReversesSticks() {
        assertArrayEquals(new double[]{0.0, -1.0}, FieldCentricMath.rotate(0.0, 1.0, Math.PI), EPS);
        assertArrayEquals(new double[]{-1.0, 0.0}, FieldCentricMath.rotate(1.0, 0.0, Math.PI), EPS);
    }

    @Test
    public void headingMinus90ForwardBecomesStrafeLeft() {
        // Robot turned 90 deg right (CW): the original forward is now on the robot's left.
        assertArrayEquals(new double[]{-1.0, 0.0}, FieldCentricMath.rotate(0.0, 1.0, Math.toRadians(-90)), EPS);
        assertArrayEquals(new double[]{0.0, 1.0}, FieldCentricMath.rotate(1.0, 0.0, Math.toRadians(-90)), EPS);
    }

    @Test
    public void rotationKeepsStickMagnitude() {
        double[] r = FieldCentricMath.rotate(0.6, 0.8, 1.234);
        assertEquals(1.0, Math.hypot(r[0], r[1]), EPS);
    }

    @Test
    public void nanHeadingGivesZeroMotion() {
        assertArrayEquals(ZERO2, FieldCentricMath.rotate(0.5, 1.0, Double.NaN), 0.0);
        assertArrayEquals(ZERO2, FieldCentricMath.rotate(0.5, 1.0, Double.POSITIVE_INFINITY), 0.0);
        // The full command stops turning too, not only translation.
        assertArrayEquals(ZERO3, FieldCentricMath.fieldCentricCommand(1.0, 0.5, 1.0, Double.NaN, 0.3), 0.0);
    }

    @Test
    public void nanStickGivesZeroMotion() {
        assertArrayEquals(ZERO2, FieldCentricMath.rotate(Double.NaN, 1.0, 0.0), 0.0);
        assertArrayEquals(ZERO3, FieldCentricMath.fieldCentricCommand(Double.NaN, 0.0, 0.0, 0.0, 0.3), 0.0);
        assertArrayEquals(ZERO3, FieldCentricMath.robotCentricCommand(1.0, Double.NaN, 0.0, 0.3), 0.0);
    }

    @Test
    public void fieldCommandMapsToDriveArgumentsAndScales() {
        // Heading 90: stick forward -> drive(y = 0, x = strafe right, rx), all scaled.
        double[] c = FieldCentricMath.fieldCentricCommand(1.0, 0.0, 0.5, Math.toRadians(90), 0.3);
        assertArrayEquals(new double[]{0.0, 0.3, 0.15}, c, EPS);
        // Heading 0 equals robot-centric.
        assertArrayEquals(FieldCentricMath.robotCentricCommand(0.4, -0.2, 0.1, 0.3),
                FieldCentricMath.fieldCentricCommand(0.4, -0.2, 0.1, 0.0, 0.3), EPS);
    }

    @Test
    public void invalidScaleGivesZeroMotion() {
        for (double s : new double[]{Double.NaN, 0.0, -0.3, 1.5, Double.POSITIVE_INFINITY}) {
            assertFalse(FieldCentricMath.validScale(s));
            assertArrayEquals(ZERO3, FieldCentricMath.fieldCentricCommand(1.0, 0.0, 0.0, 0.0, s), 0.0);
            assertArrayEquals(ZERO3, FieldCentricMath.robotCentricCommand(1.0, 0.0, 0.0, s), 0.0);
        }
        assertTrue(FieldCentricMath.validScale(0.3));
        assertTrue(FieldCentricMath.validScale(1.0));
    }

    @Test
    public void zeroOffsetAndWrap() {
        assertEquals(0.0, FieldCentricMath.zeroedHeadingRad(1.0, 1.0), EPS);
        assertEquals(Math.toRadians(90), FieldCentricMath.zeroedHeadingRad(Math.toRadians(100), Math.toRadians(10)), EPS);
        // 350 deg raw, zeroed at 10 deg -> -20 deg (wrapped), not 340.
        assertEquals(Math.toRadians(-20), FieldCentricMath.zeroedHeadingRad(Math.toRadians(350), Math.toRadians(10)), EPS);
        assertEquals(Math.PI, FieldCentricMath.wrapRad(-Math.PI), EPS);
        assertEquals(Math.PI, FieldCentricMath.wrapRad(Math.PI), EPS);
        assertEquals(0.0, FieldCentricMath.wrapRad(4 * Math.PI), EPS);
        assertTrue(Double.isNaN(FieldCentricMath.zeroedHeadingRad(Double.NaN, 0.0)));
        assertTrue(Double.isNaN(FieldCentricMath.zeroedHeadingRad(0.0, Double.NaN)));
        assertTrue(Double.isNaN(FieldCentricMath.wrapRad(Double.NEGATIVE_INFINITY)));
    }
}
