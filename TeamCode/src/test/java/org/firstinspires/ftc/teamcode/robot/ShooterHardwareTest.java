package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Hood;
import org.junit.Test;

// Tests only the pure helpers; all numbers are arbitrary TEST values, not robot values.
public class ShooterHardwareTest {

    private static final double NaN = Double.NaN;

    // ── Flywheel ──

    @Test
    public void averagesBothMotors() {
        assertEquals(1000, Flywheel.measuredTps(990, 1010, NaN), 0.0);
        assertEquals(1000, Flywheel.measuredTps(990, 1010, 50), 0.0);
    }

    @Test
    public void nanReadingGivesNaN() {
        assertTrue(Double.isNaN(Flywheel.measuredTps(NaN, 1000, NaN)));
        assertTrue(Double.isNaN(Flywheel.measuredTps(1000, NaN, 50)));
    }

    @Test
    public void mismatchGivesNaN() {
        assertTrue(Flywheel.isMismatch(0, 1000, 50));      // e.g. one encoder unplugged
        assertTrue(Double.isNaN(Flywheel.measuredTps(0, 1000, 50)));
        assertFalse(Flywheel.isMismatch(980, 1030, 50));   // exactly 50: allowed
        assertEquals(1005, Flywheel.measuredTps(980, 1030, 50), 0.0);
    }

    @Test
    public void nanMismatchDisablesCheck() {
        assertFalse(Flywheel.isMismatch(0, 1000, NaN));
        assertEquals(500, Flywheel.measuredTps(0, 1000, NaN), 0.0);
    }

    @Test
    public void fasterTpsIgnoresADeadEncoder() {   // review Fix 2
        assertEquals(1000, Flywheel.fasterTps(0, 1000), 0.0);
        assertEquals(1000, Flywheel.fasterTps(1000, 0), 0.0);
        assertEquals(1010, Flywheel.fasterTps(990, 1010), 0.0);
        assertEquals(700, Flywheel.fasterTps(NaN, 700), 0.0);
        assertEquals(700, Flywheel.fasterTps(700, NaN), 0.0);
        assertTrue(Double.isNaN(Flywheel.fasterTps(NaN, NaN)));
    }

    @Test
    public void placeholderMismatchIsDisabled() {
        assertFalse(Flywheel.isMismatch(0, 1000, Flywheel.MISMATCH_TPS));
    }

    @Test
    public void powerPassesThroughAndNaNSendsZero() {
        assertEquals(0.0, Flywheel.powerFor(0), 0.0);
        assertEquals(1.0, Flywheel.powerFor(1), 0.0);
        assertEquals(0.5, Flywheel.powerFor(0.5), 0.0);
        assertEquals(0.0, Flywheel.powerFor(NaN), 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void powerAboveOneThrows() {
        Flywheel.powerFor(1.1);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativePowerThrows() {
        Flywheel.powerFor(-0.1);
    }

    @Test
    public void rpm() {
        assertEquals(60, Flywheel.rpm(28, 28), 1e-9);
        assertTrue(Double.isNaN(Flywheel.rpm(1000, NaN)));
        assertTrue(Double.isNaN(Flywheel.rpm(NaN, 28)));
        assertTrue(Double.isNaN(Flywheel.rpm(1000, 0)));
        assertTrue(Double.isNaN(Flywheel.rpm(1000, Flywheel.TICKS_PER_REV)));
    }

    // ── Hood ──

    @Test
    public void hoodClampsToLimits() {
        assertEquals(0.3, Hood.positionFor(0.1, 0.3, 0.7), 0.0);
        assertEquals(0.7, Hood.positionFor(0.9, 0.3, 0.7), 0.0);
        assertEquals(0.5, Hood.positionFor(0.5, 0.3, 0.7), 0.0);
    }

    @Test
    public void hoodNaNSendsNothing() {
        assertTrue(Double.isNaN(Hood.positionFor(NaN, 0.3, 0.7)));
        assertTrue(Double.isNaN(Hood.positionFor(0.5, NaN, 0.7)));
        assertTrue(Double.isNaN(Hood.positionFor(0.5, 0.3, NaN)));
    }

    @Test
    public void hoodPlaceholderLimitsSendNothing() {
        assertTrue(Double.isNaN(Hood.positionFor(0.5, Hood.MIN_POS, Hood.MAX_POS)));
    }

    @Test(expected = IllegalArgumentException.class)
    public void hoodMinAboveMaxThrows() {
        Hood.positionFor(0.5, 0.7, 0.3);
    }
}
