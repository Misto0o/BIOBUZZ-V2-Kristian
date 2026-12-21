package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.TurretController;

// Gains below are arbitrary TEST values, not tuned robot values.
public class TurretControllerTest {

    private static final double EPS = 1e-9;
    private static final double NAN = Double.NaN;

    // ── Zero output when unsafe ─────────────────────────────────────────────

    @Test
    public void zeroWhenNotHomed() {
        TurretController c = new TurretController(0.01, 0, 1);
        assertEquals(0.0, c.calculate(false, 0, 50, -100, 100, 0.02), EPS);
    }

    @Test
    public void zeroWhenLimitsUnset() {
        TurretController c = new TurretController(0.01, 0, 1);
        assertEquals(0.0, c.calculate(true, 0, 50, NAN, 100, 0.02), EPS);
        assertEquals(0.0, c.calculate(true, 0, 50, -100, NAN, 0.02), EPS);
        assertEquals(0.0, c.calculate(true, 0, 50, NAN, NAN, 0.02), EPS);
    }

    @Test
    public void zeroWhenTargetNaN() {
        TurretController c = new TurretController(0.01, 0, 1);
        assertEquals(0.0, c.calculate(true, 0, NAN, -100, 100, 0.02), EPS);
    }

    @Test
    public void zeroWhenCurrentNaN() {
        TurretController c = new TurretController(0.01, 0, 1);
        assertEquals(0.0, c.calculate(true, NAN, 50, -100, 100, 0.02), EPS);
    }

    @Test
    public void zeroWhenMinAboveMax() {
        TurretController c = new TurretController(0.01, 0, 1);
        assertEquals(0.0, c.calculate(true, 0, 50, 100, -100, 0.02), EPS);
    }

    // ── P term, clamping, limits ────────────────────────────────────────────

    @Test
    public void proportionalOutput() {
        TurretController c = new TurretController(0.01, 0, 1);
        assertEquals(0.3, c.calculate(true, 0, 30, -100, 100, 0.02), EPS);
        assertEquals(-0.3, c.calculate(true, 0, -30, -100, 100, 0.02), EPS);
    }

    @Test
    public void targetClampedToLimits() {
        TurretController c = new TurretController(0.001, 0, 1);
        // Target 500 is clamped to 100: error = 100, power = 0.1 (not 0.5).
        assertEquals(0.1, c.calculate(true, 0, 500, -100, 100, 0.02), EPS);
        // Target -500 is clamped to -100.
        assertEquals(-0.1, c.calculate(true, 0, -500, -100, 100, 0.02), EPS);
        // At the max with an out-of-range target: no power.
        assertEquals(0.0, c.calculate(true, 100, 500, -100, 100, 0.02), EPS);
    }

    @Test
    public void neverPushesFurtherPastMax() {
        // Pure D: turret past max (110 -> 105) moving back down; D would push it up again.
        TurretController c = new TurretController(0, 1, 1);
        c.calculate(true, 110, 100, 0, 100, 1.0);
        double p = c.calculate(true, 105, 100, 0, 100, 1.0);
        assertTrue("power must not be > 0 past max, got " + p, p <= 0);
    }

    @Test
    public void neverPushesFurtherPastMin() {
        TurretController c = new TurretController(0, 1, 1);
        c.calculate(true, -10, 0, 0, 100, 1.0);
        double p = c.calculate(true, -5, 0, 0, 100, 1.0);
        assertTrue("power must not be < 0 past min, got " + p, p >= 0);
    }

    @Test
    public void pastLimitStillAllowedToComeBack() {
        TurretController c = new TurretController(0.01, 0, 1);
        assertTrue(c.calculate(true, 110, 50, 0, 100, 0.02) < 0);
        assertTrue(c.calculate(true, -10, 50, 0, 100, 0.02) > 0);
    }

    @Test
    public void maxPowerRespected() {
        TurretController c = new TurretController(1, 0, 0.3);
        assertEquals(0.3, c.calculate(true, -100, 100, -100, 100, 0.02), EPS);
        assertEquals(-0.3, c.calculate(true, 100, -100, -100, 100, 0.02), EPS);
    }

    @Test
    public void noWrapAroundChasing() {
        // Limits 80..350 (dead zone through 0). From 90 to 340 the old wrapped error
        // would be -110 (backward through 0). Here it must go directly: positive power.
        TurretController c = new TurretController(0.01, 0, 1);
        assertTrue(c.calculate(true, 90, 340, 80, 350, 0.02) > 0);
        assertTrue(c.calculate(true, 340, 90, 80, 350, 0.02) < 0);
    }

    // ── D term ──────────────────────────────────────────────────────────────

    @Test
    public void firstCallHasNoDerivative() {
        TurretController c = new TurretController(0, 1, 1);
        assertEquals(0.0, c.calculate(true, 40, 50, 0, 100, 0.5), EPS);
    }

    @Test
    public void derivativeOpposesMotion() {
        TurretController c = new TurretController(0, 0.01, 1);
        c.calculate(true, 40, 50, 0, 100, 0.5);
        // Moved +5 deg in 0.5 s = +10 deg/s -> D = -0.01 * 10 = -0.1
        assertEquals(-0.1, c.calculate(true, 45, 50, 0, 100, 0.5), EPS);
    }

    @Test
    public void nonPositiveDtGivesNoDerivative() {
        TurretController c = new TurretController(0, 1, 1);
        c.calculate(true, 40, 50, 0, 100, 0.5);
        assertEquals(0.0, c.calculate(true, 45, 50, 0, 100, 0), EPS);
    }

    @Test
    public void resetClearsDerivative() {
        TurretController c = new TurretController(0, 1, 1);
        c.calculate(true, 40, 50, 0, 100, 0.5);
        c.reset();
        assertEquals(0.0, c.calculate(true, 45, 50, 0, 100, 0.5), EPS);
    }

    @Test
    public void unsafeCallAlsoClearsDerivative() {
        TurretController c = new TurretController(0, 1, 1);
        c.calculate(true, 40, 50, 0, 100, 0.5);
        c.calculate(false, 40, 50, 0, 100, 0.5);
        assertEquals(0.0, c.calculate(true, 45, 50, 0, 100, 0.5), EPS);
    }

    // ── Validation ──────────────────────────────────────────────────────────

    @Test(expected = IllegalArgumentException.class)
    public void maxPowerAboveOneThrows() {
        new TurretController(0.01, 0, 1.5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeGainThrows() {
        new TurretController(-0.01, 0, 1);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanGainThrows() {
        new TurretController(0.01, Double.NaN, 1);
    }
}
