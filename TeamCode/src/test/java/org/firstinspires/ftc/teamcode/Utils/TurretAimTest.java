package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretAim;

public class TurretAimTest {

    private static final double EPS = 1e-9;

    // Expected angle for the wrap tests: atan2(1, -12) in degrees.
    private static final double WRAP_DEG = Math.toDegrees(Math.atan2(1, -12)); // ~175.236

    // ── aimAngleDeg ─────────────────────────────────────────────────────────

    @Test
    public void forwardTargetIsZero() {
        assertEquals(0.0, TurretAim.aimAngleDeg(72, 72, 0, 0, 0, 100, 72), EPS);
    }

    @Test
    public void targetToTheLeftIsPlus90() {
        assertEquals(90.0, TurretAim.aimAngleDeg(72, 72, 0, 0, 0, 72, 100), EPS);
    }

    @Test
    public void heading90TargetAtPlusXIsMinus90() {
        assertEquals(-90.0, TurretAim.aimAngleDeg(72, 72, 90, 0, 0, 100, 72), EPS);
    }

    @Test
    public void wrapNearPlusMinus180() {
        assertEquals(WRAP_DEG, TurretAim.aimAngleDeg(72, 72, 0, 0, 0, 60, 73), 1e-6);
        assertEquals(-WRAP_DEG, TurretAim.aimAngleDeg(72, 72, 0, 0, 0, 60, 71), 1e-6);
        // Directly behind must be +180, never -180.
        assertEquals(180.0, TurretAim.aimAngleDeg(72, 72, 0, 0, 0, 60, 72), EPS);
    }

    @Test
    public void wrapCausedByHeading() {
        // Heading -170, target at +x: field angle 0 - (-170) = 170.
        assertEquals(170.0, TurretAim.aimAngleDeg(72, 72, -170, 0, 0, 100, 72), 1e-6);
        // Heading 170, target at +x: 0 - 170 = -170.
        assertEquals(-170.0, TurretAim.aimAngleDeg(72, 72, 170, 0, 0, 100, 72), 1e-6);
    }

    @Test
    public void nonzeroPivotOffset() {
        // Robot (72,72), heading 90, pivot 6 in forward, 3 in left.
        // Pivot on field: x = 72 + 6cos90 - 3sin90 = 69, y = 72 + 6sin90 + 3cos90 = 78.
        // Target straight "up" from the pivot -> field angle 90 -> relative 0.
        assertEquals(0.0, TurretAim.aimAngleDeg(72, 72, 90, 6, 3, 69, 100), 1e-6);
        assertEquals(22.0, TurretAim.distanceToTargetIn(72, 72, 90, 6, 3, 69, 100), 1e-6);
        // Target along +x from the pivot -> field angle 0 -> relative -90.
        assertEquals(-90.0, TurretAim.aimAngleDeg(72, 72, 90, 6, 3, 100, 78), 1e-6);
        assertEquals(31.0, TurretAim.distanceToTargetIn(72, 72, 90, 6, 3, 100, 78), 1e-6);
    }

    // ── distanceToTargetIn ──────────────────────────────────────────────────

    @Test
    public void distanceWithoutOffset() {
        assertEquals(Math.hypot(28, 28), TurretAim.distanceToTargetIn(72, 72, 37, 0, 0, 100, 100), 1e-9);
    }

    // ── chooseReachable ─────────────────────────────────────────────────────

    @Test
    public void reachableDesiredReturnedAsIs() {
        TurretAim.Choice c = TurretAim.chooseReachable(45, 0, -90, 90);
        assertTrue(c.reachable);
        assertEquals(45.0, c.angleDeg, EPS);
    }

    @Test
    public void picksEquivalentClosestToCurrent() {
        // Limits -270..270: both 170 and -190 fit; current -150 is closer to -190.
        TurretAim.Choice c = TurretAim.chooseReachable(170, -150, -270, 270);
        assertTrue(c.reachable);
        assertEquals(-190.0, c.angleDeg, EPS);
        // From current 100, 170 is closer.
        TurretAim.Choice c2 = TurretAim.chooseReachable(170, 100, -270, 270);
        assertTrue(c2.reachable);
        assertEquals(170.0, c2.angleDeg, EPS);
    }

    @Test
    public void unreachableReturnsNearestLimit() {
        TurretAim.Choice c = TurretAim.chooseReachable(150, 0, -90, 90);
        assertFalse(c.reachable);
        assertEquals(90.0, c.angleDeg, EPS);

        TurretAim.Choice c2 = TurretAim.chooseReachable(-150, 0, -90, 90);
        assertFalse(c2.reachable);
        assertEquals(-90.0, c2.angleDeg, EPS);
    }

    // ── Run 3: review R3 (non-finite input) and every k*360 equivalent ──

    private static void assertNoChoice(TurretAim.Choice c) {
        assertFalse(c.toString(), c.reachable);
        assertTrue(c.toString(), Double.isNaN(c.angleDeg));
    }

    @Test
    public void nonFiniteDesiredIsNoChoice() {
        assertNoChoice(TurretAim.chooseReachable(Double.NaN, 0, -90, 90));
        assertNoChoice(TurretAim.chooseReachable(Double.POSITIVE_INFINITY, 0, -90, 90));
        assertNoChoice(TurretAim.chooseReachable(Double.NEGATIVE_INFINITY, 0, -90, 90));
    }

    @Test
    public void nonFiniteLimitIsNoChoice() {
        assertNoChoice(TurretAim.chooseReachable(10, 0, Double.NaN, 90));
        assertNoChoice(TurretAim.chooseReachable(10, 0, -90, Double.NaN));
        assertNoChoice(TurretAim.chooseReachable(10, 0, Double.NEGATIVE_INFINITY, 90));
        assertNoChoice(TurretAim.chooseReachable(10, 0, -90, Double.POSITIVE_INFINITY));
    }

    @Test
    public void windowAwayFromZeroUsesTwoTurnsUp() {
        // The task's example: limits [400, 700], desired -170 -> -170 + 720 = 550.
        TurretAim.Choice c = TurretAim.chooseReachable(-170, 500, 400, 700);
        assertTrue(c.toString(), c.reachable);
        assertEquals(550.0, c.angleDeg, EPS);
    }

    @Test
    public void windowBelowZeroUsesTwoTurnsDown() {
        TurretAim.Choice c = TurretAim.chooseReachable(170, -600, -700, -400);
        assertTrue(c.toString(), c.reachable);
        assertEquals(-550.0, c.angleDeg, EPS);
    }

    @Test
    public void wideRangePicksTheEquivalentNearestCurrentAmongAll() {
        // [-900, 900] holds 10 - 720, 10 - 360, 10, 370, 730. From 700, 730 is nearest.
        TurretAim.Choice c = TurretAim.chooseReachable(10, 700, -900, 900);
        assertTrue(c.reachable);
        assertEquals(730.0, c.angleDeg, EPS);
        TurretAim.Choice d = TurretAim.chooseReachable(10, -650, -900, 900);
        assertEquals(-710.0, d.angleDeg, EPS);
    }

    @Test
    public void desiredOutsideTheUsualRangeIsAlsoReduced() {
        TurretAim.Choice c = TurretAim.chooseReachable(1090, 0, -90, 90);  // 1090 - 1080 = 10
        assertTrue(c.reachable);
        assertEquals(10.0, c.angleDeg, 1e-9);
    }

    @Test
    public void unreachableFarWindowReturnsTheNearestLimitOfAnyEquivalent() {
        // [1000, 1050]: nearest equivalents of 0 are 720 (280 below) and 1080 (30 above) -> 1050.
        TurretAim.Choice c = TurretAim.chooseReachable(0, 0, 1000, 1050);
        assertFalse(c.reachable);
        assertEquals(1050.0, c.angleDeg, EPS);
        TurretAim.Choice d = TurretAim.chooseReachable(0, 0, -1050, -1000);
        assertFalse(d.reachable);
        assertEquals(-1050.0, d.angleDeg, EPS);
    }

    @Test
    public void tieKeepsTheOldOrderDesiredFirst() {
        // 170 and -190 are both 180 from -10: desired wins, as before.
        TurretAim.Choice c = TurretAim.chooseReachable(170, -10, -270, 270);
        assertEquals(170.0, c.angleDeg, EPS);
        // Unreachable tie: 180 with [-90, 90] is 90 above max and its equivalent -180 is 90 below min.
        TurretAim.Choice d = TurretAim.chooseReachable(180, 0, -90, 90);
        assertFalse(d.reachable);
        assertEquals(90.0, d.angleDeg, EPS);
    }

    @Test
    public void nonFiniteCurrentPicksTheSmallestTurn() {
        TurretAim.Choice c = TurretAim.chooseReachable(170, Double.NaN, -270, 270);
        assertTrue(c.reachable);
        assertEquals(170.0, c.angleDeg, EPS);
        TurretAim.Choice d = TurretAim.chooseReachable(-170, Double.NaN, 400, 700);
        assertEquals(550.0, d.angleDeg, EPS);
    }

    @Test
    public void limitsExactlyOnEquivalentsAreReachable() {
        TurretAim.Choice c = TurretAim.chooseReachable(-170, 0, 550, 550);
        assertTrue(c.reachable);
        assertEquals(550.0, c.angleDeg, EPS);
    }

    @Test
    public void matchesTheOldThreeCandidateRuleOnNormalLimits() {
        // For limits inside (-540, 540) and desired in (-180, 180], only k = -1, 0, 1 can fit, so the
        // result must equal the original rule (copied here) everywhere on a grid.
        double[][] limits = { { -90, 90 }, { -270, 270 }, { -180, 180 }, { 0, 300 }, { -300, 0 }, { -530, 530 } };
        for (double[] l : limits) {
            for (double desired = -179; desired <= 180; desired += 7) {
                for (double current = -500; current <= 500; current += 37) {
                    TurretAim.Choice now = TurretAim.chooseReachable(desired, current, l[0], l[1]);
                    TurretAim.Choice old = oldRule(desired, current, l[0], l[1]);
                    String what = "desired " + desired + " current " + current + " limits " + l[0] + ".." + l[1];
                    assertEquals(what, old.reachable, now.reachable);
                    assertEquals(what, old.angleDeg, now.angleDeg, EPS);
                }
            }
        }
    }

    /** The pre-Run-3 chooseReachable, verbatim, for the equivalence check above. */
    private static TurretAim.Choice oldRule(double desiredDeg, double currentDeg, double minDeg, double maxDeg) {
        double[] candidates = { desiredDeg, desiredDeg + 360.0, desiredDeg - 360.0 };
        Double best = null;
        for (double c : candidates) {
            if (c >= minDeg && c <= maxDeg) {
                if (best == null || Math.abs(c - currentDeg) < Math.abs(best - currentDeg)) best = c;
            }
        }
        if (best != null) return new TurretAim.Choice(best, true);
        double bestLimit = minDeg;
        double bestGap = Double.POSITIVE_INFINITY;
        for (double c : candidates) {
            double limit = (c < minDeg) ? minDeg : maxDeg;
            double gap = Math.abs(c - limit);
            if (gap < bestGap) {
                bestGap = gap;
                bestLimit = limit;
            }
        }
        return new TurretAim.Choice(bestLimit, false);
    }

    @Test(expected = IllegalArgumentException.class)
    public void minGreaterThanMaxThrows() {
        TurretAim.chooseReachable(0, 0, 90, -90);
    }

    // ── normalizeDeg ────────────────────────────────────────────────────────

    @Test
    public void normalizeRange() {
        assertEquals(180.0, TurretAim.normalizeDeg(-180), EPS);
        assertEquals(180.0, TurretAim.normalizeDeg(540), EPS);
        assertEquals(-90.0, TurretAim.normalizeDeg(270), EPS);
        assertEquals(0.0, TurretAim.normalizeDeg(720), EPS);
    }
}
