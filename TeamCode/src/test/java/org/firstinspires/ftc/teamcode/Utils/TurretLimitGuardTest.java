package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.LimitGuard;
import org.junit.Test;

// Angles and margins below are arbitrary TEST values, not measured robot values.
public class TurretLimitGuardTest {

    private static final double EPS = 1e-9;
    private static final double NAN = Double.NaN;

    @Test
    public void shrinksByMarginEitherOrder() {
        LimitGuard a = LimitGuard.of(100, -80, 5);
        LimitGuard b = LimitGuard.of(-80, 100, 5);
        assertTrue(a.isSet());
        assertEquals(-75, a.safeMin(), EPS);
        assertEquals(95, a.safeMax(), EPS);
        assertEquals(a.safeMin(), b.safeMin(), EPS);
        assertEquals(a.safeMax(), b.safeMax(), EPS);
    }

    @Test
    public void unsetWhenAnythingMissingOrInvalid() {
        assertFalse(LimitGuard.of(NAN, 100, 5).isSet());
        assertFalse(LimitGuard.of(-80, NAN, 5).isSet());
        assertFalse(LimitGuard.of(-80, 100, NAN).isSet());
        assertFalse(LimitGuard.of(-80, 100, 0).isSet());          // margin must be > 0
        assertFalse(LimitGuard.of(-80, 100, -1).isSet());
        assertFalse(LimitGuard.of(-80, 100, Double.POSITIVE_INFINITY).isSet());
        assertFalse(LimitGuard.of(0, 10, 5).isSet());              // nothing left
        assertFalse(LimitGuard.of(0, 10, 6).isSet());
        assertTrue(Double.isNaN(LimitGuard.UNSET.safeMin()));
    }

    @Test
    public void insideIsBetweenSafeLimitsInclusive() {
        LimitGuard g = LimitGuard.of(-80, 100, 5);
        assertTrue(g.inside(0));
        assertTrue(g.inside(-75));
        assertTrue(g.inside(95));
        assertFalse(g.inside(-75.01));
        assertFalse(g.inside(95.01));
        assertFalse(g.inside(NAN));
        assertFalse(LimitGuard.UNSET.inside(0));
    }

    @Test
    public void nearLimitWarnsOnBothSidesAndOutside() {
        LimitGuard g = LimitGuard.of(-80, 100, 5);
        assertFalse(g.nearLimit(0, 10));
        assertTrue(g.nearLimit(86, 10));   // 9 from safeMax
        assertTrue(g.nearLimit(-66, 10));  // 9 from safeMin
        assertTrue(g.nearLimit(97, 10));   // outside
        assertTrue(g.nearLimit(97, NAN));  // outside still warns with no warn margin
        assertFalse(g.nearLimit(86, NAN));
        assertFalse(g.nearLimit(NAN, 10));
        assertFalse(LimitGuard.UNSET.nearLimit(0, 10));
    }

    @Test
    public void guardBlocksOnlyTowardTheLimit() {
        LimitGuard g = LimitGuard.of(-80, 100, 5);
        assertEquals(0.2, g.guard(0, 0.2), EPS);
        assertEquals(-0.2, g.guard(0, -0.2), EPS);
        assertEquals(0.0, g.guard(95, 0.2), EPS);    // at max, pushing +
        assertEquals(-0.2, g.guard(95, -0.2), EPS);  // at max, backing off is fine
        assertEquals(0.0, g.guard(-76, -0.2), EPS);  // past min, pushing -
        assertEquals(0.2, g.guard(-76, 0.2), EPS);
    }

    @Test
    public void guardZeroWhenUnsetOrNaN() {
        LimitGuard g = LimitGuard.of(-80, 100, 5);
        assertEquals(0.0, LimitGuard.UNSET.guard(0, 0.2), EPS);
        assertEquals(0.0, g.guard(NAN, 0.2), EPS);
        assertEquals(0.0, g.guard(0, NAN), EPS);
    }

    @Test
    public void clampTarget() {
        LimitGuard g = LimitGuard.of(-80, 100, 5);
        assertEquals(95, g.clampTarget(500), EPS);
        assertEquals(-75, g.clampTarget(-500), EPS);
        assertEquals(10, g.clampTarget(10), EPS);
        assertTrue(Double.isNaN(g.clampTarget(NAN)));
        assertTrue(Double.isNaN(LimitGuard.UNSET.clampTarget(10)));
    }

    @Test
    public void leftBelowRightFlagsLikelySignError() {
        assertTrue(LimitGuard.leftBelowRight(-80, 100));
        assertFalse(LimitGuard.leftBelowRight(100, -80));
        assertFalse(LimitGuard.leftBelowRight(NAN, -80));
    }
}
