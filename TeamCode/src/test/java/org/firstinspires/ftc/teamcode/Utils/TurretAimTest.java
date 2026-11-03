package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.Utils.TurretAiming.TurretAim;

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
