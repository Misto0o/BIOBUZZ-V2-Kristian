package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.HiveTargets;

// Coordinates below are arbitrary test values, NOT real field positions.
public class HiveTargetsTest {

    private static final double EPS = 1e-9;

    // ── Initial up CELL ─────────────────────────────────────────────────────

    @Test
    public void startsAtConfiguredIndex() {
        HiveTargets h = new HiveTargets(0, 1);
        assertEquals(0, h.getUpCell(Aliance.BLUE));
        assertEquals(1, h.getUpCell(Aliance.RED));

        HiveTargets h2 = new HiveTargets(1, 0);
        assertEquals(1, h2.getUpCell(Aliance.BLUE));
        assertEquals(0, h2.getUpCell(Aliance.RED));
    }

    // ── Toggle / reset ──────────────────────────────────────────────────────

    @Test
    public void toggleFlipsAndFlipsBack() {
        HiveTargets h = new HiveTargets(0, 0);
        h.toggle(Aliance.BLUE);
        assertEquals(1, h.getUpCell(Aliance.BLUE));
        h.toggle(Aliance.BLUE);
        assertEquals(0, h.getUpCell(Aliance.BLUE));
    }

    @Test
    public void resetReturnsToInitialAndKeepsPoints() {
        HiveTargets h = new HiveTargets(1, 0);
        h.setTarget(Aliance.BLUE, 1, 10, 20);
        h.toggle(Aliance.BLUE);
        h.toggle(Aliance.RED);
        h.reset();
        assertEquals(1, h.getUpCell(Aliance.BLUE));
        assertEquals(0, h.getUpCell(Aliance.RED));
        assertTrue(h.isTargetSet(Aliance.BLUE, 1));
        assertEquals(10.0, h.getTarget(Aliance.BLUE).x(), EPS);
    }

    // ── Alliances independent ───────────────────────────────────────────────

    @Test
    public void alliancesAreIndependent() {
        HiveTargets h = new HiveTargets(0, 0);
        h.toggle(Aliance.BLUE);
        assertEquals(1, h.getUpCell(Aliance.BLUE));
        assertEquals(0, h.getUpCell(Aliance.RED));

        h.setTarget(Aliance.BLUE, 0, 10, 20);
        assertTrue(h.isTargetSet(Aliance.BLUE, 0));
        assertFalse(h.isTargetSet(Aliance.RED, 0));
        assertFalse(h.getTarget(Aliance.RED).isPresent());
    }

    // ── Unset → no target ───────────────────────────────────────────────────

    @Test
    public void unsetReturnsNoTarget() {
        HiveTargets h = new HiveTargets(0, 1);
        HiveTargets.Target t = h.getTarget(Aliance.BLUE);
        assertFalse(t.isPresent());
        assertEquals(0, t.cell());
        assertFalse(h.isTargetSet(Aliance.BLUE, 0));
    }

    @Test(expected = IllegalStateException.class)
    public void readingXOfNoTargetThrows() {
        new HiveTargets(0, 0).getTarget(Aliance.RED).x();
    }

    @Test(expected = IllegalStateException.class)
    public void readingYOfNoTargetThrows() {
        new HiveTargets(0, 0).getTarget(Aliance.RED).y();
    }

    @Test
    public void onlyOtherCellSetStillNoTarget() {
        HiveTargets h = new HiveTargets(0, 0);
        h.setTarget(Aliance.BLUE, 1, 10, 20); // not the up CELL
        assertFalse(h.getTarget(Aliance.BLUE).isPresent());
    }

    // ── Set values returned ─────────────────────────────────────────────────

    @Test
    public void setValuesAreReturnedForUpCell() {
        HiveTargets h = new HiveTargets(0, 0);
        h.setTarget(Aliance.RED, 0, 11.5, 22.5);
        h.setTarget(Aliance.RED, 1, 33.5, 44.5);

        HiveTargets.Target t = h.getTarget(Aliance.RED);
        assertTrue(t.isPresent());
        assertEquals(0, t.cell());
        assertEquals(11.5, t.x(), EPS);
        assertEquals(22.5, t.y(), EPS);

        h.toggle(Aliance.RED);
        HiveTargets.Target t2 = h.getTarget(Aliance.RED);
        assertTrue(t2.isPresent());
        assertEquals(1, t2.cell());
        assertEquals(33.5, t2.x(), EPS);
        assertEquals(44.5, t2.y(), EPS);
    }

    // ── Validation ──────────────────────────────────────────────────────────

    @Test(expected = IllegalArgumentException.class)
    public void badInitialIndexThrows() {
        new HiveTargets(2, 0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void badCellIndexThrows() {
        new HiveTargets(0, 0).setTarget(Aliance.BLUE, -1, 1, 1);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanCoordinateThrows() {
        new HiveTargets(0, 0).setTarget(Aliance.BLUE, 0, Double.NaN, 1);
    }

    @Test(expected = IllegalArgumentException.class)
    public void infiniteCoordinateThrows() {
        new HiveTargets(0, 0).setTarget(Aliance.BLUE, 0, 1, Double.POSITIVE_INFINITY);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullAllianceThrows() {
        new HiveTargets(0, 0).getTarget(null);
    }
}
