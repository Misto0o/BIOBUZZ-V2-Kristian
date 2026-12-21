package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.ShotTables;
import org.junit.Test;

// Distances and values below are arbitrary TEST values, not robot values.
public class DistanceTableTest {

    private static DistanceTable three() {
        DistanceTable t = new DistanceTable();
        t.addPoint(20, 1000);
        t.addPoint(40, 1200);
        t.addPoint(80, 1400);
        return t;
    }

    @Test
    public void emptyTableNeverThrows() {
        DistanceTable t = new DistanceTable();
        assertTrue(t.isEmpty());
        assertEquals(0, t.size());
        assertTrue(Double.isNaN(t.get(50)));
        assertTrue(Double.isNaN(t.get(Double.NaN)));
        assertTrue(Double.isNaN(t.minDistIn()));
        assertTrue(Double.isNaN(t.maxDistIn()));
    }

    @Test
    public void nanOrInfiniteDistanceGivesNaN() {
        DistanceTable t = three();
        assertTrue(Double.isNaN(t.get(Double.NaN)));
        assertTrue(Double.isNaN(t.get(Double.POSITIVE_INFINITY)));
        assertTrue(Double.isNaN(t.get(Double.NEGATIVE_INFINITY)));
    }

    @Test
    public void onePointIsConstant() {
        DistanceTable t = new DistanceTable();
        t.addPoint(30, 0.5);
        assertEquals(0.5, t.get(0), 0.0);
        assertEquals(0.5, t.get(30), 0.0);
        assertEquals(0.5, t.get(500), 0.0);
    }

    @Test
    public void exactPoints() {
        DistanceTable t = three();
        assertEquals(1000, t.get(20), 0.0);
        assertEquals(1200, t.get(40), 0.0);
        assertEquals(1400, t.get(80), 0.0);
    }

    @Test
    public void interpolatesLinearly() {
        DistanceTable t = three();
        assertEquals(1100, t.get(30), 1e-9);
        assertEquals(1300, t.get(60), 1e-9);
        assertEquals(1250, t.get(50), 1e-9);
    }

    @Test
    public void clampsOutsideRange() {
        DistanceTable t = three();
        assertEquals(1000, t.get(0), 0.0);
        assertEquals(1000, t.get(-10), 0.0);
        assertEquals(1400, t.get(200), 0.0);
    }

    @Test
    public void outOfOrderPointsAreSorted() {
        DistanceTable t = new DistanceTable();
        t.addPoint(80, 1400);
        t.addPoint(20, 1000);
        t.addPoint(40, 1200);
        assertEquals(3, t.size());
        assertEquals(20, t.minDistIn(), 0.0);
        assertEquals(80, t.maxDistIn(), 0.0);
        assertEquals(1100, t.get(30), 1e-9);
    }

    @Test(expected = IllegalArgumentException.class)
    public void duplicateDistanceThrows() {
        DistanceTable t = three();
        t.addPoint(40, 999);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeDistanceThrows() {
        new DistanceTable().addPoint(-1, 1000);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanDistanceThrows() {
        new DistanceTable().addPoint(Double.NaN, 1000);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanValueThrows() {
        new DistanceTable().addPoint(10, Double.NaN);
    }

    @Test
    public void shotTablesAreEmptyUntilCollected() {
        DistanceTable s = new DistanceTable();
        DistanceTable h = new DistanceTable();
        ShotTables.loadSpeed(s);
        ShotTables.loadHood(h);
        assertTrue(s.isEmpty());
        assertTrue(h.isEmpty());
        assertFalse(!Double.isNaN(s.get(50)));
    }
}
