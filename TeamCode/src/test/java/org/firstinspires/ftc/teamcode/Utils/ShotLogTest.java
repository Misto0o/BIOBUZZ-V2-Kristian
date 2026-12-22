package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.tuning.V2ShooterDataCollection.ShotLog;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

// Distances, speeds and hood positions are arbitrary TEST values, not robot values.
public class ShotLogTest {

    @Test
    public void formatsLines() {
        ShotLog l = new ShotLog();
        l.add(48.04, 1150.4, 0.42);
        assertEquals(Arrays.asList("t.addPoint(48.0, 1150);"), l.speedLines());
        assertEquals(Arrays.asList("t.addPoint(48.0, 0.420);"), l.hoodLines());
    }

    @Test
    public void sortedByDistance() {
        ShotLog l = new ShotLog();
        l.add(80, 1400, 0.9);
        l.add(20, 1000, 0.1);
        l.add(50, 1200, 0.5);
        assertEquals(Arrays.asList("t.addPoint(20.0, 1000);", "t.addPoint(50.0, 1200);",
                "t.addPoint(80.0, 1400);"), l.speedLines());
    }

    @Test
    public void sameRoundedDistanceReplaces() {
        ShotLog l = new ShotLog();
        assertFalse(l.add(48.01, 1100, 0.4));
        assertTrue(l.add(47.99, 1150, 0.45)); // both round to 48.0
        assertEquals(1, l.size());
        assertEquals(Arrays.asList("t.addPoint(48.0, 1150);"), l.speedLines());
        assertEquals(Arrays.asList("t.addPoint(48.0, 0.450);"), l.hoodLines());
    }

    @Test
    public void undoRemovesLastLogged() {
        ShotLog l = new ShotLog();
        l.add(80, 1400, 0.9);
        l.add(20, 1000, 0.1); // logged last, sorts first
        assertTrue(l.undo());
        assertEquals(Arrays.asList("t.addPoint(80.0, 1400);"), l.speedLines());
        assertTrue(l.undo());
        assertEquals(0, l.size());
        assertFalse(l.undo());
    }

    @Test
    public void undoAfterReplaceRemovesTheReplacement() {
        ShotLog l = new ShotLog();
        l.add(20, 1000, 0.1);
        l.add(40, 1100, 0.2);
        l.add(20, 1050, 0.15); // replaces 20
        assertTrue(l.undo());  // removes the 20-in point (the old one was already replaced)
        assertEquals(Arrays.asList("t.addPoint(40.0, 1100);"), l.speedLines());
        assertTrue(l.undo());
        assertEquals(0, l.size());
    }

    /** A miss is listed, never pasted, and does not replace a made shot at the same distance. */
    @Test
    public void missesStayOutOfThePasteLines() {
        ShotLog l = new ShotLog();
        l.add(48, 1150, 0.42);
        l.addMiss(48, 1000, 0.3);
        l.addMiss(60, 1000, 0.3);
        assertEquals(1, l.size());
        assertEquals(2, l.missCount());
        assertEquals(Arrays.asList("t.addPoint(48.0, 1150);"), l.speedLines());
        assertEquals(Arrays.asList("t.addPoint(48.0, 0.420);"), l.hoodLines());
        assertEquals(Arrays.asList("48.0 in, 1000 tps, hood 0.300", "60.0 in, 1000 tps, hood 0.300"), l.missLines());
    }

    @Test
    public void undoRemovesTheLastShotMadeOrMissed() {
        ShotLog l = new ShotLog();
        l.add(48, 1150, 0.42);
        l.addMiss(48, 1000, 0.3);
        l.add(60, 1300, 0.6);
        assertTrue(l.undo());  // the made shot at 60
        assertEquals(1, l.size());
        assertEquals(1, l.missCount());
        assertTrue(l.undo());  // the miss, not the made shot at 48
        assertEquals(1, l.size());
        assertEquals(0, l.missCount());
        assertTrue(l.undo());
        assertEquals(0, l.size());
        assertFalse(l.undo());
    }

    @Test(expected = IllegalArgumentException.class)
    public void missWithNoDistanceThrows() {
        new ShotLog().addMiss(Double.NaN, 1000, 0.5);
    }

    @Test
    public void undoOnEmptyLog() {
        assertFalse(new ShotLog().undo());
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanDistanceThrows() {
        new ShotLog().add(Double.NaN, 1000, 0.5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeDistanceThrows() {
        new ShotLog().add(-1, 1000, 0.5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void zeroSpeedThrows() {
        new ShotLog().add(40, 0, 0.5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void hoodAboveOneThrows() {
        new ShotLog().add(40, 1000, 1.2);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanHoodThrows() {
        new ShotLog().add(40, 1000, Double.NaN);
    }

    /** The printed lines must load into a DistanceTable without throwing (no duplicates). */
    @Test
    public void linesRoundTripIntoDistanceTable() {
        ShotLog l = new ShotLog();
        l.add(30, 1000, 0.3);
        l.add(30.04, 1010, 0.31); // replaces
        l.add(60, 1300, 0.6);
        l.add(45.55, 1150, 0.45);
        DistanceTable speed = load(l.speedLines());
        DistanceTable hood = load(l.hoodLines());
        assertEquals(3, speed.size());
        assertEquals(1010, speed.get(30), 0.0);
        assertEquals(1300, speed.get(60), 0.0);
        assertEquals(0.6, hood.get(60), 1e-9);
        assertEquals(30.0, speed.minDistIn(), 0.0);
        assertEquals(1150, speed.get(45.6), 0.0); // 45.55 rounded to 45.6
    }

    private static DistanceTable load(List<String> lines) {
        Pattern p = Pattern.compile("t\\.addPoint\\(([-0-9.]+), ([-0-9.]+)\\);");
        DistanceTable t = new DistanceTable();
        for (String s : lines) {
            Matcher m = p.matcher(s);
            assertTrue(s, m.matches());
            t.addPoint(Double.parseDouble(m.group(1)), Double.parseDouble(m.group(2)));
        }
        return t;
    }
}
