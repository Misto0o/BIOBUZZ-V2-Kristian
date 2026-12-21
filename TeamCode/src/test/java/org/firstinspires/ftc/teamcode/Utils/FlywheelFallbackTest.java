package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController.Config;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController.Output;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController.Status;
import org.junit.Test;

// Stage F Part 2: fallback speed for an unknown distance, and TABLE_EMPTY checked first.
// All numbers are arbitrary TEST values, not robot values.
public class FlywheelFallbackTest {

    private static final RobotMode S = RobotMode.SHOOT;
    private static final double NaN = Double.NaN;

    private static DistanceTable table() {
        DistanceTable t = new DistanceTable();
        t.addPoint(50, 1000);
        return t;
    }

    private static Config cfg(double fallback) {
        Config c = new Config();
        c.bangBandTps = 10;
        c.readyTolTps = 20;
        c.dropTolTps = 50;
        c.readyHoldSec = 0.1;
        c.fallbackTps = fallback;
        c.maxTps = 5000;     // review Fix 2: required, NaN = off (test value, above every speed here)
        c.mismatchTps = 50;  // review Fix 2: required for READY (test value)
        c.mismatchHoldSec = 0;      // review Run 4: 0 = cut on the first mismatch loop (the pre-Run-4 rule)
        c.minSpinupTps = 1;         // review Run 4: required, NaN = off (inert TEST value)
        c.spinupTimeoutSec = 1000;  // review Run 4: required, NaN = off (inert TEST value)
        return c;
    }

    @Test
    public void defaultFallbackIsUnset() {
        assertTrue(Double.isNaN(new Config().fallbackTps));
    }

    @Test
    public void nanFallbackKeepsFlywheelOff() {
        Output o = new FlywheelController(cfg(NaN), table()).update(S, 0, NaN, 0);
        assertEquals(Status.NO_TARGET_DISTANCE, o.status);
        assertEquals(0, o.power, 0.0);
        assertFalse(o.usingFallback);
    }

    @Test
    public void fallbackSpinsAndCanBeReady() {
        FlywheelController c = new FlywheelController(cfg(800), table());
        Output o = c.update(S, 0, NaN, 0);
        assertEquals(Status.SPINNING_UP, o.status);
        assertEquals(800, o.targetTps, 0.0);
        assertEquals(1, o.power, 0.0);
        assertTrue(o.usingFallback);
        c.update(S, 1.0, NaN, 800);
        o = c.update(S, 1.11, NaN, 800);
        assertEquals(Status.READY, o.status);
        assertTrue(o.usingFallback);
    }

    @Test
    public void knownDistanceUsesTable() {
        FlywheelController c = new FlywheelController(cfg(800), table());
        c.update(S, 0, NaN, 0);
        Output o = c.update(S, 0.01, 50, 0);
        assertEquals(1000, o.targetTps, 0.0);
        assertFalse(o.usingFallback);
    }

    @Test
    public void emptyTableStaysOffEvenWithFallback() {
        FlywheelController c = new FlywheelController(cfg(800), new DistanceTable());
        assertEquals(Status.TABLE_EMPTY, c.update(S, 0, NaN, 0).status);
        assertEquals(Status.TABLE_EMPTY, c.update(S, 0, 50, 0).status);
        assertEquals(0, c.update(S, 0, NaN, 0).power, 0.0);
    }

    @Test
    public void emptyTableWinsOverNoDistance() {
        Output o = new FlywheelController(cfg(NaN), new DistanceTable()).update(S, 0, NaN, 0);
        assertEquals(Status.TABLE_EMPTY, o.status);
    }

    @Test
    public void fallbackWithUnsetBandIsOff() {
        Config c = cfg(800);
        c.bangBandTps = NaN;
        Output o = new FlywheelController(c, table()).update(S, 0, NaN, 0);
        assertEquals(Status.CONFIG_UNSET, o.status);
        assertEquals(0, o.power, 0.0);
        assertTrue(o.usingFallback);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeFallbackThrows() {
        new FlywheelController(cfg(-1), table());
    }

    @Test(expected = IllegalArgumentException.class)
    public void zeroFallbackThrows() {
        new FlywheelController(cfg(0), table());
    }
}
