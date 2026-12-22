package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.Automation.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController.Config;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController.Output;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController.Status;
import org.junit.Test;

// Speeds, tolerances, distances and times below are arbitrary TEST values, not robot values.
public class FlywheelControllerTest {

    private static final RobotMode I = RobotMode.INTAKE;
    private static final RobotMode S = RobotMode.SHOOT;
    private static final double D = 50;        // inches
    private static final double TARGET = 1000; // ticks/s at D (flat table)

    private static DistanceTable table() {
        DistanceTable t = new DistanceTable();
        t.addPoint(D, TARGET);
        return t;
    }

    private static Config cfg() {
        Config c = new Config();
        c.bangBandTps = 10;
        c.readyTolTps = 20;
        c.dropTolTps = 50;
        c.readyHoldSec = 0.1;
        c.maxTps = 5000;     // review Fix 2: required, NaN = off (test value, above every speed here)
        c.mismatchTps = 50;  // review Fix 2: required for READY (test value)
        c.mismatchHoldSec = 0;      // review Run 4: 0 = cut on the first mismatch loop (the pre-Run-4 rule)
        c.minSpinupTps = 1;         // review Run 4: required, NaN = off (inert TEST value)
        c.spinupTimeoutSec = 1000;  // review Run 4: required, NaN = off (inert TEST value)
        return c;
    }

    private static FlywheelController ctl() {
        return new FlywheelController(cfg(), table());
    }

    private static void assertOut(Output o, Status s, double power, boolean ready) {
        assertEquals(o.toString(), s, o.status);
        assertEquals(o.toString(), power, o.power, 0.0);
        assertEquals(o.toString(), ready, o.ready);
    }

    // ── Every status ──

    @Test
    public void notShootModeIsOff() {
        Output o = ctl().update(I, 0, D, 0);
        assertOut(o, Status.NOT_SHOOT_MODE, 0, false);
        assertTrue(Double.isNaN(o.targetTps));
    }

    @Test
    public void noDistanceIsOff() {
        FlywheelController c = ctl();
        assertOut(c.update(S, 0, Double.NaN, 0), Status.NO_TARGET_DISTANCE, 0, false);
        assertOut(c.update(S, 0, Double.POSITIVE_INFINITY, 0), Status.NO_TARGET_DISTANCE, 0, false);
    }

    @Test
    public void emptyTableIsOffAndNeverThrows() {
        FlywheelController c = new FlywheelController(cfg(), new DistanceTable());
        Output o = c.update(S, 0, D, 0);
        assertOut(o, Status.TABLE_EMPTY, 0, false);
        assertTrue(Double.isNaN(o.targetTps));
    }

    @Test
    public void unsetBandIsOff() {
        Config c = cfg();
        c.bangBandTps = Double.NaN;
        Output o = new FlywheelController(c, table()).update(S, 0, D, 0);
        assertOut(o, Status.CONFIG_UNSET, 0, false);
        assertEquals(TARGET, o.targetTps, 0.0);
    }

    @Test
    public void unsetReadySettingsRunButNeverReady() {
        for (int k = 0; k < 3; k++) {
            Config c = cfg();
            if (k == 0) c.readyTolTps = Double.NaN;
            if (k == 1) c.dropTolTps = Double.NaN;
            if (k == 2) c.readyHoldSec = Double.NaN;
            FlywheelController f = new FlywheelController(c, table());
            assertOut(f.update(S, 0, D, 0), Status.CONFIG_UNSET, 1, false);
            assertOut(f.update(S, 1, D, TARGET), Status.CONFIG_UNSET, 1, false);
            assertOut(f.update(S, 5, D, TARGET), Status.CONFIG_UNSET, 1, false);
        }
    }

    @Test
    public void defaultConfigIsAllUnsetAndOff() {
        FlywheelController f = new FlywheelController(new Config(), table());
        assertOut(f.update(S, 0, D, 0), Status.CONFIG_UNSET, 0, false);
    }

    @Test
    public void nanSpeedReadingIsOff() {
        FlywheelController c = ctl();
        c.update(S, 0, D, 0); // power 1
        Output o = c.update(S, 0.01, D, Double.NaN);
        assertOut(o, Status.SPINNING_UP, 0, false);
        assertEquals(TARGET, o.targetTps, 0.0);
    }

    @Test
    public void spinningUpThenReady() {
        FlywheelController c = ctl();
        assertOut(c.update(S, 0, D, 0), Status.SPINNING_UP, 1, false);
        assertOut(c.update(S, 0.5, D, TARGET), Status.SPINNING_UP, 1, false); // hold starts
        assertOut(c.update(S, 0.61, D, TARGET), Status.READY, 1, true); // off the 0.1 s boundary
        assertTrue(c.isReady());
    }

    // ── Bang-bang ──

    @Test
    public void bangBangWithHysteresisBand() {
        FlywheelController c = ctl();
        assertEquals(1, c.update(S, 0, D, 900).power, 0.0);   // below target - band
        assertEquals(1, c.update(S, 0, D, 995).power, 0.0);   // inside band: keep 1
        assertEquals(0, c.update(S, 0, D, 1011).power, 0.0);  // above target + band
        assertEquals(0, c.update(S, 0, D, 1005).power, 0.0);  // inside band: keep 0
        assertEquals(0, c.update(S, 0, D, 990).power, 0.0);   // at target - band: keep 0
        assertEquals(1, c.update(S, 0, D, 989).power, 0.0);
    }

    @Test
    public void leavingShootResetsPowerMemory() {
        FlywheelController c = ctl();
        c.update(S, 0, D, 0); // power 1
        c.update(I, 0.1, D, 995);
        assertEquals(0, c.update(S, 0.2, D, 995).power, 0.0); // in band after reset: stays 0
    }

    // ── Ready detector ──

    @Test
    public void readyNeedsFullHoldTime() {
        FlywheelController c = ctl();
        c.update(S, 1.0, D, 1010);
        assertFalse(c.update(S, 1.09, D, 1010).ready);
        assertTrue(c.update(S, 1.11, D, 1010).ready);
    }

    @Test
    public void leavingBandBeforeHoldResetsTimer() {
        FlywheelController c = ctl();
        c.update(S, 1.0, D, 1000);
        c.update(S, 1.05, D, 1030);                       // out of ready band (> 20)
        assertFalse(c.update(S, 1.12, D, 1000).ready);   // timer restarted at 1.12
        assertFalse(c.update(S, 1.2, D, 1000).ready);
        assertTrue(c.update(S, 1.23, D, 1000).ready);
    }

    @Test
    public void zeroHoldIsReadyOnFirstInBandLoop() {
        Config cf = cfg();
        cf.readyHoldSec = 0;
        FlywheelController c = new FlywheelController(cf, table());
        assertOut(c.update(S, 0, D, 1015), Status.READY, 0, true);
    }

    @Test
    public void hysteresisKeepsReadyBetweenTolerances() {
        FlywheelController c = ctl();
        c.update(S, 0, D, 1000);
        assertTrue(c.update(S, 0.2, D, 1000).ready);
        assertTrue(c.update(S, 0.3, D, 960).ready);   // error 40: beyond ready tol, within drop tol
        assertTrue(c.update(S, 0.4, D, 1050).ready);  // error 50: still within drop tol
        Output o = c.update(S, 0.5, D, 949);          // error 51: dropped
        assertOut(o, Status.SPINNING_UP, 1, false);
    }

    @Test
    public void afterDropHoldTimeIsNeededAgain() {
        FlywheelController c = ctl();
        c.update(S, 0, D, 1000);
        assertTrue(c.update(S, 0.2, D, 1000).ready);
        assertFalse(c.update(S, 0.3, D, 900).ready);
        assertFalse(c.update(S, 0.4, D, 1000).ready);  // back in band: hold restarts
        assertFalse(c.update(S, 0.45, D, 1000).ready);
        assertTrue(c.update(S, 0.51, D, 1000).ready);
    }

    @Test
    public void leavingShootOrLosingDistanceResetsReady() {
        FlywheelController c = ctl();
        c.update(S, 0, D, 1000);
        assertTrue(c.update(S, 0.2, D, 1000).ready);
        assertFalse(c.update(I, 0.3, D, 1000).ready);
        assertFalse(c.update(S, 0.31, D, 1000).ready); // hold needed again
        assertTrue(c.update(S, 0.42, D, 1000).ready);
        assertOut(c.update(S, 0.5, Double.NaN, 1000), Status.NO_TARGET_DISTANCE, 0, false);
        assertFalse(c.update(S, 0.51, D, 1000).ready);
    }

    @Test
    public void newDistanceGivesNewTarget() {
        DistanceTable t = new DistanceTable();
        t.addPoint(20, 1000);
        t.addPoint(80, 1600);
        FlywheelController c = new FlywheelController(cfg(), t);
        c.update(S, 0, 20, 1000);
        assertTrue(c.update(S, 0.2, 20, 1000).ready);
        Output o = c.update(S, 0.3, 50, 1000); // target now 1300: error 300 > drop tol
        assertEquals(1300, o.targetTps, 1e-9);
        assertOut(o, Status.SPINNING_UP, 1, false);
    }

    @Test
    public void tableFilledLaterIsUsed() {
        DistanceTable t = new DistanceTable();
        FlywheelController c = new FlywheelController(cfg(), t);
        assertEquals(Status.TABLE_EMPTY, c.update(S, 0, D, 0).status);
        t.addPoint(D, TARGET);
        assertEquals(Status.SPINNING_UP, c.update(S, 0.1, D, 0).status);
    }

    // ── Config errors ──

    @Test(expected = IllegalArgumentException.class)
    public void dropBelowReadyThrows() {
        Config c = cfg();
        c.dropTolTps = 10;
        new FlywheelController(c, table());
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeBandThrows() {
        Config c = cfg();
        c.bangBandTps = -1;
        new FlywheelController(c, table());
    }

    @Test(expected = IllegalArgumentException.class)
    public void zeroToleranceThrows() {
        Config c = cfg();
        c.readyTolTps = 0;
        new FlywheelController(c, table());
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeHoldThrows() {
        Config c = cfg();
        c.readyHoldSec = -0.1;
        new FlywheelController(c, table());
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullTableThrows() {
        new FlywheelController(cfg(), null);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullModeThrows() {
        ctl().update(null, 0, D, 0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanTimeThrows() {
        ctl().update(S, Double.NaN, D, 0);
    }
}
