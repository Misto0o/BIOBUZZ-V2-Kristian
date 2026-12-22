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

/**
 * Review Run 4, item 2: the ENCODER_MISMATCH power cut applies only after the mismatch persisted for
 * mismatchHoldSec (NaN = never cut, status only) and is never latched. Every number is a TEST value.
 */
public class FlywheelMismatchHoldTest {

    private static final RobotMode S = RobotMode.SHOOT;
    private static final RobotMode I = RobotMode.INTAKE;
    private static final double NaN = Double.NaN;
    private static final double D = 50;        // inches
    private static final double TARGET = 1000; // ticks/s at D
    private static final double MISMATCH = 50;
    private static final double HOLD = 0.2;    // mismatchHoldSec (TEST)

    private static DistanceTable table() {
        DistanceTable t = new DistanceTable();
        t.addPoint(D, TARGET);
        return t;
    }

    private static Config cfg(double hold) {
        Config c = new Config();
        c.bangBandTps = 10;
        c.readyTolTps = 20;
        c.dropTolTps = 40;
        c.readyHoldSec = 0.1;
        c.maxTps = 1500;
        c.mismatchTps = MISMATCH;
        c.minSpinupTps = 1;        // inert here
        c.spinupTimeoutSec = 1000; // inert here
        c.mismatchHoldSec = hold;
        return c;
    }

    private static FlywheelController ctl(double hold) {
        return new FlywheelController(cfg(hold), table());
    }

    private static void assertOut(Output o, Status s, double power, boolean ready) {
        assertEquals(o.toString(), s, o.status);
        assertEquals(o.toString(), power, o.power, 0.0);
        assertEquals(o.toString(), ready, o.ready);
    }

    // ── Brief spin-up mismatch: no cut ──

    @Test
    public void briefSpinUpMismatchDoesNotCut() {
        FlywheelController f = ctl(HOLD);
        // 0.16 s of mismatch (one encoder lags during acceleration): status only, power stays 1.
        for (int i = 0; i <= 8; i++) {
            assertOut(f.update(S, i * 0.02, D, 300 + 30 * i, 200 + 20 * i), Status.ENCODER_MISMATCH, 1, false);
        }
        // Readings agree again: normal spin-up.
        assertOut(f.update(S, 0.18, D, 600, 590), Status.SPINNING_UP, 1, false);
    }

    @Test
    public void mismatchShorterThanHoldTwiceDoesNotAddUp() {
        FlywheelController f = ctl(HOLD);
        f.update(S, 0, D, 500, 400);
        assertOut(f.update(S, 0.15, D, 500, 400), Status.ENCODER_MISMATCH, 1, false);
        f.update(S, 0.17, D, 500, 490); // agree: hold timer cleared
        f.update(S, 0.19, D, 500, 400); // mismatch again, timer from 0.19
        assertOut(f.update(S, 0.35, D, 500, 400), Status.ENCODER_MISMATCH, 1, false);
        assertOut(f.update(S, 0.40, D, 500, 400), Status.ENCODER_MISMATCH, 0, false); // 0.21 s
    }

    // ── Sustained mismatch: cut ──

    @Test
    public void sustainedMismatchCutsAfterTheHold() {
        FlywheelController f = ctl(HOLD);
        assertOut(f.update(S, 0, D, 600, 0), Status.ENCODER_MISMATCH, 1, false);
        assertOut(f.update(S, 0.18, D, 600, 0), Status.ENCODER_MISMATCH, 1, false);
        assertOut(f.update(S, 0.22, D, 600, 0), Status.ENCODER_MISMATCH, 0, false);
        // Still cut on every loop while the mismatch lasts (not a single-loop pulse).
        for (int i = 1; i <= 20; i++) {
            assertOut(f.update(S, 0.22 + i * 0.02, D, 600, 0), Status.ENCODER_MISMATCH, 0, false);
        }
    }

    @Test
    public void zeroHoldCutsOnTheFirstMismatchLoop() {
        assertOut(ctl(0).update(S, 0, D, 500, 500 + MISMATCH + 1), Status.ENCODER_MISMATCH, 0, false);
    }

    // ── Recovery (not latched) ──

    @Test
    public void recoveryAfterTheCutIsImmediateAndNotLatched() {
        FlywheelController f = ctl(HOLD);
        f.update(S, 0, D, 600, 0);
        assertOut(f.update(S, 0.25, D, 600, 0), Status.ENCODER_MISMATCH, 0, false);
        // Readings agree: bang-bang at once.
        assertOut(f.update(S, 0.27, D, 600, 600), Status.SPINNING_UP, 1, false);
        // ...and READY is reachable.
        f.update(S, 0.30, D, TARGET, TARGET);
        assertOut(f.update(S, 0.45, D, TARGET, TARGET), Status.READY, 1, true);
        // A new mismatch needs the full hold again before a cut.
        assertOut(f.update(S, 0.50, D, TARGET, TARGET - 60), Status.ENCODER_MISMATCH, 1, false);
        assertOut(f.update(S, 0.65, D, TARGET, TARGET - 60), Status.ENCODER_MISMATCH, 1, false);
        assertOut(f.update(S, 0.71, D, TARGET, TARGET - 60), Status.ENCODER_MISMATCH, 0, false);
    }

    @Test
    public void mismatchDuringTheHoldBlocksReady() {
        FlywheelController f = ctl(HOLD);
        f.update(S, 0, D, TARGET, TARGET);
        assertTrue(f.update(S, 0.2, D, TARGET, TARGET).ready);
        // One loop of mismatch: READY drops and the hold time is needed again afterwards.
        // (Power 0: the faster reading has been inside the band since a power-0 start, so bang-bang keeps 0.)
        assertOut(f.update(S, 0.22, D, TARGET + 5, TARGET - 50), Status.ENCODER_MISMATCH, 0, false);
        assertFalse(f.update(S, 0.24, D, TARGET, TARGET).ready);
        assertTrue(f.update(S, 0.35, D, TARGET, TARGET).ready);
    }

    @Test
    public void leavingShootClearsTheHoldTimer() {
        FlywheelController f = ctl(HOLD);
        f.update(S, 0, D, 600, 0);
        f.update(S, 0.15, D, 600, 0);
        f.update(I, 0.17, D, 600, 0);
        assertOut(f.update(S, 0.19, D, 600, 0), Status.ENCODER_MISMATCH, 1, false);
        assertOut(f.update(S, 0.35, D, 600, 0), Status.ENCODER_MISMATCH, 1, false); // 0.16 s since re-entry
    }

    // ── NaN hold: never cut, status only ──

    @Test
    public void nanHoldNeverCutsButShowsTheStatusAndIsNeverReady() {
        FlywheelController f = ctl(NaN);
        for (int i = 0; i < 500; i++) {
            Output o = f.update(S, i * 0.02, D, 600, 0);
            assertOut(o, Status.ENCODER_MISMATCH, 1, false);
        }
        // Bang-bang still runs on the faster reading: above target + band = power 0.
        assertOut(f.update(S, 10.1, D, TARGET + 20, 0), Status.ENCODER_MISMATCH, 0, false);
    }

    @Test
    public void nanHoldWithOneDeadEncoderNeverOverspeeds() {
        // Fake flywheel: +20 tps per loop at power 1, -5 at 0; encoder 2 dead (0).
        FlywheelController f = ctl(NaN);
        double real = 0, power = 0, max = 0;
        boolean everReady = false;
        for (int i = 0; i < 500; i++) {
            real = Math.max(0, real + (power > 0 ? 20 : -5));
            max = Math.max(max, real);
            Output o = f.update(S, i * 0.02, D, real, 0);
            power = o.power;
            everReady |= o.ready;
        }
        assertTrue("max " + max, max <= TARGET + 10 + 20);
        assertFalse(everReady);
    }

    @Test
    public void nanHoldWithoutMismatchCanBeReady() {
        FlywheelController f = ctl(NaN);
        f.update(S, 0, D, TARGET, TARGET);
        assertOut(f.update(S, 0.15, D, TARGET, TARGET), Status.READY, 0, true);
    }

    // ── Unchanged rules ──

    @Test
    public void oneNaNReadingStillCutsAtOnce() {
        FlywheelController f = ctl(HOLD);
        assertOut(f.update(S, 0, D, NaN, 500), Status.ENCODER_MISMATCH, 0, false);
        assertOut(ctl(NaN).update(S, 0, D, 500, NaN), Status.ENCODER_MISMATCH, 0, false);
    }

    @Test
    public void overspeedStillCutsAtOnceDuringAMismatch() {
        FlywheelController f = ctl(HOLD);
        assertOut(f.update(S, 0, D, 1600, 900), Status.OVERSPEED, 0, false);
    }

    @Test
    public void defaultHoldIsUnset() {
        assertTrue(Double.isNaN(new Config().mismatchHoldSec));
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeHoldRejected() {
        ctl(-0.1);
    }

    @Test(expected = IllegalArgumentException.class)
    public void infiniteHoldRejected() {
        ctl(Double.POSITIVE_INFINITY);
    }
}
