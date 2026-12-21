package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.function.DoubleUnaryOperator;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.CycleResult;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController.Config;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController.Output;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController.Status;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.HoodSelector;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2;

/**
 * Review Fix 2: flywheel control with TWO encoder readings. A dead, unplugged or stuck encoder on
 * one motor must never make the healthy motor go above the target. All numbers (speeds, band,
 * tolerances, maxTps, mismatchTps, the fake flywheel physics) are TEST values, not robot values.
 */
public class FlywheelTwoEncoderTest {

    private static final RobotMode S = RobotMode.SHOOT;
    private static final double NaN = Double.NaN;
    private static final double D = 50;        // inches
    private static final double TARGET = 1000; // ticks/s at D
    private static final double BAND = 10;
    private static final double MAX = 1500;
    private static final double MISMATCH = 50;
    private static final double STEP_UP = 20; // fake flywheel: tps gained per loop at power 1

    private static DistanceTable table() {
        DistanceTable t = new DistanceTable();
        t.addPoint(D, TARGET);
        return t;
    }

    private static Config cfg() {
        Config c = new Config();
        c.bangBandTps = BAND;
        c.readyTolTps = 20;
        c.dropTolTps = 40;
        c.readyHoldSec = 0.1;
        c.maxTps = MAX;
        c.mismatchTps = MISMATCH;
        c.mismatchHoldSec = 0;      // review Run 4: 0 = cut on the first mismatch loop (the pre-Run-4 rule)
        c.minSpinupTps = 1;         // review Run 4: required, NaN = off (inert TEST value)
        c.spinupTimeoutSec = 1000;  // review Run 4: required, NaN = off (inert TEST value)
        return c;
    }

    private static FlywheelController ctl(Config c) {
        return new FlywheelController(c, table());
    }

    private static void assertOut(Output o, Status s, double power, boolean ready) {
        assertEquals(o.toString(), s, o.status);
        assertEquals(o.toString(), power, o.power, 0.0);
        assertEquals(o.toString(), ready, o.ready);
    }

    /** Result of a fake-flywheel run. */
    private static final class Run {
        double maxRealTps = 0;
        boolean everReady = false;
        Status lastStatus;
    }

    /**
     * Fake flywheel (both motors on one wheel): +20 tps per loop at power 1, -5 tps per loop at 0.
     * enc1 / enc2 turn the real speed into what each encoder reports.
     */
    private static Run simulate(Config c, DoubleUnaryOperator enc1, DoubleUnaryOperator enc2, int loops) {
        FlywheelController f = ctl(c);
        Run r = new Run();
        double real = 0, power = 0, t = 0;
        for (int i = 0; i < loops; i++) {
            real = Math.max(0, real + (power > 0 ? STEP_UP : -5));
            r.maxRealTps = Math.max(r.maxRealTps, real);
            Output o = f.update(S, t, D, enc1.applyAsDouble(real), enc2.applyAsDouble(real));
            power = o.power;
            r.everReady |= o.ready;
            r.lastStatus = o.status;
            t += 0.02;
        }
        return r;
    }

    private static final DoubleUnaryOperator TRUE = v -> v;

    // ── The requirement: one bad encoder never pushes the real speed above target + band ──

    @Test
    public void healthyEncodersReachTargetAndReady() {
        Run r = simulate(cfg(), TRUE, TRUE, 500);
        assertTrue(r.everReady);
        // Bang-bang overshoot of one STEP_UP past target + band is the fake physics, not the controller.
        assertTrue("max " + r.maxRealTps, r.maxRealTps <= TARGET + BAND + STEP_UP);
    }

    @Test
    public void oneEncoderReadsZeroNeverOverspeeds() {
        for (Config c : new Config[] { cfg(), unsetMismatch() }) {
            Run a = simulate(c, TRUE, v -> 0, 500);
            Run b = simulate(c, v -> 0, TRUE, 500);
            assertTrue("max " + a.maxRealTps, a.maxRealTps <= TARGET + BAND + STEP_UP);
            assertTrue("max " + b.maxRealTps, b.maxRealTps <= TARGET + BAND + STEP_UP);
            assertFalse(a.everReady);
            assertFalse(b.everReady);
        }
    }

    @Test
    public void averageOfDeadEncoderWouldHaveOverspedDocumentsR1() {
        // The old behavior (control on the average) with one dead encoder: shown for the record.
        Run old = simulate(unsetMismatch(), v -> v / 2, v -> v / 2, 500);
        assertTrue("old average reached " + old.maxRealTps, old.maxRealTps >= 2 * TARGET - 100);
    }

    @Test
    public void staleLowEncoderNeverOverspeeds() {
        for (Config c : new Config[] { cfg(), unsetMismatch() }) {
            Run r = simulate(c, TRUE, v -> 300, 500); // stuck at a constant low value
            assertTrue("max " + r.maxRealTps, r.maxRealTps <= TARGET + BAND + STEP_UP);
            assertFalse(r.everReady);
        }
    }

    @Test
    public void staleHighEncoderStopsTheFlywheel() {
        // Stuck above the target: the faster reading says "too fast", so power stays 0.
        Run r = simulate(unsetMismatch(), TRUE, v -> 1200, 200);
        assertTrue("max " + r.maxRealTps, r.maxRealTps <= STEP_UP);
        assertFalse(r.everReady);
        // Stuck above maxTps: OVERSPEED every loop.
        Run s = simulate(cfg(), TRUE, v -> MAX + 1, 50);
        assertEquals(Status.OVERSPEED, s.lastStatus);
        assertTrue(s.maxRealTps <= STEP_UP);
    }

    // ── Statuses for single loops ──

    @Test
    public void bothNaNIsOff() {
        FlywheelController f = ctl(cfg());
        f.update(S, 0, D, 0, 0); // power 1
        assertOut(f.update(S, 0.02, D, NaN, NaN), Status.SPINNING_UP, 0, false);
    }

    @Test
    public void oneNaNIsMismatchAndOff() {
        FlywheelController f = ctl(cfg());
        assertOut(f.update(S, 0, D, NaN, 0), Status.ENCODER_MISMATCH, 0, false);
        assertOut(f.update(S, 0, D, 0, NaN), Status.ENCODER_MISMATCH, 0, false);
        assertOut(f.update(S, 0, D, Double.POSITIVE_INFINITY, 1000), Status.ENCODER_MISMATCH, 0, false);
    }

    @Test
    public void mismatchBeyondLimitIsOff() {
        FlywheelController f = ctl(cfg());
        assertOut(f.update(S, 0, D, 500, 500 + MISMATCH + 1), Status.ENCODER_MISMATCH, 0, false);
        // Exactly at the limit is allowed (as Flywheel.isMismatch): bang-bang runs.
        assertOut(f.update(S, 0, D, 500, 500 + MISMATCH), Status.SPINNING_UP, 1, false);
    }

    @Test
    public void overspeedCutoffOnEitherEncoder() {
        FlywheelController f = ctl(cfg());
        assertOut(f.update(S, 0, D, MAX + 1, MAX + 1), Status.OVERSPEED, 0, false);
        assertOut(f.update(S, 0, D, 990, MAX + 1), Status.OVERSPEED, 0, false); // checked before mismatch
        assertOut(unsetMismatchCtl().update(S, 0, D, 990, MAX + 1), Status.OVERSPEED, 0, false);
        assertOut(unsetMismatchCtl().update(S, 0, D, MAX + 1, 990), Status.OVERSPEED, 0, false);
        // At exactly maxTps it is not overspeed (above target + band, so bang-bang gives 0 anyway).
        assertOut(unsetMismatchCtl().update(S, 0, D, MAX, MAX), Status.CONFIG_UNSET, 0, false);
    }

    @Test
    public void overspeedRecoversWhenTheReadingDrops() {
        FlywheelController f = ctl(cfg());
        assertOut(f.update(S, 0, D, MAX + 1, MAX + 1), Status.OVERSPEED, 0, false);
        assertOut(f.update(S, 0.02, D, 0, 0), Status.SPINNING_UP, 1, false);
    }

    @Test
    public void targetAboveMaxIsOff() {
        Config c = cfg();
        c.maxTps = TARGET - 1;
        assertOut(ctl(c).update(S, 0, D, 0, 0), Status.TARGET_ABOVE_MAX, 0, false);
        Config fb = cfg();
        fb.fallbackTps = MAX + 100;
        assertOut(ctl(fb).update(S, 0, NaN, 0, 0), Status.TARGET_ABOVE_MAX, 0, false);
    }

    @Test
    public void bangBangUsesTheFasterReading() {
        FlywheelController f = ctl(cfg());
        // Faster reading 1015 > target + band: power 0, even though the other reads 995.
        assertEquals(0, f.update(S, 0, D, 995, 1015).power, 0.0);
        assertEquals(0, f.update(S, 0, D, 1015, 995).power, 0.0);
        // Both below target - band: power 1.
        assertEquals(1, f.update(S, 0, D, 950, 960).power, 0.0);
    }

    // ── NaN configuration ──

    @Test
    public void unsetMaxTpsRefusesToRun() {
        Config c = cfg();
        c.maxTps = NaN;
        assertOut(ctl(c).update(S, 0, D, 0, 0), Status.CONFIG_UNSET, 0, false);
        assertOut(ctl(c).update(S, 0, D, TARGET, TARGET), Status.CONFIG_UNSET, 0, false);
    }

    @Test
    public void unsetMismatchRunsButNeverReady() {
        FlywheelController f = unsetMismatchCtl();
        assertOut(f.update(S, 0, D, 0, 0), Status.CONFIG_UNSET, 1, false);
        for (int i = 1; i <= 20; i++) {
            assertOut(f.update(S, i * 0.1, D, TARGET, TARGET), Status.CONFIG_UNSET, 1, false);
        }
    }

    @Test
    public void defaultConfigHasNewSettingsUnset() {
        assertTrue(Double.isNaN(new Config().maxTps));
        assertTrue(Double.isNaN(new Config().mismatchTps));
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeMaxTpsRejected() {
        Config c = cfg();
        c.maxTps = -1;
        ctl(c);
    }

    @Test(expected = IllegalArgumentException.class)
    public void zeroMismatchTpsRejected() {
        Config c = cfg();
        c.mismatchTps = 0;
        ctl(c);
    }

    // ── READY needs both motors ──

    @Test
    public void readyNeedsBothWithinTolerance() {
        FlywheelController f = ctl(cfg());
        // One reading 30 below target (> readyTol 20, < mismatch 50): never READY.
        for (int i = 0; i <= 10; i++) assertFalse(f.update(S, i * 0.05, D, TARGET, TARGET - 30).ready);
        // Both within 20: READY after the hold time.
        f.update(S, 1.0, D, TARGET, TARGET - 15);
        assertFalse(f.update(S, 1.05, D, TARGET, TARGET - 15).ready);
        assertTrue(f.update(S, 1.11, D, TARGET, TARGET - 15).ready);
    }

    @Test
    public void readyDropsWhenEitherReadingLeavesDropTolerance() {
        FlywheelController f = ctl(cfg());
        f.update(S, 0, D, TARGET, TARGET);
        assertTrue(f.update(S, 0.2, D, TARGET, TARGET).ready);
        assertTrue(f.update(S, 0.3, D, TARGET, TARGET - 40).ready);   // error 40 = drop tol: stays
        assertFalse(f.update(S, 0.4, D, TARGET, TARGET - 45).ready);  // error 45 > drop tol: drops
    }

    @Test
    public void singleReadingOverloadEqualsSameValueTwice() {
        FlywheelController a = ctl(cfg()), b = ctl(cfg());
        double[] speeds = { 0, 400, 900, 995, 1000, 1005, 1012, 1000, 1000, NaN, 1000, MAX + 1, 0 };
        for (int i = 0; i < speeds.length; i++) {
            Output x = a.update(S, i * 0.05, D, speeds[i]);
            Output y = b.update(S, i * 0.05, D, speeds[i], speeds[i]);
            assertEquals(x.toString(), y.status, x.status);
            assertEquals(x.toString(), y.power, x.power, 0.0);
            assertEquals(x.toString(), y.ready, x.ready);
        }
    }

    // ── Through cycleStep (the method V2TeleOp calls) ──

    @Test
    public void cycleStepWithDeadEncoderGivesPowerZeroAndNotReady() {
        IntakeTransferController.Config ic = new IntakeTransferController.Config();
        ic.requireShooterReady = true;
        IntakeTransferController itc = new IntakeTransferController(ic);
        FlywheelController f = ctl(cfg());
        DistanceTable hoodTable = new DistanceTable();
        hoodTable.addPoint(D, 0.5);
        HoodSelector hood = new HoodSelector(0.2, 0.8);

        IntakeTransferController.Inputs in = new IntakeTransferController.Inputs();
        in.sensor1DistIn = NaN;
        in.sensor2DistIn = NaN;
        in.gateConfigured = true;
        // Healthy motor at 600 (below target), other encoder dead at 0: mismatch -> power 0.
        CycleResult r = ShooterLogicV2.cycleStep(S, 0, D, 600, 0, in, itc, f, hood, hoodTable);
        assertEquals(Status.ENCODER_MISMATCH, r.flywheel.status);
        assertEquals(0, r.flywheelPower, 0.0);
        assertFalse(r.shooterReady);
        // Both healthy and low: power 1.
        r = ShooterLogicV2.cycleStep(S, 0.02, D, 600, 600, in, itc, f, hood, hoodTable);
        assertEquals(1, r.flywheelPower, 0.0);
    }

    private static Config unsetMismatch() {
        Config c = cfg();
        c.mismatchTps = NaN;
        return c;
    }

    private static FlywheelController unsetMismatchCtl() {
        return ctl(unsetMismatch());
    }
}
