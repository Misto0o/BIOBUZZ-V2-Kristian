package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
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
 * Review Run 4, item 1: flywheel spin-up timeout. If power 1 is commanded and neither encoder reads
 * above minSpinupTps within spinupTimeoutSec, power 0 and ENCODER_DEAD, latched until SHOOT is left.
 * Both settings NaN = the flywheel refuses to run (CONFIG_UNSET). Every number is a TEST value.
 */
public class FlywheelSpinupTimeoutTest {

    private static final RobotMode S = RobotMode.SHOOT;
    private static final RobotMode I = RobotMode.INTAKE;
    private static final double NaN = Double.NaN;
    private static final double D = 50;        // inches
    private static final double TARGET = 1000; // ticks/s at D
    private static final double MIN = 100;     // minSpinupTps (TEST)
    private static final double TIMEOUT = 0.5; // spinupTimeoutSec (TEST)
    private static final double DT = 0.02;

    private static DistanceTable table() {
        DistanceTable t = new DistanceTable();
        t.addPoint(D, TARGET);
        return t;
    }

    private static Config cfg() {
        Config c = new Config();
        c.bangBandTps = 10;
        c.readyTolTps = 20;
        c.dropTolTps = 40;
        c.readyHoldSec = 0.1;
        c.maxTps = 1500;
        c.mismatchTps = 50;
        c.minSpinupTps = MIN;
        c.spinupTimeoutSec = TIMEOUT;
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

    /** Fake flywheel as in FlywheelTwoEncoderTest: +stepUp tps per loop at power 1, -5 at power 0. */
    private static boolean everDead(Config c, double stepUp, DoubleUnaryOperator enc1,
                                    DoubleUnaryOperator enc2, int loops) {
        FlywheelController f = ctl(c);
        double real = 0, power = 0, t = 0;
        boolean dead = false;
        for (int i = 0; i < loops; i++) {
            real = Math.max(0, real + (power > 0 ? stepUp : -5));
            Output o = f.update(S, t, D, enc1.applyAsDouble(real), enc2.applyAsDouble(real));
            power = o.power;
            dead |= o.status == Status.ENCODER_DEAD;
            t += DT;
        }
        return dead;
    }

    // ── Both encoders dead ──

    @Test
    public void bothEncodersZeroCutsPowerAfterTheTimeout() {
        FlywheelController f = ctl(cfg());
        assertOut(f.update(S, 0, D, 0, 0), Status.SPINNING_UP, 1, false);   // timer starts
        assertOut(f.update(S, 0.48, D, 0, 0), Status.SPINNING_UP, 1, false);
        assertOut(f.update(S, 0.52, D, 0, 0), Status.ENCODER_DEAD, 0, false);
    }

    @Test
    public void encoderDeadIsLatchedWhileInShoot() {
        FlywheelController f = ctl(cfg());
        f.update(S, 0, D, 0, 0);
        assertEquals(Status.ENCODER_DEAD, f.update(S, 0.6, D, 0, 0).status);
        // Readings come back (even healthy ones): still latched, power 0.
        assertOut(f.update(S, 0.62, D, 500, 500), Status.ENCODER_DEAD, 0, false);
        assertOut(f.update(S, 5.0, D, TARGET, TARGET), Status.ENCODER_DEAD, 0, false);
        assertOut(f.update(S, 5.1, D, NaN, NaN), Status.ENCODER_DEAD, 0, false);
    }

    @Test
    public void bothEncodersZeroInTheFakeFlywheelTrips() {
        assertTrue(everDead(cfg(), 20, v -> 0, v -> 0, 100));
    }

    // ── One encoder dead: the healthy one rises, so no ENCODER_DEAD (the mismatch check owns it) ──

    @Test
    public void oneEncoderDeadDoesNotTripTheSpinupCheck() {
        Config noMismatch = cfg();
        noMismatch.mismatchTps = NaN;
        for (Config c : new Config[] { cfg(), noMismatch }) {
            assertFalse(everDead(c, 20, v -> v, v -> 0, 500));
            assertFalse(everDead(c, 20, v -> 0, v -> v, 500));
        }
    }

    // ── Slow but valid spin-up ──

    @Test
    public void slowButValidSpinUpDoesNotTrip() {
        // +5 tps per loop of 0.02 s: passes MIN (100) on loop 21, t = 0.42 s, before the 0.5 s limit.
        Config c = cfg();
        c.mismatchTps = NaN; // keep the test about the spin-up check only
        FlywheelController f = ctl(c);
        double real = 0, t = 0;
        for (int i = 0; i < 500; i++) {
            Output o = f.update(S, t, D, real, real);
            assertNotEquals(o.toString(), Status.ENCODER_DEAD, o.status);
            if (o.power > 0) real += 5;
            t += DT;
        }
        assertTrue("reached " + real, real >= TARGET - 10);
    }

    @Test
    public void tooSlowSpinUpTrips() {
        // +3 tps per loop: passes MIN only on loop 34 (t = 0.66 s), after the limit.
        assertTrue(everDead(cfg(), 3, v -> v, v -> v, 100));
    }

    @Test
    public void readingAtExactlyMinIsNotAbove() {
        FlywheelController f = ctl(cfg());
        f.update(S, 0, D, MIN, MIN);
        assertOut(f.update(S, 0.6, D, MIN, MIN), Status.ENCODER_DEAD, 0, false);
    }

    @Test
    public void timerRestartsWhenPowerIsCutOrTheReadingIsAboveMin() {
        FlywheelController f = ctl(cfg());
        f.update(S, 0, D, 0, 0);                                         // timer from 0
        assertEquals(1, f.update(S, 0.3, D, 150, 150).power, 0.0);       // above MIN: timer cleared
        assertOut(f.update(S, 0.4, D, 0, 0), Status.SPINNING_UP, 1, false); // below again: from 0.4
        assertOut(f.update(S, 0.85, D, 0, 0), Status.SPINNING_UP, 1, false);
        assertOut(f.update(S, 0.95, D, 0, 0), Status.ENCODER_DEAD, 0, false);
    }

    @Test
    public void powerZeroIsNotCommandedSoNoTrip() {
        // Above target + band: bang-bang gives 0, nothing is commanded, the slow reading can't trip.
        FlywheelController f = ctl(cfg());
        f.update(S, 0, D, 1100, 1100);
        assertOut(f.update(S, 0.02, D, 1005, 1005), Status.SPINNING_UP, 0, false); // in band, keeps 0
        Config c = cfg();
        c.minSpinupTps = 1200; // TEST: above the wheel speed on purpose
        FlywheelController g = ctl(c);
        for (int i = 0; i < 100; i++) {
            assertNotEquals(Status.ENCODER_DEAD, g.update(S, i * DT, D, 1100, 1100).status);
        }
    }

    // ── NaN configuration ──

    @Test
    public void nanSpinupSettingsRefuseToRun() {
        for (int k = 0; k < 3; k++) {
            Config c = cfg();
            if (k != 1) c.minSpinupTps = NaN;
            if (k != 0) c.spinupTimeoutSec = NaN;
            Output o = ctl(c).update(S, 0, D, 0, 0);
            assertOut(o, Status.CONFIG_UNSET, 0, false);
            assertEquals(TARGET, o.targetTps, 0.0);
        }
    }

    @Test
    public void defaultConfigHasSpinupSettingsUnset() {
        assertTrue(Double.isNaN(new Config().minSpinupTps));
        assertTrue(Double.isNaN(new Config().spinupTimeoutSec));
    }

    @Test(expected = IllegalArgumentException.class)
    public void zeroTimeoutRejected() {
        Config c = cfg();
        c.spinupTimeoutSec = 0;
        ctl(c);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeMinRejected() {
        Config c = cfg();
        c.minSpinupTps = -1;
        ctl(c);
    }

    @Test(expected = IllegalArgumentException.class)
    public void infiniteTimeoutRejected() {
        Config c = cfg();
        c.spinupTimeoutSec = Double.POSITIVE_INFINITY;
        ctl(c);
    }

    // ── Latch cleared on leaving SHOOT ──

    @Test
    public void latchClearedOnLeavingShoot() {
        FlywheelController f = ctl(cfg());
        f.update(S, 0, D, 0, 0);
        assertEquals(Status.ENCODER_DEAD, f.update(S, 0.6, D, 0, 0).status);
        assertOut(f.update(I, 0.7, D, 0, 0), Status.NOT_SHOOT_MODE, 0, false);
        // Back in SHOOT: runs again, with a fresh timer from the re-entry.
        assertOut(f.update(S, 0.8, D, 0, 0), Status.SPINNING_UP, 1, false);
        assertOut(f.update(S, 1.25, D, 0, 0), Status.SPINNING_UP, 1, false);
        assertOut(f.update(S, 1.32, D, 0, 0), Status.ENCODER_DEAD, 0, false);
    }

    @Test
    public void healthyRunAfterClearingReachesReady() {
        FlywheelController f = ctl(cfg());
        f.update(S, 0, D, 0, 0);
        f.update(S, 0.6, D, 0, 0); // ENCODER_DEAD
        f.update(I, 0.7, D, 0, 0);
        f.update(S, 0.8, D, TARGET, TARGET);
        assertOut(f.update(S, 0.95, D, TARGET, TARGET), Status.READY, 0, true);
    }

    // ── Through cycleStep (the method V2TeleOp calls) ──

    @Test
    public void cycleStepWithBothEncodersDeadGivesPowerZero() {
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

        CycleResult r = ShooterLogicV2.cycleStep(S, 0, D, 0, 0, in, itc, f, hood, hoodTable);
        assertEquals(1, r.flywheelPower, 0.0);
        r = ShooterLogicV2.cycleStep(S, 0.6, D, 0, 0, in, itc, f, hood, hoodTable);
        assertEquals(Status.ENCODER_DEAD, r.flywheel.status);
        assertEquals(0, r.flywheelPower, 0.0);
        assertFalse(r.shooterReady);
    }
}
