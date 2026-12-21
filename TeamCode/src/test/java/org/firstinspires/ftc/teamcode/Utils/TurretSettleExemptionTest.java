package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.GuardConfig;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.GuardStatus;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.RawAngleSource;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.TurretController;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.TurretLoop;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.TurretServos;
import org.junit.Test;

/**
 * Review Run 4, item 3: settle exemption for the turret stall check (GuardConfig.settledDeadbandDeg).
 * Inside the deadband around the target the stall check is suspended; NaN = applies everywhere (as
 * before). Fake turret as in TurretGuardTest, plus a physical stop ("stuck" short of the target).
 * kP = 0.2 so that 1 deg of error still pushes with 0.2 >= STALL_MIN_POWER 0.1. All TEST values.
 */
public class TurretSettleExemptionTest {

    private static final double NaN = Double.NaN;
    private static final double R = TurretEncoderTracker.DEFAULT_RATIO;
    private static final double DT = 0.02;
    private static final double RATE = 100;      // turret deg/s at power 1 (fake)
    private static final double STALL_SEC = 0.3;
    private static final double DEADBAND = 2.0;  // settledDeadbandDeg (TEST)

    private static GuardConfig guard(double deadband) {
        return new GuardConfig(5, 5, STALL_SEC, 1.0, 0.1, deadband);
    }

    /** Fake turret + geared encoder; it can't pass stopDeg (stiction / an obstacle); frozen = stale. */
    private static final class FakeTurret implements RawAngleSource, TurretControl.PowerOutput {
        double physicalDeg = 0;
        double stopDeg = Double.POSITIVE_INFINITY;
        boolean frozen = false;
        double frozenRaw = 0;
        final List<Double> sent = new ArrayList<>();

        @Override public double readRawDegrees() {
            if (frozen) return frozenRaw;
            return ((physicalDeg * R) % 360 + 360) % 360;
        }

        @Override public void setPower(double power) {
            sent.add(power);
            physicalDeg = Math.min(stopDeg, physicalDeg + power * RATE * DT);
        }

        void freeze() {
            frozenRaw = readRawDegrees();
            frozen = true;
        }
    }

    private FakeTurret turret;

    private TurretLoop loop(GuardConfig g) {
        turret = new FakeTurret();
        TurretLoop l = new TurretLoop(turret, new TurretEncoderTracker(R, 1),
                new TurretController(0.2, 0, 1), turret, g);
        l.setLimits(-90, 90);
        return l;
    }

    private static void run(TurretLoop l, int loops) {
        for (int i = 0; i < loops; i++) l.update(DT);
    }

    // ── Stopping just short of the target while still being pushed ──

    @Test
    public void stoppedJustShortOfTheTargetWhilePushedDoesNotTrip() {
        TurretLoop l = loop(guard(DEADBAND));
        turret.stopDeg = 44; // 1 deg short of the target
        assertTrue(l.home(0));
        l.setTargetDeg(45);
        run(l, 300); // 6 s, 20 x STALL_SEC
        assertEquals(GuardStatus.OK, l.getGuardStatus());
        assertEquals(44, l.getAngleDeg(), 1e-6);
        // Still pushed at >= STALL_MIN_POWER: only the exemption keeps it from tripping.
        assertEquals(0.2, l.getLastPower(), 1e-6);
    }

    @Test
    public void sameCaseWithoutTheExemptionTripsAsBefore() {
        for (GuardConfig g : new GuardConfig[] { guard(NaN), new GuardConfig(5, 5, STALL_SEC, 1.0, 0.1) }) {
            TurretLoop l = loop(g);
            turret.stopDeg = 44;
            assertTrue(l.home(0));
            l.setTargetDeg(45);
            run(l, 300);
            assertEquals(GuardStatus.STALE_NO_MOTION, l.getGuardStatus());
            assertEquals(0.0, l.getLastPower(), 0.0);
        }
    }

    @Test
    public void stuckOutsideTheDeadbandStillTrips() {
        TurretLoop l = loop(guard(DEADBAND));
        turret.stopDeg = 40; // 5 deg short: outside the 2 deg deadband
        assertTrue(l.home(0));
        l.setTargetDeg(45);
        run(l, 300);
        assertEquals(GuardStatus.STALE_NO_MOTION, l.getGuardStatus());
    }

    @Test
    public void staleEncoderFarFromTheTargetStillTrips() {
        TurretLoop l = loop(guard(DEADBAND));
        assertTrue(l.home(0));
        turret.freeze();
        l.setTargetDeg(45);
        double t = 0;
        while (l.getGuardStatus() == GuardStatus.OK && t < 2) {
            l.update(DT);
            t += DT;
        }
        assertEquals(GuardStatus.STALE_NO_MOTION, l.getGuardStatus());
        assertTrue("tripped after " + t + " s", t <= STALL_SEC + 3 * DT);
    }

    @Test
    public void leavingTheDeadbandStartsAFreshStallWindow() {
        TurretLoop l = loop(guard(DEADBAND));
        assertTrue(l.home(0));
        turret.freeze();               // angle stays 0 whatever the power
        l.setTargetDeg(45);
        run(l, 10);                    // 0.2 s of pushing without motion (window ~0.18 s)
        assertEquals(GuardStatus.OK, l.getGuardStatus());
        l.setTargetDeg(1);             // inside the deadband: power 0.2, suspended
        run(l, 50);
        assertEquals(GuardStatus.OK, l.getGuardStatus());
        assertEquals(0.2, l.getLastPower(), 1e-6);
        l.setTargetDeg(45);            // outside again: the old 0.18 s must not count
        int loops = 0;
        while (l.getGuardStatus() == GuardStatus.OK && loops < 100) {
            l.update(DT);
            loops++;
        }
        assertEquals(GuardStatus.STALE_NO_MOTION, l.getGuardStatus());
        assertTrue("tripped after " + loops + " loops", loops * DT >= STALL_SEC - DT);
    }

    @Test
    public void normalMoveIsIdenticalWithAndWithoutTheExemption() {
        TurretLoop a = loop(guard(DEADBAND));
        FakeTurret ta = turret;
        TurretLoop b = loop(guard(NaN));
        FakeTurret tb = turret;
        assertTrue(a.home(0));
        assertTrue(b.home(0));
        a.setTargetDeg(-30);
        b.setTargetDeg(-30);
        for (int i = 0; i < 200; i++) assertEquals("loop " + i, b.update(DT), a.update(DT), 0.0);
        assertEquals(tb.sent, ta.sent);
        assertEquals(GuardStatus.OK, a.getGuardStatus());
    }

    // ── Configuration ──

    @Test
    public void nanDeadbandIsValidAndInvalidValuesRefuseToMove() {
        assertTrue(guard(NaN).isValid());
        assertTrue(guard(DEADBAND).isValid());
        for (double bad : new double[] { 0, -1, Double.POSITIVE_INFINITY }) {
            GuardConfig g = guard(bad);
            assertFalse("deadband " + bad, g.isValid());
            TurretLoop l = loop(g);
            assertTrue(l.home(0));
            l.setTargetDeg(45);
            for (int i = 0; i < 20; i++) assertEquals(0.0, l.update(DT), 0.0);
            assertEquals(GuardStatus.THRESHOLDS_UNSET, l.getGuardStatus());
        }
    }

    @Test
    public void fiveArgumentConstructorHasNoExemption() {
        assertTrue(Double.isNaN(new GuardConfig(5, 5, STALL_SEC, 1.0, 0.1).settledDeadbandDeg));
        assertTrue(Double.isNaN(GuardConfig.UNSET.settledDeadbandDeg));
    }

    @Test
    public void productionDeadbandIsUnset() {
        assertTrue(Double.isNaN(TurretServos.SETTLED_DEADBAND_DEG));
    }
}
