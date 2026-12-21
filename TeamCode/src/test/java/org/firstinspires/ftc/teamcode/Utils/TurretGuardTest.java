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
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.StallDetector;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.TurretServos;
import org.junit.Test;

/**
 * Review Fix 3: runaway / stale guard inside TurretLoop (the match path used by V2TeleOp).
 * A fake turret: servo power moves the physical angle (RATE deg/s at power 1), and the geared
 * encoder reports physical angle x ratio (mod 360). Every number (gains, limits, thresholds, rate)
 * is a TEST value, not a robot value.
 */
public class TurretGuardTest {

    private static final double NaN = Double.NaN;
    private static final double R = TurretEncoderTracker.DEFAULT_RATIO;
    private static final double DT = 0.02;
    private static final double RATE = 100;  // turret deg/s at power 1 (fake)
    private static final GuardConfig GUARD = new GuardConfig(5, 5, 0.3, 1.0, 0.1);
    private static final GuardConfig NEVER_TRIPS = new GuardConfig(1e6, 1e6, 1e6, 1.0, 1.0);

    /** Fake turret + encoder. direction = -1 simulates a reversed servo; frozen = stale encoder. */
    private static final class FakeTurret implements RawAngleSource, TurretControl.PowerOutput {
        double physicalDeg = 0;
        double direction = 1;
        boolean frozen = false;
        double frozenRaw = 0;
        boolean nanReading = false;
        final List<Double> sent = new ArrayList<>();

        @Override public double readRawDegrees() {
            if (nanReading) return NaN;
            if (frozen) return frozenRaw;
            return ((physicalDeg * R) % 360 + 360) % 360;
        }

        @Override public void setPower(double power) {
            sent.add(power);
            physicalDeg += direction * power * RATE * DT;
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
                new TurretController(0.02, 0, 1), turret, g);
        l.setLimits(-90, 90);
        return l;
    }

    private static void run(TurretLoop l, int loops) {
        for (int i = 0; i < loops; i++) l.update(DT);
    }

    // ── Normal motion is unaffected ──

    @Test
    public void normalMoveToTargetIsUnaffected() {
        TurretLoop guarded = loop(GUARD);
        FakeTurret a = turret;
        TurretLoop loose = loop(NEVER_TRIPS);
        FakeTurret b = turret;
        assertTrue(guarded.home(0));
        assertTrue(loose.home(0));
        guarded.setTargetDeg(45);
        loose.setTargetDeg(45);
        for (int i = 0; i < 300; i++) {
            double pa = guarded.update(DT);
            double pb = loose.update(DT);
            assertEquals("loop " + i, pb, pa, 0.0);
            assertEquals(GuardStatus.OK, guarded.getGuardStatus());
        }
        assertEquals(45, guarded.getAngleDeg(), 1.0);
        assertEquals(a.sent, b.sent);
        // A new target in the other direction is fine too.
        guarded.setTargetDeg(-30);
        run(guarded, 400);
        assertEquals(GuardStatus.OK, guarded.getGuardStatus());
        assertEquals(-30, guarded.getAngleDeg(), 1.0);
    }

    // ── Stale / unplugged encoder ──

    @Test
    public void staleEncoderTripsAndLatches() {
        TurretLoop l = loop(GUARD);
        assertTrue(l.home(0));
        turret.freeze(); // an unplugged analog encoder reads a constant voltage
        l.setTargetDeg(45);
        double t = 0;
        while (l.getGuardStatus() == GuardStatus.OK && t < 2) {
            l.update(DT);
            t += DT;
        }
        assertEquals(GuardStatus.STALE_NO_MOTION, l.getGuardStatus());
        assertTrue("tripped after " + t + " s", t <= 0.3 + 3 * DT);
        // Latched: power 0 from now on, even if the encoder comes back.
        turret.frozen = false;
        for (int i = 0; i < 100; i++) assertEquals(0.0, l.update(DT), 0.0);
        assertEquals(GuardStatus.STALE_NO_MOTION, l.getGuardStatus());
        assertEquals(0.0, turret.sent.get(turret.sent.size() - 1), 0.0);
    }

    @Test
    public void invalidReadingWhileHomedTripsAndLatches() {
        TurretLoop l = loop(GUARD);
        assertTrue(l.home(0));
        l.setTargetDeg(45);
        run(l, 5);
        turret.nanReading = true;
        assertEquals(0.0, l.update(DT), 0.0);
        assertEquals(GuardStatus.STALE_ENCODER_INVALID, l.getGuardStatus());
        turret.nanReading = false;
        run(l, 20);
        assertEquals(GuardStatus.STALE_ENCODER_INVALID, l.getGuardStatus());
        assertEquals(0.0, l.getLastPower(), 0.0);
    }

    @Test
    public void invalidReadingBeforeHomingDoesNotTrip() {
        TurretLoop l = loop(GUARD);
        turret.nanReading = true;
        run(l, 10);
        assertEquals(GuardStatus.OK, l.getGuardStatus());
        turret.nanReading = false;
        assertTrue(l.home(0));
        l.setTargetDeg(20);
        run(l, 200);
        assertEquals(GuardStatus.OK, l.getGuardStatus());
        assertEquals(20, l.getAngleDeg(), 1.0);
    }

    // ── Reversed (wrong servo direction or encoder sign) ──

    @Test
    public void reversedMotionTripsRunaway() {
        TurretLoop l = loop(GUARD);
        turret.direction = -1;
        assertTrue(l.home(0));
        l.setTargetDeg(45);
        run(l, 50);
        assertEquals(GuardStatus.RUNAWAY_OPPOSITE_MOTION, l.getGuardStatus());
        assertEquals(0.0, l.getLastPower(), 0.0);
        // It stopped early: only a few degrees the wrong way, never near the -90 limit.
        assertTrue("moved " + turret.physicalDeg, turret.physicalDeg > -10);
    }

    @Test
    public void errorGrowingIsReportedWhenItTripsFirst() {
        TurretLoop l = loop(new GuardConfig(50, 5, 0.3, 1.0, 0.1));
        turret.direction = -1;
        assertTrue(l.home(0));
        l.setTargetDeg(45);
        run(l, 50);
        assertEquals(GuardStatus.RUNAWAY_ERROR_GROWING, l.getGuardStatus());
        assertEquals(0.0, l.getLastPower(), 0.0);
    }

    // ── Recovery ──

    @Test
    public void reHomeClearsTheTripAndMovesAgain() {
        TurretLoop l = loop(GUARD);
        assertTrue(l.home(0));
        turret.freeze();
        l.setTargetDeg(45);
        run(l, 50);
        assertEquals(GuardStatus.STALE_NO_MOTION, l.getGuardStatus());

        turret.frozen = false;          // encoder fixed
        turret.physicalDeg = 0;         // turret put back at home by hand
        assertTrue(l.home(0));
        assertEquals(GuardStatus.OK, l.getGuardStatus());
        run(l, 300);
        assertEquals(GuardStatus.OK, l.getGuardStatus());
        assertEquals(45, l.getAngleDeg(), 1.0);
    }

    @Test
    public void failedHomeKeepsTheTrip() {
        TurretLoop l = loop(GUARD);
        assertTrue(l.home(0));
        turret.freeze();
        l.setTargetDeg(45);
        run(l, 50);
        turret.nanReading = true;
        assertFalse(l.home(0));
        assertEquals(GuardStatus.STALE_NO_MOTION, l.getGuardStatus());
    }

    @Test
    public void restoreClearsTheTrip() {
        TurretLoop a = loop(GUARD);
        assertTrue(a.home(10));
        TurretEncoderTracker.Snapshot s = a.snapshot();
        FakeTurret t = turret;
        TurretLoop b = new TurretLoop(t, new TurretEncoderTracker(R, 1),
                new TurretController(0.02, 0, 1), t, GUARD);
        b.setLimits(-90, 90);
        assertTrue(b.home(10));
        t.freeze();
        b.setTargetDeg(45);
        run(b, 50);
        assertEquals(GuardStatus.STALE_NO_MOTION, b.getGuardStatus());
        assertTrue(b.restore(s, 5));
        assertEquals(GuardStatus.OK, b.getGuardStatus());
    }

    // ── NaN thresholds: refuses to move ──

    @Test
    public void nanThresholdsRefuseToMove() {
        GuardConfig[] configs = {
                GuardConfig.UNSET,
                new GuardConfig(NaN, 5, 0.3, 1.0, 0.1),
                new GuardConfig(5, NaN, 0.3, 1.0, 0.1),
                new GuardConfig(5, 5, NaN, 1.0, 0.1),
                new GuardConfig(5, 5, 0.3, NaN, 0.1),
                new GuardConfig(5, 5, 0.3, 1.0, NaN),
                new GuardConfig(5, 5, 0.3, 1.0, 1.5),   // minPower above 1
                new GuardConfig(0, 5, 0.3, 1.0, 0.1),   // not > 0
                null,                                    // treated as UNSET
        };
        for (GuardConfig g : configs) {
            TurretLoop l = loop(g);
            assertTrue(l.home(0));
            l.setTargetDeg(45);
            for (int i = 0; i < 50; i++) assertEquals(0.0, l.update(DT), 0.0);
            assertEquals(GuardStatus.THRESHOLDS_UNSET, l.getGuardStatus());
            assertEquals(0.0, turret.physicalDeg, 0.0);
        }
    }

    @Test
    public void fourArgumentConstructorRefusesToMove() {
        FakeTurret t = new FakeTurret();
        TurretLoop l = new TurretLoop(t, new TurretEncoderTracker(R, 1),
                new TurretController(0.02, 0, 1), t);
        l.setLimits(-90, 90);
        assertTrue(l.home(0));
        l.setTargetDeg(45);
        for (int i = 0; i < 50; i++) assertEquals(0.0, l.update(DT), 0.0);
        assertEquals(GuardStatus.THRESHOLDS_UNSET, l.getGuardStatus());
    }

    @Test
    public void productionThresholdsAreUnset() {
        GuardConfig g = new GuardConfig(TurretServos.RUNAWAY_OPPOSITE_DEG, TurretServos.RUNAWAY_ERROR_GROWTH_DEG,
                TurretServos.STALL_SEC, TurretServos.STALL_MIN_MOVE_DEG, TurretServos.STALL_MIN_POWER);
        assertFalse(g.isValid());
    }

    // ── StallDetector on its own ──

    @Test
    public void stallTripsOnlyAfterStallSecWithoutMotion() {
        StallDetector d = new StallDetector();
        assertFalse(d.update(10, 0.5, DT, 0.3, 1.0, 0.1)); // window starts
        double t = 0;
        boolean tripped = false;
        while (!tripped && t < 1) {
            tripped = d.update(10, 0.5, DT, 0.3, 1.0, 0.1);
            t += DT;
        }
        assertTrue(tripped);
        assertEquals(0.3, t, DT + 1e-9);
        assertTrue(d.isTripped());
        assertTrue(d.update(50, 0.5, DT, 0.3, 1.0, 0.1)); // latched
        d.reset();
        assertFalse(d.isTripped());
    }

    @Test
    public void stallMotionRestartsTheWindow() {
        StallDetector d = new StallDetector();
        double angle = 0;
        for (int i = 0; i < 500; i++) {
            angle += 0.1; // 1 deg every 10 loops = 0.2 s < 0.3 s
            assertFalse("loop " + i, d.update(angle, 0.5, DT, 0.3, 1.0, 0.1));
        }
    }

    @Test
    public void stallIgnoresSmallPowerAndSignChanges() {
        StallDetector d = new StallDetector();
        for (int i = 0; i < 500; i++) assertFalse(d.update(10, 0.05, DT, 0.3, 1.0, 0.1)); // below minPower
        for (int i = 0; i < 500; i++) {
            double p = (i % 10 < 5) ? 0.5 : -0.5; // sign flips every 0.1 s
            assertFalse(d.update(10, p, DT, 0.3, 1.0, 0.1));
        }
        for (int i = 0; i < 500; i++) assertFalse(d.update(NaN, 0.5, DT, 0.3, 1.0, 0.1)); // unknown angle
    }

    @Test
    public void stallNaNThresholdsNeverTrip() {
        StallDetector d = new StallDetector();
        for (int i = 0; i < 500; i++) {
            assertFalse(d.update(10, 1.0, DT, NaN, 1.0, 0.1));
            assertFalse(d.update(10, 1.0, DT, 0.3, 1.0, NaN));
        }
        assertFalse(StallDetector.thresholdsValid(NaN, 1, 0.1));
        assertFalse(StallDetector.thresholdsValid(0.3, NaN, 0.1));
        assertFalse(StallDetector.thresholdsValid(0.3, 1, NaN));
        assertFalse(StallDetector.thresholdsValid(0.3, 1, 0));
        assertFalse(StallDetector.thresholdsValid(0.3, 1, 1.01));
        assertTrue(StallDetector.thresholdsValid(0.3, 1, 1.0));
    }
}
