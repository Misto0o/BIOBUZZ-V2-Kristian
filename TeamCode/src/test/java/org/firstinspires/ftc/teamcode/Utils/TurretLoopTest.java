package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.robot.V2Turret;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.V2Turret.PowerOutput;
import org.firstinspires.ftc.teamcode.robot.V2Turret.RawAngleSource;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretController;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.robot.V2Turret.HiveTargets;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretTargetSelector;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretLoop;

// Gains, limits and tolerances below are arbitrary TEST values, not robot values.
public class TurretLoopTest {

    private static final double EPS = 1e-9;
    private static final double R = TurretEncoderTracker.DEFAULT_RATIO;

    private static final class FakeSource implements RawAngleSource {
        double raw = 0;
        @Override public double readRawDegrees() { return raw; }
    }

    private static final class FakeOutput implements PowerOutput {
        final List<Double> sent = new ArrayList<>();
        @Override public void setPower(double power) { sent.add(power); }
        double last() { return sent.get(sent.size() - 1); }
    }

    private FakeSource src;
    private FakeOutput out;

    private TurretLoop newLoop() {
        src = new FakeSource();
        out = new FakeOutput();
        // Review Fix 3: without guard thresholds the loop refuses to move (THRESHOLDS_UNSET), so these
        // older tests pass huge TEST thresholds that never trip. The guard itself: TurretGuardTest.
        return new TurretLoop(src, new TurretEncoderTracker(R, 1),
                new TurretController(0.01, 0, 1), out,
                new V2Turret.GuardConfig(1e6, 1e6, 1e6, 1.0, 1.0));
    }

    @Test
    public void outputStaysZeroWhileUnhomed() {
        TurretLoop loop = newLoop();
        loop.setLimits(-90, 90);
        loop.setTargetDeg(45);
        for (int i = 0; i < 50; i++) {
            src.raw = (i * 7) % 360; // encoder moving
            loop.update(0.02);
        }
        assertEquals(50, out.sent.size());
        for (double p : out.sent) assertEquals(0.0, p, 0.0);
        assertFalse(loop.isHomed());
    }

    @Test
    public void zeroWhenHomedButLimitsUnset() {
        TurretLoop loop = newLoop();
        assertTrue(loop.home(0));
        loop.setTargetDeg(45);
        assertEquals(0.0, loop.update(0.02), 0.0);
        assertEquals(0.0, out.last(), 0.0);
    }

    @Test
    public void zeroWhenHomedButNoTarget() {
        TurretLoop loop = newLoop();
        assertTrue(loop.home(0));
        loop.setLimits(-90, 90);
        assertEquals(0.0, loop.update(0.02), 0.0);
    }

    @Test
    public void powerSentWhenHomedWithLimitsAndTarget() {
        TurretLoop loop = newLoop();
        src.raw = 100;
        assertTrue(loop.home(0));
        loop.setLimits(-90, 90);
        loop.setTargetDeg(30);
        double p = loop.update(0.02);
        assertEquals(0.3, p, EPS);          // kP 0.01 * error 30
        assertEquals(0.3, out.last(), EPS);
        assertEquals(0.3, loop.getLastPower(), EPS);
    }

    @Test
    public void updateAdvancesTracker() {
        TurretLoop loop = newLoop();
        src.raw = 100;
        loop.home(0);
        src.raw = 110;
        loop.update(0.02);
        assertEquals(10.0 / R, loop.getAngleDeg(), EPS);
    }

    @Test
    public void stopSendsZero() {
        TurretLoop loop = newLoop();
        src.raw = 100;
        loop.home(0);
        loop.setLimits(-90, 90);
        loop.setTargetDeg(30);
        loop.update(0.02);
        loop.stop();
        assertEquals(0.0, out.last(), 0.0);
        assertEquals(0.0, loop.getLastPower(), 0.0);
    }

    @Test
    public void homeWithNaNReadingFails() {
        TurretLoop loop = newLoop();
        src.raw = Double.NaN;
        assertFalse(loop.home(0));
        assertFalse(loop.isHomed());
        assertTrue(Double.isNaN(loop.getAngleDeg()));
    }

    @Test
    public void homeSetsAngle() {
        TurretLoop loop = newLoop();
        src.raw = 200;
        assertTrue(loop.home(25));
        assertTrue(loop.isHomed());
        assertEquals(25.0, loop.getAngleDeg(), EPS);
    }

    @Test
    public void snapshotAndRestorePassThrough() {
        TurretLoop a = newLoop();
        src.raw = 100;
        a.home(15);
        TurretEncoderTracker.Snapshot s = a.snapshot();
        assertTrue(s.isPresent());

        TurretLoop b = newLoop();
        src.raw = 102; // moved 2 encoder deg
        assertTrue(b.restore(s, 5));
        assertEquals(15.0 + 2.0 / R, b.getAngleDeg(), EPS);
    }

    @Test
    public void restoreBeyondToleranceFails() {
        TurretLoop a = newLoop();
        src.raw = 100;
        a.home(15);
        TurretEncoderTracker.Snapshot s = a.snapshot();

        TurretLoop b = newLoop();
        src.raw = 150;
        assertFalse(b.restore(s, 5));
        assertFalse(b.isHomed());
    }

    // Tracking from the 270 = forward home, with the real selector

    private static double trackPower(TurretLoop loop, double minDeg, double maxDeg) {
        HiveTargets hive = new HiveTargets(0, 0);
        hive.setTarget(Aliance.BLUE, 0, 72, 100); // robot left
        loop.setLimits(minDeg, maxDeg);
        loop.setTargetDeg(TurretTargetSelector.select(72, 72, 0, Aliance.BLUE, hive, 0, 0,
                minDeg, maxDeg, loop.getAngleDeg(), loop.isHomed()).targetDeg);
        return loop.update(0.02);
    }

    @Test
    public void tracksOnlyWhenHomedWithBothLimits() {
        TurretLoop loop = newLoop();
        assertEquals(0.0, trackPower(loop, 90, 450), 0.0); // not homed
        assertTrue(loop.home(TurretEncoderTracker.HOME_ANGLE_DEG));
        assertEquals(0.0, trackPower(loop, Double.NaN, 450), 0.0);
        assertEquals(0.0, trackPower(loop, 90, Double.NaN), 0.0);
        assertEquals(0.9, trackPower(loop, 90, 450), EPS); // kP 0.01 * (360 - 270)
    }

    // observe(): track only, never control or output

    @Test
    public void observeNeverCallsOutput() {
        TurretLoop loop = newLoop();
        src.raw = 100;
        assertTrue(loop.home(0));
        loop.setLimits(-90, 90);
        loop.setTargetDeg(45);
        for (int i = 0; i < 200; i++) {
            src.raw = (100 + i * 13) % 360; // encoder moving
            loop.observe();
        }
        assertTrue(out.sent.isEmpty());
        assertEquals(0.0, loop.getLastPower(), 0.0);
    }

    @Test
    public void observeUnwrapsAcrossCalls() {
        TurretLoop loop = newLoop();
        src.raw = 350;
        assertTrue(loop.home(0));
        double[] raws = { 10, 30, 60, 90 }; // crosses 360 -> 0
        for (double r : raws) {
            src.raw = r;
            loop.observe();
        }
        assertEquals(100.0 / R, loop.getAngleDeg(), EPS); // 350 -> 450 = +100 encoder deg
    }

    @Test
    public void observeUnwrapsOverManyEncoderTurns() {
        TurretLoop loop = newLoop();
        src.raw = 0;
        assertTrue(loop.home(0));
        for (int i = 1; i <= 20; i++) {
            src.raw = (i * 100) % 360;
            loop.observe();
        }
        assertEquals(320.0, loop.getAngleDeg(), EPS); // 2000 encoder deg / 6.25
    }

    @Test
    public void observeThenUpdateContinuesWithoutJump() {
        TurretLoop loop = newLoop();
        src.raw = 0;
        assertTrue(loop.home(0));
        for (int i = 1; i <= 5; i++) {
            src.raw = i * 100 % 360;
            loop.observe();
        }
        src.raw = 600 % 360; // one more 100 deg step, now through update()
        loop.update(0.02);
        assertEquals(600.0 / R, loop.getAngleDeg(), EPS);
    }

    @Test
    public void observeBeforeHomingDoesNotHome() {
        TurretLoop loop = newLoop();
        for (int i = 0; i < 50; i++) {
            src.raw = (i * 11) % 360;
            loop.observe();
            assertFalse(loop.isHomed());
            assertTrue(Double.isNaN(loop.getAngleDeg()));
        }
        src.raw = 200;
        assertTrue(loop.home(0));
        src.raw = 250;
        loop.observe();
        assertEquals(50.0 / R, loop.getAngleDeg(), EPS);
        assertTrue(out.sent.isEmpty());
    }

    @Test
    public void observeWithNaNReadingDoesNotThrow() {
        TurretLoop loop = newLoop();
        src.raw = 100;
        assertTrue(loop.home(15));
        src.raw = Double.NaN;
        loop.observe();
        assertEquals(15.0, loop.getAngleDeg(), EPS);
        assertTrue(out.sent.isEmpty());
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullArgumentThrows() {
        new TurretLoop(null, new TurretEncoderTracker(R, 1), new TurretController(0, 0, 0), p -> { });
    }
}
