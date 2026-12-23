package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretEncoderTracker;

public class TurretEncoderTrackerTest {

    private static final double EPS = 1e-9;
    private static final double R = TurretEncoderTracker.DEFAULT_RATIO;

    private static TurretEncoderTracker tracker() {
        return new TurretEncoderTracker(R, 1);
    }

    @Test
    public void defaults() {
        assertEquals(6.25, R, EPS);
        assertEquals(270.0, TurretEncoderTracker.HOME_ANGLE_DEG, EPS);
    }

    // ── Homing ──────────────────────────────────────────────────────────────

    @Test
    public void notHomedBeforeHoming() {
        TurretEncoderTracker t = tracker();
        assertFalse(t.isHomed());
        assertTrue(Double.isNaN(t.getTurretAngleDeg()));
        t.update(123);
        assertFalse(t.isHomed());
        assertTrue(Double.isNaN(t.getTurretAngleDeg()));
    }

    @Test(expected = IllegalStateException.class)
    public void homingBeforeAnyReadingThrows() {
        tracker().setHome(0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void homingToNaNThrows() {
        TurretEncoderTracker t = tracker();
        t.update(10);
        t.setHome(Double.NaN);
    }

    @Test
    public void homingSetsAngle() {
        TurretEncoderTracker t = tracker();
        t.update(123);
        t.setHome(TurretEncoderTracker.HOME_ANGLE_DEG);
        assertTrue(t.isHomed());
        assertEquals(270.0, t.getTurretAngleDeg(), EPS);

        t.setHome(45);
        assertEquals(45.0, t.getTurretAngleDeg(), EPS);
    }

    // ── Unwrapping ──────────────────────────────────────────────────────────

    @Test
    public void unwrapAcrossSeamForward() {
        TurretEncoderTracker t = tracker();
        t.update(350);
        t.setHome(0);
        t.update(10); // +20 encoder deg across 360->0
        assertEquals(20.0, t.getUnwrappedEncoderDeg(), EPS);
        assertEquals(20.0 / R, t.getTurretAngleDeg(), EPS);
    }

    @Test
    public void unwrapAcrossSeamBackward() {
        TurretEncoderTracker t = tracker();
        t.update(10);
        t.setHome(0);
        t.update(350); // -20 encoder deg across 0->360
        assertEquals(-20.0, t.getUnwrappedEncoderDeg(), EPS);
        assertEquals(-20.0 / R, t.getTurretAngleDeg(), EPS);
    }

    @Test
    public void fullRatioOneTurretTurn() {
        TurretEncoderTracker t = tracker();
        double raw = 0;
        t.update(raw);
        t.setHome(0);
        // 6.25 encoder turns = 2250 encoder deg, in 10 deg steps.
        for (int i = 0; i < 225; i++) {
            raw = (raw + 10) % 360;
            t.update(raw);
        }
        assertEquals(360.0, t.getTurretAngleDeg(), 1e-6);
    }

    @Test
    public void sameRawReadingRepeatsEvery57_6TurretDeg() {
        TurretEncoderTracker t = tracker();
        double raw = 100;
        t.update(raw);
        t.setHome(0);
        for (int i = 0; i < 36; i++) { // one full encoder turn
            raw = (raw + 10) % 360;
            t.update(raw);
        }
        assertEquals(100.0, raw, EPS);                    // raw reading is back where it started...
        assertEquals(57.6, t.getTurretAngleDeg(), 1e-6);  // ...but the turret moved 57.6 deg
    }

    @Test
    public void wrapsAreCountedBothWaysFromForward() {
        for (int dir : new int[]{1, -1}) {
            TurretEncoderTracker t = tracker();
            double raw = 123;
            t.update(raw);
            t.setHome(TurretEncoderTracker.HOME_ANGLE_DEG);
            // 112.5 turret deg = 703.125 encoder deg (almost 2 encoder turns), then back.
            for (int i = 0; i < 75; i++) t.update(raw += dir * 9.375);
            assertEquals(270.0 + dir * 112.5, t.getTurretAngleDeg(), 1e-6);
            for (int i = 0; i < 75; i++) t.update(raw -= dir * 9.375);
            assertEquals(270.0, t.getTurretAngleDeg(), 1e-6);
        }
    }

    @Test
    public void signFlipNegates() {
        TurretEncoderTracker t = new TurretEncoderTracker(R, -1);
        t.update(350);
        t.setHome(0);
        t.update(10);
        assertEquals(-20.0 / R, t.getTurretAngleDeg(), EPS);
    }

    @Test
    public void rawOutsideRangeIsWrapped() {
        TurretEncoderTracker t = tracker();
        t.update(350);
        t.setHome(0);
        t.update(370); // same as 10
        assertEquals(20.0 / R, t.getTurretAngleDeg(), EPS);
    }

    @Test
    public void nanReadingIgnored() {
        TurretEncoderTracker t = tracker();
        t.update(10);
        t.setHome(0);
        t.update(Double.NaN);
        assertFalse(t.lastReadingValid());
        assertEquals(0.0, t.getTurretAngleDeg(), EPS);
        t.update(20);
        assertTrue(t.lastReadingValid());
        assertEquals(10.0 / R, t.getTurretAngleDeg(), EPS);
    }

    @Test(expected = IllegalStateException.class)
    public void onlyNaNReadingsCannotHome() {
        TurretEncoderTracker t = tracker();
        t.update(Double.NaN);
        t.setHome(0);
    }

    // ── Snapshot / restore (AUTO -> TELEOP handoff) ─────────────────────────
    // Tolerances below are arbitrary TEST values, not tuned robot values.

    /** A tracker that has read startRaw and been homed at homeDeg. */
    private static TurretEncoderTracker homedAt(double startRaw, double homeDeg) {
        TurretEncoderTracker t = tracker();
        t.update(startRaw);
        t.setHome(homeDeg);
        return t;
    }

    @Test
    public void snapshotBeforeHomingIsNone() {
        TurretEncoderTracker t = tracker();
        t.update(100);
        TurretEncoderTracker.Snapshot s = t.snapshot();
        assertFalse(s.isPresent());
        assertTrue(s == TurretEncoderTracker.Snapshot.NONE);
    }

    @Test(expected = IllegalStateException.class)
    public void noneSnapshotGetterThrows() {
        TurretEncoderTracker.Snapshot.NONE.turretAngleDeg();
    }

    @Test
    public void snapshotHoldsAngleAndRaw() {
        TurretEncoderTracker t = homedAt(100, 0);
        t.update(190); // +90 encoder deg
        TurretEncoderTracker.Snapshot s = t.snapshot();
        assertTrue(s.isPresent());
        assertEquals(90.0 / R, s.turretAngleDeg(), EPS);
        assertEquals(190.0, s.rawDeg(), EPS);
    }

    @Test
    public void restoreSucceedsWhenUnchanged() {
        TurretEncoderTracker.Snapshot s = homedAt(100, 30).snapshot();
        TurretEncoderTracker fresh = tracker();
        assertTrue(fresh.restoreFrom(s, 100, 5));
        assertTrue(fresh.isHomed());
        assertEquals(30.0, fresh.getTurretAngleDeg(), EPS);
        // Tracking continues normally afterwards.
        fresh.update(110);
        assertEquals(30.0 + 10.0 / R, fresh.getTurretAngleDeg(), EPS);
    }

    @Test
    public void restoreAppliesSmallChange() {
        TurretEncoderTracker.Snapshot s = homedAt(100, 0).snapshot();
        TurretEncoderTracker fresh = tracker();
        assertTrue(fresh.restoreFrom(s, 103, 5));
        assertEquals(3.0 / R, fresh.getTurretAngleDeg(), EPS); // 0.48 deg
    }

    @Test
    public void restoreFailsWhenMovedBeyondTolerance() {
        TurretEncoderTracker.Snapshot s = homedAt(100, 0).snapshot();
        TurretEncoderTracker fresh = tracker();
        assertFalse(fresh.restoreFrom(s, 120, 5));
        assertFalse(fresh.isHomed());
        assertTrue(Double.isNaN(fresh.getTurretAngleDeg()));
    }

    @Test
    public void restoreFailsWithNoSnapshot() {
        TurretEncoderTracker fresh = tracker();
        assertFalse(fresh.restoreFrom(TurretEncoderTracker.Snapshot.NONE, 100, 5));
        assertFalse(fresh.restoreFrom(null, 100, 5));
        assertFalse(fresh.isHomed());
    }

    @Test
    public void restoreAcrossSeam() {
        TurretEncoderTracker.Snapshot s = homedAt(358, 0).snapshot();
        TurretEncoderTracker fresh = tracker();
        assertTrue(fresh.restoreFrom(s, 2, 5));
        assertEquals(4.0 / R, fresh.getTurretAngleDeg(), EPS);

        TurretEncoderTracker.Snapshot s2 = homedAt(2, 0).snapshot();
        TurretEncoderTracker fresh2 = tracker();
        assertTrue(fresh2.restoreFrom(s2, 358, 5));
        assertEquals(-4.0 / R, fresh2.getTurretAngleDeg(), EPS);
    }

    @Test
    public void neverRestoresWithNaN() {
        TurretEncoderTracker.Snapshot s = homedAt(100, 0).snapshot();
        TurretEncoderTracker fresh = tracker();
        assertFalse(fresh.restoreFrom(s, Double.NaN, 5));
        assertFalse(fresh.restoreFrom(s, 100, Double.NaN));
        assertFalse(fresh.restoreFrom(s, Double.POSITIVE_INFINITY, 5));
        assertFalse(fresh.isHomed());
    }

    @Test
    public void badToleranceRejected() {
        TurretEncoderTracker.Snapshot s = homedAt(100, 0).snapshot();
        TurretEncoderTracker fresh = tracker();
        assertFalse(fresh.restoreFrom(s, 100, -1));
        assertFalse(fresh.restoreFrom(s, 100, 180));
        assertFalse(fresh.isHomed());
    }

    @Test
    public void failedRestoreLeavesHomedTrackerUnchanged() {
        TurretEncoderTracker t = homedAt(100, 20);
        TurretEncoderTracker.Snapshot other = homedAt(300, 0).snapshot();
        assertFalse(t.restoreFrom(other, 100, 5)); // 100 vs 300: too far
        assertTrue(t.isHomed());
        assertEquals(20.0, t.getTurretAngleDeg(), EPS);
    }

    @Test
    public void limitationWholeEncoderTurnIsUndetectable() {
        // Documents a known limitation, not desired behavior: the turret moved one full
        // encoder turn (57.6 turret deg), the raw reading is identical, so restore
        // succeeds with an angle that is 57.6 deg wrong.
        TurretEncoderTracker.Snapshot s = homedAt(100, 0).snapshot();
        TurretEncoderTracker fresh = tracker();
        assertTrue(fresh.restoreFrom(s, 100, 5));
        assertEquals(0.0, fresh.getTurretAngleDeg(), EPS); // true angle would be 57.6
    }

    // ── Validation ──────────────────────────────────────────────────────────

    @Test(expected = IllegalArgumentException.class)
    public void zeroRatioThrows() {
        new TurretEncoderTracker(0, 1);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanRatioThrows() {
        new TurretEncoderTracker(Double.NaN, 1);
    }

    @Test(expected = IllegalArgumentException.class)
    public void badSignThrows() {
        new TurretEncoderTracker(R, 0);
    }
}
