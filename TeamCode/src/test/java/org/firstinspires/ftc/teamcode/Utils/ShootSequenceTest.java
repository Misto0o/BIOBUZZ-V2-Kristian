package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Utils.Automation.RobotMode;
import org.firstinspires.ftc.teamcode.Utils.Automation.ShootSequence;
import org.firstinspires.ftc.teamcode.Utils.Automation.ShootSequence.State;
import org.firstinspires.ftc.teamcode.teleop.V2TeleOp;
import org.junit.Test;

/**
 * Automation.ShootSequence: the Triangle / Circle / Square states. The first part was moved, unchanged, from
 * the deleted FullRobotTestSourceTest; the last part covers what V2TeleOp added (real flywheel READY, the
 * shoot-mode toggle, the kill flag, the controller emptying the magazine).
 */
public class ShootSequenceTest {

    // ── PURE unit tests of the button state machine (ShootSequence) ──

    private static final double REV = V2TeleOp.FAKE_REV_SECONDS;

    private static ShootSequence logic() {
        return new ShootSequence(REV);
    }

    // update(now, trianglePress, circlePress, squarePress, squareHeld)
    private static State none(ShootSequence l, double t) { return l.update(t, false, false, false, false); }
    private static State triangle(ShootSequence l, double t) { return l.update(t, true, false, false, false); }
    private static State circle(ShootSequence l, double t) { return l.update(t, false, true, false, false); }
    private static State squarePress(ShootSequence l, double t) { return l.update(t, false, false, true, true); }
    private static State squareHold(ShootSequence l, double t) { return l.update(t, false, false, false, true); }

    /** A logic in READY: Square at t=0, rev done at t=REV. */
    private static ShootSequence ready() {
        ShootSequence l = logic();
        squarePress(l, 0.0);
        assertEquals(State.READY, none(l, REV));
        return l;
    }

    @Test
    public void startsIdleAndNothingChangesWithoutButtons() {
        ShootSequence l = logic();
        assertEquals(State.IDLE, l.getState());
        assertEquals(State.IDLE, none(l, 10.0));
        assertFalse(l.isShootMode());
        assertFalse(l.isRevDone());
    }

    @Test
    public void idleToIntakeAndIntakeIsLatched() {
        ShootSequence l = logic();
        assertEquals(State.INTAKE, triangle(l, 0.0));
        assertEquals("stays on after release", State.INTAKE, none(l, 5.0));
        assertEquals(State.INTAKE, triangle(l, 6.0));
        assertFalse(l.isShootMode());
    }

    @Test
    public void intakeToRevvingOnSquareThenReadyAfterTheTimer() {
        ShootSequence l = logic();
        triangle(l, 0.0);
        assertEquals(State.REVVING, squarePress(l, 1.0));
        assertTrue(l.isShootMode());
        assertFalse("not ready while revving", l.isRevDone());
        assertEquals(REV, l.revRemainingSec(1.0), 1e-9);
        assertEquals(State.REVVING, none(l, 1.0 + REV - 0.01));
        assertEquals(0.01, l.revRemainingSec(1.0 + REV - 0.01), 1e-9);
        assertEquals(State.READY, none(l, 1.0 + REV));
        assertTrue(l.isRevDone());
        assertTrue(Double.isNaN(l.revRemainingSec(1.0 + REV)));
    }

    @Test
    public void idleToRevvingOnSquare() {
        ShootSequence l = logic();
        assertEquals(State.REVVING, squarePress(l, 0.0));
    }

    @Test
    public void squareIgnoredWhileRevving() {
        ShootSequence l = logic();
        squarePress(l, 0.0);
        none(l, 0.5);
        assertEquals("a new press does not restart or skip the timer", State.REVVING, squarePress(l, 1.0));
        assertEquals("timer still counts from the first press", State.READY, none(l, REV));
    }

    @Test
    public void squareHeldSinceRevvingDoesNotFire() {
        ShootSequence l = logic();
        squarePress(l, 0.0);
        assertEquals(State.REVVING, squareHold(l, 1.0));
        assertEquals("held through the timer = READY, not FIRING", State.READY, squareHold(l, REV));
        assertEquals(State.READY, squareHold(l, REV + 1.0));
        none(l, REV + 1.1);
        assertEquals("a new press fires", State.FIRING, squarePress(l, REV + 1.2));
    }

    @Test
    public void readyToFiringWhileHeldAndBackToReadyOnRelease() {
        ShootSequence l = ready();
        assertEquals(State.FIRING, squarePress(l, 3.0));
        assertTrue(l.isRevDone());
        assertEquals(State.FIRING, squareHold(l, 3.5));
        assertEquals(State.FIRING, squareHold(l, 9.0));
        assertEquals("release = READY, shoot mode stays on", State.READY, none(l, 9.1));
        assertTrue(l.isShootMode());
        assertEquals("fire again", State.FIRING, squarePress(l, 9.5));
    }

    @Test
    public void circleFromEveryStateGoesIdle() {
        ShootSequence l = logic();
        assertEquals("IDLE", State.IDLE, circle(l, 0.0));
        triangle(l, 0.0);
        assertEquals("INTAKE", State.IDLE, circle(l, 0.1));
        squarePress(l, 1.0);
        assertEquals("REVVING", State.IDLE, circle(l, 1.5));
        l = ready();
        assertEquals("READY", State.IDLE, circle(l, 5.0));
        l = ready();
        squarePress(l, 5.0);
        assertEquals(State.FIRING, l.getState());
        assertEquals("FIRING (Square still held)", State.IDLE, l.update(5.1, false, true, false, true));
        assertFalse(l.isShootMode());
        assertFalse(l.isRevDone());
        assertEquals("stays IDLE with Square still held", State.IDLE, squareHold(l, 6.0));
    }

    @Test
    public void circleCancelsTheFakeRev() {
        ShootSequence l = logic();
        squarePress(l, 0.0);
        circle(l, 1.0);
        assertEquals("a new Square starts a full new rev", State.REVVING, squarePress(l, 1.5));
        assertEquals(State.REVVING, none(l, REV + 0.1));
        assertEquals(State.READY, none(l, 1.5 + REV));
    }

    @Test
    public void circleWinsOverTriangleAndSquareInTheSameLoop() {
        ShootSequence l = logic();
        triangle(l, 0.0);
        assertEquals(State.IDLE, l.update(1.0, true, true, true, true));
    }

    @Test
    public void triangleFromShootStatesGoesToIntake() {
        ShootSequence l = logic();
        squarePress(l, 0.0);
        assertEquals("REVVING", State.INTAKE, triangle(l, 0.5));
        assertFalse(l.isShootMode());
        l = ready();
        assertEquals("READY", State.INTAKE, triangle(l, 5.0));
        l = ready();
        squarePress(l, 5.0);
        assertEquals("FIRING", State.INTAKE, l.update(5.1, true, false, false, true));
        assertFalse(l.isRevDone());
    }

    @Test
    public void invalidRevTimeNeverGetsReady() {
        for (double bad : new double[]{Double.NaN, Double.POSITIVE_INFINITY, -1.0}) {
            ShootSequence l = new ShootSequence(bad);
            assertFalse(l.validRev());
            squarePress(l, 0.0);
            assertEquals("rev " + bad, State.REVVING, none(l, 1e6));
            assertTrue(Double.isNaN(l.revRemainingSec(1.0)));
        }
        ShootSequence l = logic();
        squarePress(l, Double.NaN);
        assertEquals("unusable time = never READY", State.REVVING, none(l, 100.0));
    }

    // ── Added with V2TeleOp ──

    @Test
    public void realFlywheelReadyReplacesTheFakeTimer() {
        ShootSequence l = logic();
        l.update(0.0, false, false, true, true, false);
        assertEquals("time alone is not enough", State.REVVING, l.update(100.0, false, false, false, false, false));
        assertEquals(State.READY, l.update(100.1, false, false, false, false, true));
        assertEquals(State.FIRING, l.update(100.2, false, false, true, true, true));
    }

    @Test
    public void toggleGoesIntoShootModeAndOutToIdle() {
        ShootSequence l = logic();
        l.toggleShootMode(0.0);
        assertEquals(State.REVVING, l.getState());
        assertEquals(RobotMode.SHOOT, l.mode());
        assertEquals(State.READY, none(l, REV));
        l.toggleShootMode(5.0);
        assertEquals(State.IDLE, l.getState());
        assertEquals(RobotMode.INTAKE, l.mode());
        assertFalse(l.isKilled());
    }

    @Test
    public void killFlagIsSetOnlyByCircleAndClearedByStartingSomething() {
        ShootSequence l = logic();
        assertFalse("not killed at the start", l.isKilled());
        circle(l, 0.0);
        assertTrue(l.isKilled());
        none(l, 1.0);
        assertTrue("stays killed", l.isKilled());
        triangle(l, 2.0);
        assertFalse(l.isKilled());
        circle(l, 3.0);
        squarePress(l, 4.0);
        assertFalse(l.isKilled());
        circle(l, 5.0);
        l.toggleShootMode(6.0);
        assertFalse(l.isKilled());
    }

    @Test
    public void emptiedMagazineEndsShootModeOnly() {
        ShootSequence l = logic();
        triangle(l, 0.0);
        l.shootEnded();
        assertEquals("not in shoot mode: no change", State.INTAKE, l.getState());
        l = ready();
        l.shootEnded();
        assertEquals(State.IDLE, l.getState());
        assertFalse(l.isKilled());
    }
}
