package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.DirectionStatus;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.DirectionTest;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.LimitGuard;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.Result;
import org.junit.Test;

// Limits, powers and times below are arbitrary TEST values, not measured robot values.
public class TurretDirectionTestTest {

    private static final double EPS = 1e-9;
    private static final double NAN = Double.NaN;
    private static final LimitGuard G = LimitGuard.of(-80, 100, 5);   // safe -75..95

    private static DirectionTest started(double angle) {
        DirectionTest t = new DirectionTest();
        assertEquals(Result.RUNNING, t.start(angle, G, 0.1, 1.0, 10, 2));
        return t;
    }

    // ── DirectionTest ───────────────────────────────────────────────────────

    @Test
    public void invalidSettingsDoNotStart() {
        DirectionTest t = new DirectionTest();
        assertEquals(Result.INVALID_SETTINGS, t.start(0, LimitGuard.UNSET, 0.1, 1, 10, 2));
        assertEquals(Result.INVALID_SETTINGS, t.start(0, null, 0.1, 1, 10, 2));
        assertEquals(Result.INVALID_SETTINGS, t.start(0, G, NAN, 1, 10, 2));
        assertEquals(Result.INVALID_SETTINGS, t.start(0, G, 0, 1, 10, 2));
        assertEquals(Result.INVALID_SETTINGS, t.start(0, G, 1.5, 1, 10, 2));
        assertEquals(Result.INVALID_SETTINGS, t.start(0, G, 0.1, NAN, 10, 2));
        assertEquals(Result.INVALID_SETTINGS, t.start(0, G, 0.1, 1, NAN, 2));
        assertEquals(Result.INVALID_SETTINGS, t.start(0, G, 0.1, 1, 10, NAN));
        assertEquals(Result.INVALID_SETTINGS, t.start(0, G, 0.1, 1, 10, 10)); // min move >= max travel
        assertEquals(0.0, t.update(0, 0.02), EPS);
    }

    @Test
    public void doesNotStartNotHomedOrInsideMargin() {
        DirectionTest t = new DirectionTest();
        assertEquals(Result.ABORTED_ANGLE_LOST, t.start(NAN, G, 0.1, 1, 10, 2));
        assertEquals(Result.ABORTED_NEAR_LIMIT, t.start(96, G, 0.1, 1, 10, 2));
        assertEquals(Result.ABORTED_NEAR_LIMIT, t.start(-76, G, 0.1, 1, 10, 2));
        assertFalse(t.isRunning());
    }

    @Test
    public void sendsPowerWhileRunning() {
        DirectionTest t = started(0);
        assertEquals(0.1, t.update(0, 0.02), EPS);
        assertEquals(0.1, t.update(1, 0.02), EPS);
        assertTrue(t.isRunning());
    }

    @Test
    public void increasedOnTravel() {
        DirectionTest t = started(0);
        t.update(5, 0.02);
        assertEquals(0.0, t.update(10, 0.02), EPS);
        assertEquals(Result.INCREASED, t.getResult());
        assertEquals(10, t.getMovedDeg(), EPS);
    }

    @Test
    public void decreasedOnTravel() {
        DirectionTest t = started(0);
        assertEquals(0.0, t.update(-10, 0.02), EPS);
        assertEquals(Result.DECREASED, t.getResult());
    }

    @Test
    public void noMovementOnTimeout() {
        DirectionTest t = started(0);
        for (int i = 0; i < 3; i++) assertEquals(0.1, t.update(0.5, 0.25), EPS);
        assertEquals(0.0, t.update(0.5, 0.25), EPS);   // 4 * 0.25 = 1.0 s (exact in binary)
        assertEquals(Result.NO_MOVEMENT, t.getResult());
    }

    @Test
    public void timeoutWithSmallMoveClassifies() {
        DirectionTest t = started(0);
        t.update(3, 0.6);
        t.update(3, 0.6);
        assertEquals(Result.INCREASED, t.getResult());
    }

    @Test
    public void abortsNearUpperLimitWhicheverWayItMoved() {
        // Starts close to the max side; moving + reaches the margin before maxTravel.
        DirectionTest t = started(90);
        assertEquals(0.0, t.update(95.5, 0.02), EPS);
        assertEquals(Result.ABORTED_NEAR_LIMIT, t.getResult());
    }

    @Test
    public void abortsNearLowerLimitEvenWhenPowerShouldIncrease() {
        // Positive power but the turret goes DOWN (wrong sign): still stops at the lower margin.
        DirectionTest t = started(-70);
        assertEquals(0.0, t.update(-75.5, 0.02), EPS);
        assertEquals(Result.ABORTED_NEAR_LIMIT, t.getResult());
    }

    @Test
    public void abortsOnAngleLost() {
        DirectionTest t = started(0);
        assertEquals(0.0, t.update(NAN, 0.02), EPS);
        assertEquals(Result.ABORTED_ANGLE_LOST, t.getResult());
    }

    @Test
    public void userAbort() {
        DirectionTest t = started(0);
        t.abort();
        assertEquals(Result.ABORTED_BY_USER, t.getResult());
        assertEquals(0.0, t.update(1, 0.02), EPS);
        DirectionTest idle = new DirectionTest();
        idle.abort();
        assertEquals(Result.NOT_RUN, idle.getResult());
    }

    @Test
    public void classify() {
        assertEquals(Result.INCREASED, DirectionTest.classify(2, 2));
        assertEquals(Result.DECREASED, DirectionTest.classify(-2, 2));
        assertEquals(Result.NO_MOVEMENT, DirectionTest.classify(1.9, 2));
        assertEquals(Result.NO_MOVEMENT, DirectionTest.classify(NAN, 2));
        assertTrue(Result.INCREASED.isMeasurement());
        assertFalse(Result.ABORTED_NEAR_LIMIT.isMeasurement());
    }

    // ── DirectionStatus ─────────────────────────────────────────────────────

    @Test
    public void passOnlyAfterAllThreeIncreased() {
        DirectionStatus s = new DirectionStatus(3);
        assertFalse(s.allPassed());
        assertFalse(s.canTestServo());
        assertFalse(s.recordServo(0, Result.INCREASED));
        s.recordAll(Result.INCREASED);
        assertTrue(s.allPassed());
        assertTrue(s.canTestServo());
    }

    @Test
    public void abortsDoNotChangeStatus() {
        DirectionStatus s = new DirectionStatus(3);
        s.recordAll(Result.INCREASED);
        s.recordAll(Result.ABORTED_NEAR_LIMIT);
        s.recordAll(Result.ABORTED_BY_USER);
        assertTrue(s.allPassed());
        assertFalse(s.recordServo(0, Result.ABORTED_BY_USER));
    }

    @Test
    public void servoDecreasedClearsPassUntilRerun() {
        DirectionStatus s = new DirectionStatus(3);
        s.recordAll(Result.INCREASED);
        assertTrue(s.recordServo(1, Result.DECREASED));
        assertFalse(s.allPassed());
        assertTrue(s.canTestServo());               // others can still be tested
        assertTrue(s.recordServo(0, Result.NO_MOVEMENT));
        assertFalse(s.allPassed());
        s.recordAll(Result.INCREASED);              // re-run clears per-servo results
        assertTrue(s.allPassed());
        assertEquals(Result.NOT_RUN, s.getServo(1));
    }

    @Test
    public void allThreeFailClearsPass() {
        DirectionStatus s = new DirectionStatus(3);
        s.recordAll(Result.INCREASED);
        s.recordAll(Result.NO_MOVEMENT);
        assertFalse(s.allPassed());
        assertFalse(s.canTestServo());
    }

    @Test
    public void clearResetsEverything() {
        DirectionStatus s = new DirectionStatus(3);
        s.recordAll(Result.INCREASED);
        s.recordServo(2, Result.INCREASED);
        s.clear();
        assertFalse(s.allPassed());
        assertEquals(Result.NOT_RUN, s.getAll());
        assertEquals(Result.NOT_RUN, s.getServo(2));
    }

    @Test
    public void recordServoRejectsBadIndex() {
        DirectionStatus s = new DirectionStatus(3);
        s.recordAll(Result.INCREASED);
        assertFalse(s.recordServo(-1, Result.INCREASED));
        assertFalse(s.recordServo(3, Result.INCREASED));
    }

    @Test
    public void suggestedDirections() {
        boolean[] cur = { true, true, false };
        DirectionStatus s = new DirectionStatus(3);
        assertArrayEquals(cur, s.suggestedForward(cur));
        s.recordAll(Result.DECREASED);
        assertArrayEquals(new boolean[] { false, false, true }, s.suggestedForward(cur));
        s.recordAll(Result.INCREASED);
        s.recordServo(1, Result.DECREASED);
        s.recordServo(2, Result.NO_MOVEMENT);
        assertArrayEquals(new boolean[] { true, false, false }, s.suggestedForward(cur));
        assertArrayEquals(new boolean[] { true, true, false }, cur);   // input unchanged
    }

    @Test(expected = IllegalArgumentException.class)
    public void suggestedNeedsOnePerServo() {
        new DirectionStatus(3).suggestedForward(new boolean[2]);
    }

    @Test(expected = IllegalArgumentException.class)
    public void needsAtLeastOneServo() {
        new DirectionStatus(0);
    }

    /** Turret 3 -> 2 servos: DirectionStatus follows the servo count (two Axons on one gear may need opposite directions). */
    @Test
    public void twoServoStatusSuggestsFlippingOnlyTheFightingServo() {
        DirectionStatus s = new DirectionStatus(2);
        assertEquals(2, s.servoCount());
        s.recordAll(Result.INCREASED);
        assertTrue(s.recordServo(0, Result.INCREASED));
        assertTrue(s.recordServo(1, Result.DECREASED));
        assertFalse(s.recordServo(2, Result.INCREASED)); // no third servo
        assertFalse(s.allPassed());
        assertArrayEquals(new boolean[]{true, false}, s.suggestedForward(new boolean[]{true, true}));
        assertEquals("FLIP SERVO_DIRECTIONS[1] (it fights the others)", s.adviceServo(1));
    }

    @Test(expected = IllegalArgumentException.class)
    public void twoServoStatusRejectsThreeDirections() {
        new DirectionStatus(2).suggestedForward(new boolean[]{true, true, true});
    }
}
