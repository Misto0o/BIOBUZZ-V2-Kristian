package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.CoastTimer;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.DriveCheck;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.DriveCheck.Composite;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.DriveCheck.CompositeResult;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.DriveCheck.Verdict;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.Kind;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.PairResult;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.PushTest;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.Tally;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.Trend;
import org.junit.Test;

// Thresholds and readings below are arbitrary TEST values, not measured robot values.
public class BringUpLogicTest {

    private static final double EPS = 1e-9;
    private static final double NAN = Double.NaN;

    // ── buttons ─────────────────────────────────────────────────────────────

    @Test
    public void singlePressed() {
        assertEquals(-1, BringUpLogic.singlePressed(false, false, false));
        assertEquals(1, BringUpLogic.singlePressed(false, true, false));
        assertEquals(-1, BringUpLogic.singlePressed(true, true, false));   // two held = none
        assertTrue(BringUpLogic.anyPressed(false, true));
        assertFalse(BringUpLogic.anyPressed(false, false));
    }

    // ── DriveCheck ──────────────────────────────────────────────────────────

    @Test
    public void forwardSignsMatchDriveFormula() {
        // Drivetrain.drive(y=1, x=0, rx=0): fl = x+y+rx, bl = x-y-rx, fr = x-y+rx, br = x+y-rx
        assertEquals(1, DriveCheck.FORWARD_SIGNS[0]);
        assertEquals(-1, DriveCheck.FORWARD_SIGNS[1]);
        assertEquals(-1, DriveCheck.FORWARD_SIGNS[2]);
        assertEquals(1, DriveCheck.FORWARD_SIGNS[3]);
    }

    // BringUpLogic cleanup: DriveCheck.flipLine (old "setDirection(DcMotor.Direction.X)" advice) was
    // removed; nothing printed it. The flip advice is built only by tuning/V2DriveTest and is checked by
    // HardwareNamesSyncTest.driveTestAdvicePrintsConstantLine. indexOf is still used by V2DriveTest.
    @Test
    public void indexOfDriveMotor() {
        assertEquals(0, DriveCheck.indexOf("fl"));
        assertEquals(3, DriveCheck.indexOf("br"));
        assertEquals(-1, DriveCheck.indexOf("xx"));
    }

    @Test
    public void resultsByName() {
        DriveCheck.Results r = new DriveCheck.Results();
        assertEquals(Verdict.NOT_RUN, r.getMotor("fl"));
        r.recordMotor("fr", Verdict.BACKWARD);
        assertEquals(Verdict.BACKWARD, r.getMotor("fr"));
        assertEquals("BACKWARD", r.motorAdvice("fr", "FORWARD"));  // flip text lives in V2DriveTest only
        assertEquals("not run", r.motorAdvice("fl", "FORWARD"));
        r.recordMotor("fl", Verdict.FORWARD);
        assertEquals("OK (rolls the robot forward)", r.motorAdvice("fl", "FORWARD"));
    }

    @Test(expected = IllegalArgumentException.class)
    public void unknownMotorRejected() {
        new DriveCheck.Results().recordMotor("xx", Verdict.FORWARD);
    }

    @Test
    public void compositeAdvice() {
        DriveCheck.Results r = new DriveCheck.Results();
        assertEquals("not run", r.compositeAdvice(Composite.FORWARD));
        r.recordComposite(Composite.FORWARD, CompositeResult.FAIL);
        assertTrue(r.compositeAdvice(Composite.FORWARD).contains("SINGLE"));     // singles not all OK yet
        for (String n : BringUpLogic.ProtectedNames.DRIVE) r.recordMotor(n, Verdict.FORWARD);
        assertTrue(r.allMotorsForward());
        assertTrue(r.compositeAdvice(Composite.FORWARD).contains("signs inside Drivetrain.drive()"));
        r.recordComposite(Composite.TURN_CW, CompositeResult.PASS);
        assertEquals("PASS", r.compositeAdvice(Composite.TURN_CW));
    }

    // ── PushTest ────────────────────────────────────────────────────────────

    @Test
    public void trend() {
        assertEquals(Trend.UNSET, BringUpLogic.trend(5, NAN));
        assertEquals(Trend.RISING, BringUpLogic.trend(2, 2));
        assertEquals(Trend.FALLING, BringUpLogic.trend(-3, 2));
        assertEquals(Trend.TOO_SMALL, BringUpLogic.trend(1, 2));
        assertEquals(Trend.UNSET, BringUpLogic.trend(NAN, 2));
    }

    @Test
    public void angleDiff() {
        assertEquals(20, BringUpLogic.angleDiffDeg(10, -10), EPS);
        assertEquals(20, BringUpLogic.angleDiffDeg(-170, 170), EPS);
        assertEquals(-20, BringUpLogic.angleDiffDeg(170, -170), EPS);
        assertEquals(180, BringUpLogic.angleDiffDeg(180, 0), EPS);
    }

    @Test
    public void pushForward() {
        PushTest t = new PushTest();
        assertEquals(Trend.UNSET, t.verdict(1, 5));
        t.begin(PushTest.Kind.PUSH_FORWARD, 10, 20, 0);
        t.update(13, 20.2, 0);
        assertEquals(3, t.getDx(), EPS);
        assertEquals(Trend.RISING, t.verdict(1, 5));
        assertEquals("OK", t.advice(1, 5));
        t.update(7, 20, 0);
        assertEquals(Trend.FALLING, t.verdict(1, 5));
        assertTrue(t.advice(1, 5).contains("X (first) argument"));
    }

    @Test
    public void pushLeftFalling() {
        PushTest t = new PushTest();
        t.begin(PushTest.Kind.PUSH_LEFT, 0, 0, 0);
        t.update(0, -4, 0);
        assertEquals(Trend.FALLING, t.verdict(1, 5));
        assertTrue(t.advice(1, 5).contains("Y (second) argument"));
    }

    @Test
    public void swappedAxes() {
        PushTest t = new PushTest();
        t.begin(PushTest.Kind.PUSH_FORWARD, 0, 0, 0);
        t.update(0.2, 5, 0);
        assertTrue(t.axesLookSwapped(1));
        assertTrue(t.advice(1, 5).contains("swapped"));
        assertFalse(t.axesLookSwapped(NAN));
    }

    @Test
    public void rotateAcrossWrap() {
        PushTest t = new PushTest();
        t.begin(PushTest.Kind.ROTATE_CCW, 0, 0, 170);
        t.update(0, 0, 179);
        t.update(0, 0, -175);   // crossed 180: +6
        t.update(0, 0, -100);   // +75
        assertEquals(90, t.getDHeading(), EPS);
        assertEquals(Trend.RISING, t.verdict(1, 5));
        PushTest u = new PushTest();
        u.begin(PushTest.Kind.ROTATE_CCW, 0, 0, 0);
        u.update(0, 0, -30);
        assertTrue(u.advice(1, 5).contains("no fix in code"));
    }

    @Test
    public void unsetThresholdsGiveNoVerdict() {
        PushTest t = new PushTest();
        t.begin(PushTest.Kind.PUSH_FORWARD, 0, 0, 0);
        t.update(5, 0, 0);
        assertEquals(Trend.UNSET, t.verdict(NAN, NAN));
        assertTrue(t.advice(NAN, NAN).contains("MIN_MOVE_IN"));
    }

    // ── Flywheel ────────────────────────────────────────────────────────────

    @Test
    public void encoderPair() {
        assertEquals(PairResult.UNSET, BringUpLogic.encoderPair(100, 100, NAN));
        assertEquals(PairResult.NO_READING, BringUpLogic.encoderPair(NAN, 100, 50));
        assertEquals(PairResult.TOO_SLOW, BringUpLogic.encoderPair(100, 10, 50));
        assertEquals(PairResult.PASS, BringUpLogic.encoderPair(100, 120, 50));
        assertEquals(PairResult.BOTH_NEGATIVE, BringUpLogic.encoderPair(-100, -120, 50));
        assertEquals(PairResult.MOTOR1_NEGATIVE, BringUpLogic.encoderPair(-100, 120, 50));
        assertEquals(PairResult.MOTOR2_NEGATIVE, BringUpLogic.encoderPair(100, -120, 50));
        assertTrue(BringUpLogic.encoderPairAdvice(PairResult.MOTOR1_NEGATIVE).contains("MOTOR1_DIRECTION"));
        assertTrue(BringUpLogic.encoderPairAdvice(PairResult.BOTH_NEGATIVE).contains("BOTH"));
    }

    @Test
    public void speedCap() {
        assertTrue(BringUpLogic.speedAllowed(500, 1000));
        assertTrue(BringUpLogic.speedAllowed(-1000, 1000));
        assertFalse(BringUpLogic.speedAllowed(1001, 1000));
        assertFalse(BringUpLogic.speedAllowed(NAN, 1000));
        assertFalse(BringUpLogic.speedAllowed(0, NAN));
    }

    @Test
    public void coastTimer() {
        CoastTimer c = new CoastTimer();
        assertTrue(Double.isNaN(c.update(0.5, 2000, 100, 0.1)));   // powered
        assertEquals(0.0, c.update(0.0, 2000, 100, 0.1), EPS);     // just released
        assertEquals(0.25, c.update(0.0, 1500, 100, 0.25), EPS);
        assertEquals(0.5, c.update(0.0, 500, 100, 0.25), EPS);
        assertTrue(Double.isNaN(c.update(0.0, 50, 100, 0.25)));    // below threshold: stopped
        assertTrue(Double.isNaN(c.update(0.0, 2000, NAN, 0.25)));  // threshold unset
    }

    // ── Config tally ────────────────────────────────────────────────────────

    @Test
    public void tally() {
        Tally t = new Tally();
        for (int i = 0; i < 8; i++) t.add(Kind.MOTOR);
        for (int i = 0; i < 3; i++) t.add(Kind.CRSERVO);
        for (int i = 0; i < 4; i++) t.add(Kind.SERVO);
        for (int i = 0; i < 4; i++) t.add(Kind.COLOR_V3);
        t.add(Kind.PINPOINT);
        t.add(Kind.ANALOG);
        t.add(Kind.LIMELIGHT);
        assertEquals(8, t.motors());
        assertEquals(7, t.servos());
        assertEquals(5, t.i2c());
        assertEquals(1, t.analog());
        assertEquals(1, t.limelight());
        assertEquals(22, t.total());
        assertTrue(t.r503Ok());
        t.add(Kind.MOTOR);
        assertFalse(t.r503Ok());
    }

    @Test
    public void duplicatesAndFormatting() {
        assertNull(BringUpLogic.firstDuplicate("a", "b", "c"));
        assertEquals("b", BringUpLogic.firstDuplicate("a", "b", "b"));
        assertEquals("Double.NaN", BringUpLogic.num3(NAN));
        assertEquals("0.350", BringUpLogic.num3(0.35));
        assertEquals("REVERSE", BringUpLogic.flipDirection("FORWARD"));
        assertEquals("FORWARD", BringUpLogic.flipDirection("REVERSE"));
        assertEquals("?", BringUpLogic.flipDirection("?"));
    }
}
