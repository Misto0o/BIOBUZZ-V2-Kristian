package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Config;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Inputs;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Output;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Status;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic;

/**
 * Review Run 4, item 4: the ball count in SHOOT.
 * - Entry-sensor passes count in SHOOT too, with the same debounces (not while a reverse is held).
 * - A manual SHOOT -> INTAKE switch (and INTAKE -> SHOOT) keeps the count.
 * - Only the automatic EMPTIED switch and Triangle (resetCount) reset it.
 * Same TEST values as IntakeTransferControllerTest (threshold 2 in, debounces 0.05 s, loop 0.01 s).
 */
public class BallCountInShootTest {

    private static final double BALL = 1.0;
    private static final double NO_BALL = 6.0;
    private static final double DEB = 0.05;
    private static final double EMPTY_DEB = 0.3;
    private static final RobotMode I = RobotMode.INTAKE;
    private static final RobotMode S = RobotMode.SHOOT;

    private double t = 0;

    private static Config cfg() {
        Config c = new Config();
        c.sensor1ThresholdIn = 2.0;
        c.sensor2ThresholdIn = 2.0;
        c.presentDebounceSec = DEB;
        c.absentDebounceSec = DEB;
        c.emptyDebounceSec = EMPTY_DEB;
        return c;
    }

    private Inputs in(RobotMode m) {
        Inputs x = new Inputs();
        x.mode = m;
        x.sensor1DistIn = NO_BALL;
        x.sensor2DistIn = BALL; // a ball at the top: SHOOT never auto-empties unless a test says so
        x.gateConfigured = true;
        return x;
    }

    private Output step(IntakeTransferController c, Inputs x) {
        x.nowSec = t;
        Output o = c.update(x);
        t += 0.01;
        return o;
    }

    /** One full pass at the entry sensor (7 loops present, 7 absent) with the given inputs. */
    private Output pass(IntakeTransferController c, Inputs x) {
        Output o = null;
        x.sensor1DistIn = BALL;
        for (int k = 0; k < 7; k++) o = step(c, x);
        x.sensor1DistIn = NO_BALL;
        for (int k = 0; k < 7; k++) o = step(c, x);
        return o;
    }

    private IntakeTransferController withCount(int n) {
        IntakeTransferController c = new IntakeTransferController(cfg());
        for (int i = 0; i < n; i++) pass(c, in(I));
        assertEquals(n, c.getCount());
        return c;
    }

    // ── Counting in SHOOT ──

    @Test
    public void entryPassesCountInShoot() {
        IntakeTransferController c = withCount(1);
        Inputs x = in(S);
        x.manualIntake = true;
        assertEquals(2, pass(c, x).count);
        assertEquals(3, pass(c, x).count);
    }

    @Test
    public void entryPassesCountInShootWithoutManualIntakeToo() {
        // The count follows the sensor, not the button (a ball pushed in by the transfer flow counts).
        IntakeTransferController c = withCount(0);
        assertEquals(1, pass(c, in(S)).count);
    }

    @Test
    public void shootUsesTheSameDebounce() {
        IntakeTransferController c = withCount(1);
        Inputs x = in(S);
        x.sensor1DistIn = BALL;
        for (int k = 0; k < 4; k++) step(c, x); // 0.03 s < DEB: not counted
        x.sensor1DistIn = NO_BALL;
        for (int k = 0; k < 7; k++) step(c, x);
        assertEquals(1, c.getCount());
        // A ball held at the sensor counts once, not every loop.
        x.sensor1DistIn = BALL;
        for (int k = 0; k < 50; k++) step(c, x);
        assertEquals(2, c.getCount());
    }

    @Test
    public void shootCountIsCappedAtMaxBalls() {
        IntakeTransferController c = withCount(3);
        Inputs x = in(S);
        for (int b = 0; b < 3; b++) pass(c, x);
        assertEquals(IntakeLogic.BallPassCounter.MAX_BALLS, c.getCount());
    }

    @Test
    public void fireOverrideLoopsCountToo() {
        IntakeTransferController c = withCount(1);
        Inputs x = in(S);
        x.fireOverride = true;
        Output o = pass(c, x);
        assertEquals(Status.FIRE_OVERRIDE, o.status);
        assertEquals(2, o.count);
    }

    @Test
    public void transferReverseInShootDoesNotCountUp() {
        IntakeTransferController c = withCount(2);
        Inputs x = in(S);
        x.transferReverse = true;
        Output o = pass(c, x);
        assertEquals(Status.MANUAL_REVERSE, o.status);
        assertEquals(2, o.count);
    }

    @Test
    public void intakeReverseInShootStillCountsDown() {
        IntakeTransferController c = withCount(2);
        Inputs x = in(S);
        x.intakeReverse = true;
        assertEquals(1, pass(c, x).count); // the Run 3 rule (R5), unchanged
    }

    @Test
    public void unsetOrInvalidEntryReadingInShootNeverCounts() {
        IntakeTransferController c = withCount(1);
        Inputs x = in(S);
        x.sensor1DistIn = Double.NaN;
        for (int k = 0; k < 50; k++) step(c, x);
        assertEquals(1, c.getCount());
        Config u = cfg();
        u.sensor1ThresholdIn = Double.NaN;
        IntakeTransferController d = new IntakeTransferController(u);
        pass(d, in(S));
        assertEquals(0, d.getCount());
    }

    @Test
    public void invalidGapInShootClearsTheTimers() {
        // R4 in SHOOT: present for 0.04 s, NaN for a while, present again for one loop: no count.
        IntakeTransferController c = withCount(1);
        Inputs x = in(S);
        x.sensor1DistIn = BALL;
        for (int k = 0; k < 4; k++) step(c, x);
        x.sensor1DistIn = Double.NaN;
        for (int k = 0; k < 20; k++) step(c, x);
        x.sensor1DistIn = BALL;
        step(c, x);
        assertEquals(1, c.getCount());
    }

    @Test
    public void ballAtTheSensorAcrossAModeSwitchCountsOnce() {
        IntakeTransferController c = withCount(0);
        Inputs a = in(I);
        a.sensor1DistIn = BALL;
        for (int k = 0; k < 7; k++) step(c, a); // counted in INTAKE
        Inputs b = in(S);
        b.sensor1DistIn = BALL;
        for (int k = 0; k < 20; k++) step(c, b); // still the same ball in SHOOT
        assertEquals(1, c.getCount());
    }

    // ── Keeping the count across manual switches ──

    @Test
    public void manualShootToIntakeSwitchKeepsTheCount() {
        IntakeTransferController c = withCount(2);
        Inputs x = in(S);
        pass(c, x);                             // 3, counted in SHOOT
        assertEquals(3, step(c, in(I)).count);  // driver switches back (Right bumper in V2TeleOp)
        assertEquals(3, c.getCount());
        assertEquals(4, pass(c, in(I)).count);  // and INTAKE goes on counting from there
    }

    @Test
    public void enteringShootKeepsTheCount() {
        IntakeTransferController c = withCount(3);
        assertEquals(3, step(c, in(S)).count);
        for (int k = 0; k < 50; k++) step(c, in(S));
        assertEquals(3, c.getCount());
    }

    // ── Resets: only EMPTIED and Triangle ──

    @Test
    public void emptiedResetsTheCountGatheredInShoot() {
        IntakeTransferController c = withCount(1);
        Inputs x = in(S);
        pass(c, x);                              // 2 (top sensor sees a ball throughout)
        x.sensor2DistIn = NO_BALL;               // top empties
        Output o = null;
        for (int k = 0; k < 40 && (o == null || o.status != Status.EMPTIED); k++) o = step(c, x);
        assertEquals(Status.EMPTIED, o.status);
        assertEquals(0, o.count);
        assertEquals(I, o.requestedMode);
    }

    @Test
    public void triangleResetsInShoot() {
        IntakeTransferController c = withCount(2);
        pass(c, in(S));
        c.resetCount();
        assertEquals(0, c.getCount());
        assertEquals(1, pass(c, in(S)).count); // counting goes on after the reset
    }

    @Test
    public void nothingElseResetsTheCount() {
        IntakeTransferController c = withCount(2);
        for (int cycle = 0; cycle < 3; cycle++) {
            for (int k = 0; k < 20; k++) step(c, in(S));
            Inputs o = in(S);
            o.fireOverride = true;
            for (int k = 0; k < 20; k++) step(c, o);
            for (int k = 0; k < 20; k++) step(c, in(I));
        }
        assertEquals(2, c.getCount());
        assertFalse(c.isCountResetWarning());
    }
}
