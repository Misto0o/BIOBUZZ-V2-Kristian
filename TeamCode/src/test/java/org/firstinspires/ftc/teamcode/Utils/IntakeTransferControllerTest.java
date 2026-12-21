package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Config;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Inputs;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Output;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Status;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;

// Thresholds, debounces and times below are arbitrary TEST values, not robot values.
public class IntakeTransferControllerTest {

    private static final double BALL = 1.0;     // inches, below the test threshold
    private static final double NO_BALL = 6.0;   // sensor max reading = nothing seen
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
        return c; // runOn 0, gate delay 0, shooterReady not required, transfer waits for gate
    }

    private Inputs in(RobotMode m) {
        Inputs x = new Inputs();
        x.mode = m;
        x.nowSec = t;
        x.sensor1DistIn = NO_BALL;
        x.sensor2DistIn = NO_BALL;
        x.gateConfigured = true;
        return x;
    }

    private Output step(IntakeTransferController c, Inputs x) {
        x.nowSec = t;
        Output o = c.update(x);
        t += 0.01;
        return o;
    }

    /** Passes n balls by sensor 1 in INTAKE mode. Returns the last output. */
    private Output passBalls(IntakeTransferController c, int n) {
        Output o = null;
        for (int i = 0; i < n; i++) {
            Inputs x = in(I);
            x.sensor1DistIn = BALL;
            for (int k = 0; k < 7; k++) o = step(c, x);
            x.sensor1DistIn = NO_BALL;
            for (int k = 0; k < 7; k++) o = step(c, x);
        }
        return o;
    }

    private static void assertOut(Output o, Status s, double intake, int transfer, GateCommand gate, RobotMode mode) {
        assertEquals(o.toString(), s, o.status);
        assertEquals(o.toString(), intake, o.intakePower, 0.0);
        assertEquals(o.toString(), transfer, o.transferDir);
        assertEquals(o.toString(), gate, o.gate);
        assertEquals(o.toString(), mode, o.requestedMode);
    }

    // ── INTAKE ──

    @Test
    public void intakingRunsIntakeAndTransferWithGateClosed() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        assertOut(step(c, in(I)), Status.INTAKING, 1, 1, GateCommand.CLOSED, I);
    }

    @Test
    public void countsBallsAndStopsIntakeAtFour() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        assertEquals(3, passBalls(c, 3).count);
        Output o = passBalls(c, 1);
        assertEquals(4, o.count);
        assertOut(o, Status.FULL, 0, 0, GateCommand.CLOSED, I);
    }

    @Test
    public void fullIgnoresManualIntakeAndStaysInIntake() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        Inputs x = in(I);
        x.manualIntake = true;
        for (int k = 0; k < 50; k++) {
            assertOut(step(c, x), Status.FULL, 0, 0, GateCommand.CLOSED, I);
        }
    }

    @Test
    public void fifthBallDoesNotIncreaseCount() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 5);
        assertEquals(4, c.getCount());
    }

    @Test
    public void runOnZeroStopsTransferWithIntake() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Output o = passBalls(c, 4);
        assertEquals(0, o.transferDir);
    }

    @Test
    public void runOnKeepsTransferRunningThenStops() {
        Config cf = cfg();
        cf.runOnSec = 0.5;
        IntakeTransferController c = new IntakeTransferController(cf);
        passBalls(c, 3);
        // 4th ball: counted after DEB of "present".
        Inputs x = in(I);
        x.sensor1DistIn = BALL;
        step(c, x);
        t += 2 * DEB;
        double fullAt = t;
        Output o = step(c, x);
        assertOut(o, Status.FULL, 0, 1, GateCommand.CLOSED, I);
        t = fullAt + 0.49;
        assertOut(step(c, in(I)), Status.FULL, 0, 1, GateCommand.CLOSED, I);
        t = fullAt + 0.51;
        assertOut(step(c, in(I)), Status.FULL, 0, 0, GateCommand.CLOSED, I);
    }

    @Test
    public void sensor1UnsetRunsIntakeOnlyWhileHeld() {
        Config cf = cfg();
        cf.sensor1ThresholdIn = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        assertOut(step(c, in(I)), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.CLOSED, I);
        Inputs x = in(I);
        x.manualIntake = true;
        assertOut(step(c, x), Status.SENSOR_UNCONFIGURED, 1, 1, GateCommand.CLOSED, I);
        assertOut(step(c, in(I)), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.CLOSED, I);
    }

    @Test
    public void sensor1DebounceUnsetOrReadingNaNIsUnconfigured() {
        Config cf = cfg();
        cf.presentDebounceSec = Double.NaN;
        assertEquals(Status.SENSOR_UNCONFIGURED, step(new IntakeTransferController(cf), in(I)).status);

        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(I);
        x.sensor1DistIn = Double.NaN;
        assertEquals(Status.SENSOR_UNCONFIGURED, step(c, x).status);
    }

    // Run 3, review R4: a loop that skips the counter must clear its debounce timers, so the first
    // sample after a gap can't pass the debounce at once (a one-sample blip counting a ball).

    @Test
    public void staleTimerAfterShootGapDoesNotCountABlip() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs ball = in(I);
        ball.sensor1DistIn = BALL;
        step(c, ball);                                  // present timer starts
        Inputs shoot = in(S);
        shoot.sensor2DistIn = BALL;
        for (int k = 0; k < 20; k++) step(c, shoot);    // manual SHOOT for 0.2 s
        step(c, ball);                                  // back in INTAKE: one-sample blip
        assertEquals(0, step(c, in(I)).count);
    }

    @Test
    public void staleTimerAfterInvalidReadingsDoesNotCountABlip() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs ball = in(I);
        ball.sensor1DistIn = BALL;
        step(c, ball);
        Inputs nan = in(I);
        nan.sensor1DistIn = Double.NaN;
        for (int k = 0; k < 20; k++) {
            assertEquals(Status.SENSOR_UNCONFIGURED, step(c, nan).status);
        }
        step(c, ball);
        assertEquals(0, step(c, in(I)).count);
    }

    @Test
    public void ballHeldThroughAGapStillCountsAfterTheDebounce() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs ball = in(I);
        ball.sensor1DistIn = BALL;
        step(c, ball);
        Inputs nan = in(I);
        nan.sensor1DistIn = Double.NaN;
        for (int k = 0; k < 20; k++) step(c, nan);
        Output o = null;
        for (int k = 0; k < 7; k++) o = step(c, ball);  // 0.07 s > DEB after the gap
        assertEquals(1, o.count);
    }

    @Test
    public void unsetSensorDoesNotCount() {
        Config cf = cfg();
        cf.sensor1ThresholdIn = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        passBalls(c, 4);
        assertEquals(0, c.getCount());
    }

    // ── Manual reverse ──

    // Run 3 (review R5): these two were "...AndResetsCount" and asserted count 0 after one reverse
    // loop. Reverse no longer resets: intake reverse counts DOWN on passes at the entry sensor,
    // transfer reverse never changes the count. Same setup, same outputs; only the count rule changed.

    @Test
    public void intakeReverseOnlyWhileHeldAndKeepsCountWithoutAPass() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 2);
        Inputs x = in(I);
        x.intakeReverse = true;
        Output o = step(c, x);
        assertOut(o, Status.MANUAL_REVERSE, -1, 0, GateCommand.CLOSED, I);
        assertEquals(2, o.count);  // was 0 (old reset rule); no ball passed the entry sensor
        assertOut(step(c, in(I)), Status.INTAKING, 1, 1, GateCommand.CLOSED, I);
    }

    @Test
    public void transferReverseOnlyWhileHeldAndNeverChangesCount() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        Inputs x = in(I);
        x.transferReverse = true;
        Output o = step(c, x);
        assertOut(o, Status.MANUAL_REVERSE, 0, -1, GateCommand.CLOSED, I);
        assertEquals(4, o.count);  // was 0 (old reset rule)
        // was INTAKING (count 0); with 4 balls still counted the intake stays stopped (G407)
        assertOut(step(c, in(I)), Status.FULL, 0, 0, GateCommand.CLOSED, I);
    }

    // ── Run 3, review R5: reverse counts down at the entry sensor; manual reset warning ──

    /** Intake reverse held while one ball passes the entry sensor outward (7 loops present, 7 absent). */
    private Output reversePass(IntakeTransferController c, RobotMode m, boolean intakeRev, boolean transferRev) {
        Output o = null;
        Inputs x = in(m);
        x.intakeReverse = intakeRev;
        x.transferReverse = transferRev;
        x.sensor1DistIn = BALL;
        for (int k = 0; k < 7; k++) o = step(c, x);
        x.sensor1DistIn = NO_BALL;
        for (int k = 0; k < 7; k++) o = step(c, x);
        return o;
    }

    @Test
    public void intakeReversePassesCountDownToZero() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 3);
        assertEquals(2, reversePass(c, I, true, false).count);
        assertEquals(1, reversePass(c, I, true, false).count);
        assertEquals(0, reversePass(c, I, true, false).count);
        assertEquals(0, reversePass(c, I, true, false).count);   // floor 0
        assertEquals(Status.MANUAL_REVERSE, reversePass(c, I, true, false).status);
    }

    @Test
    public void intakeReverseBlipShorterThanDebounceDoesNotCountDown() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 2);
        Inputs x = in(I);
        x.intakeReverse = true;
        x.sensor1DistIn = BALL;
        step(c, x);
        step(c, x);                                   // 0.02 s < DEB
        x.sensor1DistIn = NO_BALL;
        for (int k = 0; k < 7; k++) step(c, x);
        assertEquals(2, c.getCount());
    }

    @Test
    public void transferReverseNeverChangesCountEvenWithPasses() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 3);
        assertEquals(3, reversePass(c, I, false, true).count);
        assertEquals(3, reversePass(c, I, false, true).count);
    }

    @Test
    public void bothReversesCountDownOnPasses() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 3);
        assertEquals(2, reversePass(c, I, true, true).count);
    }

    @Test
    public void intakeReverseInShootCountsDown() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 3);
        assertEquals(2, reversePass(c, S, true, false).count);
    }

    @Test
    public void intakeReverseWithInvalidEntryReadingKeepsCount() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 2);
        Inputs x = in(I);
        x.intakeReverse = true;
        x.sensor1DistIn = Double.NaN;
        for (int k = 0; k < 20; k++) assertEquals(2, step(c, x).count);
    }

    @Test
    public void ballCountedThenSpatOutAtOnceIsNotCountedDown() {
        // Documents a limit: a ball still at the entry sensor when reverse starts was already counted
        // (the counter is disarmed), so pushing it straight back out does not count down. The count
        // stays HIGH (intake stops early), never low, which is the safe side for G407.
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 2);
        Inputs x = in(I);
        x.sensor1DistIn = BALL;
        for (int k = 0; k < 7; k++) step(c, x);       // 3rd ball counted, still at the sensor
        assertEquals(3, c.getCount());
        x.intakeReverse = true;
        for (int k = 0; k < 7; k++) step(c, x);       // pushed back out
        x.sensor1DistIn = NO_BALL;
        for (int k = 0; k < 7; k++) step(c, x);
        assertEquals(3, c.getCount());
    }

    @Test
    public void manualResetWarnsUntilEmptied() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        assertFalse(c.isCountResetWarning());
        passBalls(c, 2);
        c.resetCount();
        assertEquals(0, c.getCount());
        assertTrue(c.isCountResetWarning());
        passBalls(c, 1);
        assertTrue("counting more does not prove the old balls left", c.isCountResetWarning());
        Inputs ball = in(S);
        ball.sensor2DistIn = BALL;
        step(c, ball);
        assertTrue(c.isCountResetWarning());
        Output o = null;
        for (int k = 0; k < 40 && (o == null || o.status != Status.EMPTIED); k++) o = step(c, in(S));
        assertEquals(Status.EMPTIED, o.status);
        assertFalse("a confirmed empty magazine clears the warning", c.isCountResetWarning());
    }

    @Test
    public void reverseDoesNotSetTheResetWarning() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 2);
        reversePass(c, I, true, true);
        assertFalse(c.isCountResetWarning());
    }

    @Test
    public void resetWarningTextIsTheAgreedOne() {
        assertEquals("count reset: balls may still be held, G407", IntakeTransferController.COUNT_RESET_WARNING);
    }

    @Test
    public void bothReversesTogether() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(I);
        x.intakeReverse = true;
        x.transferReverse = true;
        assertOut(step(c, x), Status.MANUAL_REVERSE, -1, -1, GateCommand.CLOSED, I);
    }

    @Test
    public void reverseOverridesInShootAndKeepsGateFollowingMode() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        x.manualIntake = true;
        x.intakeReverse = true;
        assertOut(step(c, x), Status.MANUAL_REVERSE, -1, 0, GateCommand.OPEN, S);
    }

    @Test
    public void reverseOverridesUnsetSensors() {
        Config cf = cfg();
        cf.sensor1ThresholdIn = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(I);
        x.intakeReverse = true;
        assertEquals(Status.MANUAL_REVERSE, step(c, x).status);
    }

    @Test
    public void manualCountReset() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        c.resetCount();
        assertEquals(0, c.getCount());
        assertOut(step(c, in(I)), Status.INTAKING, 1, 1, GateCommand.CLOSED, I);
    }

    // ── SHOOT ──

    @Test
    public void shootRunsTransferWaitingForEmpty() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        // 12/2026 sequence (intentional): the intake runs full while firing (was 0).
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 1, 1, GateCommand.OPEN, S);
    }

    @Test
    public void shootManualIntakeRunsIntake() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        x.manualIntake = true;
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 1, 1, GateCommand.OPEN, S);
    }

    @Test
    public void emptyMustHoldForDebounceThenSwitchesToIntakeAndResetsCount() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        Inputs ballAtTop = in(S);
        ballAtTop.sensor2DistIn = BALL;
        step(c, ballAtTop); // Run 3 (R14): the empty timer only arms after a ball was seen at the top
        Inputs x = in(S);   // then sensor 2 empty
        double start = t;
        assertEquals(Status.WAITING_FOR_EMPTY, step(c, x).status);
        t = start + EMPTY_DEB - 0.01;
        // 12/2026 sequence (intentional): the intake runs full while firing (was 0).
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 1, 1, GateCommand.OPEN, S);
        t = start + EMPTY_DEB + 0.001;
        Output o = step(c, x);
        assertOut(o, Status.EMPTIED, 0, 0, GateCommand.CLOSED, I);
        assertEquals(0, o.count);
        assertOut(step(c, in(I)), Status.INTAKING, 1, 1, GateCommand.CLOSED, I);
    }

    @Test
    public void ballReappearingRestartsEmptyTimer() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs empty = in(S);
        Inputs ball = in(S);
        ball.sensor2DistIn = BALL;
        double start = t;
        step(c, empty);
        t = start + 0.2;
        step(c, ball);               // timer cleared
        t = start + 0.25;
        step(c, empty);              // timer restarts here
        t = start + 0.25 + EMPTY_DEB - 0.01;
        assertEquals(Status.WAITING_FOR_EMPTY, step(c, empty).status);
        t = start + 0.25 + EMPTY_DEB + 0.001;
        assertEquals(Status.EMPTIED, step(c, empty).status);
    }

    // ── Run 3, review R14: the empty timer arms only after the top pair has read "present" ──

    @Test
    public void neverEmptiesUntilATopBallWasSeen() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs empty = in(S);
        for (int k = 0; k < 200; k++) { // 2 s, far beyond EMPTY_DEB
            // 12/2026 sequence (intentional): the intake runs full while firing (was 0).
            assertOut(step(c, empty), Status.WAITING_FOR_EMPTY, 1, 1, GateCommand.OPEN, S);
        }
        assertFalse(c.isTopBallSeen());
        Inputs ball = in(S);
        ball.sensor2DistIn = BALL;
        step(c, ball);
        assertTrue(c.isTopBallSeen());
        double start = t;
        step(c, empty);                                   // timer starts here
        t = start + EMPTY_DEB - 0.01;
        assertEquals(Status.WAITING_FOR_EMPTY, step(c, empty).status);
        t = start + EMPTY_DEB + 0.001;
        assertEquals(Status.EMPTIED, step(c, empty).status);
    }

    @Test
    public void driverCanStillSwitchToIntakeWithoutATopBall() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        for (int k = 0; k < 100; k++) step(c, in(S));
        assertOut(step(c, in(I)), Status.INTAKING, 1, 1, GateCommand.CLOSED, I);
    }

    @Test
    public void topBallSeenIsForgottenOnShootReentry() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs ball = in(S);
        ball.sensor2DistIn = BALL;
        step(c, ball);
        assertTrue(c.isTopBallSeen());
        step(c, in(I));                                   // driver switches to INTAKE
        assertFalse(c.isTopBallSeen());
        for (int k = 0; k < 100; k++) {                   // back in SHOOT, top empty for 1 s
            assertEquals(Status.WAITING_FOR_EMPTY, step(c, in(S)).status);
        }
    }

    @Test
    public void topBallSeenIsForgottenAfterEmptied() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs ball = in(S);
        ball.sensor2DistIn = BALL;
        step(c, ball);
        Output o = null;
        for (int k = 0; k < 40 && (o == null || o.status != Status.EMPTIED); k++) o = step(c, in(S));
        assertEquals(Status.EMPTIED, o.status);
        assertFalse(c.isTopBallSeen());
        step(c, in(I));
        for (int k = 0; k < 100; k++) {
            assertEquals(Status.WAITING_FOR_EMPTY, step(c, in(S)).status);
        }
    }

    @Test
    public void invalidTopReadingIsNotABallSeen() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs nan = in(S);
        nan.sensor2DistIn = Double.NaN;
        step(c, nan);
        assertFalse(c.isTopBallSeen());
        for (int k = 0; k < 100; k++) {
            assertEquals(Status.WAITING_FOR_EMPTY, step(c, in(S)).status);
        }
    }

    @Test
    public void topBallSeenDuringFireOverrideCounts() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs fire = in(S);
        fire.sensor2DistIn = BALL;
        fire.fireOverride = true;
        assertEquals(Status.FIRE_OVERRIDE, step(c, fire).status);
        assertTrue(c.isTopBallSeen());
        double start = t;
        step(c, in(S));
        t = start + EMPTY_DEB + 0.001;
        assertEquals(Status.EMPTIED, step(c, in(S)).status);
    }

    @Test
    public void topBallSeenIsFalseInIntake() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(I);
        x.sensor2DistIn = BALL;
        step(c, x);
        assertFalse(c.isTopBallSeen());
    }

    @Test
    public void transferWaitsForGateDelay() {
        Config cf = cfg();
        cf.gateOpenDelaySec = 0.5;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        double start = t;
        assertOut(step(c, x), Status.WAITING_FOR_GATE, 0, 0, GateCommand.CLOSED, S);
        t = start + 0.501;
        // 12/2026 sequence (intentional): the intake runs full while firing (was 0).
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 1, 1, GateCommand.OPEN, S);
    }

    @Test
    public void emptyTimerDoesNotRunWhileWaitingForGate() {
        Config cf = cfg();
        cf.gateOpenDelaySec = 1.0;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S); // empty the whole time, except a ball at the top on the first loop
        Inputs ballAtTop = in(S);
        ballAtTop.sensor2DistIn = BALL;
        double start = t;
        step(c, ballAtTop); // Run 3 (R14): seen while waiting for the gate arms the empty timer
        t = start + 0.9;
        assertEquals(Status.WAITING_FOR_GATE, step(c, x).status);
        t = start + 1.001;
        assertEquals(Status.WAITING_FOR_EMPTY, step(c, x).status); // timer starts now
        t = start + 1.001 + EMPTY_DEB + 0.001;
        assertEquals(Status.EMPTIED, step(c, x).status);
    }

    @Test
    public void gateUnconfiguredDoesNotHoldTransfer() {
        Config cf = cfg();
        cf.gateOpenDelaySec = 5.0;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        x.gateConfigured = false;
        // 12/2026 sequence (intentional): an unconfigured gate no longer lets the transfer run
        // at full power. Before the gate delay the fire condition is false (was GATE_UNCONFIGURED,
        // transfer 1); after it, GATE_UNCONFIGURED with the transfer capped at LOW and the gate closed.
        double start = t;
        assertOut(step(c, x), Status.WAITING_FOR_GATE, 0, 0, GateCommand.CLOSED, S);
        t = start + 5.001;
        Output o = step(c, x);
        assertOut(o, Status.GATE_UNCONFIGURED, 1, 1, GateCommand.CLOSED, S);
        assertEquals(IntakeTransferController.TransferLevel.LOW, o.transferLevel);
        assertEquals(0.0, o.transferPower, 0.0); // LOW unset = 0
    }

    @Test
    public void transferNotWaitingForGateWhenFlagOff() {
        Config cf = cfg();
        cf.gateOpenDelaySec = 5.0;
        cf.transferWaitsForGate = false;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        // 12/2026 sequence (intentional): the interlock forbids the old "transfer runs with the
        // gate closed" (was WAITING_FOR_EMPTY, transfer 1, gate CLOSED). With the flag off there is no
        // start delay: once the gate delay passes, gate OPEN and transfer FULL in the same loop.
        double start = t;
        assertOut(step(c, x), Status.WAITING_FOR_GATE, 0, 0, GateCommand.CLOSED, S);
        t = start + 5.001;
        Output o = step(c, x);
        assertOut(o, Status.WAITING_FOR_EMPTY, 1, 1, GateCommand.OPEN, S);
        assertEquals(IntakeTransferController.TransferLevel.FULL, o.transferLevel);
    }

    @Test
    public void shooterReadyRequiredPausesTransferEvenAfterGateOpened() {
        Config cf = cfg();
        cf.requireShooterReady = true;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        assertOut(step(c, x), Status.WAITING_FOR_GATE, 0, 0, GateCommand.CLOSED, S);
        x.shooterReady = true;
        // 12/2026 sequence (intentional): intake full while firing (was 0).
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 1, 1, GateCommand.OPEN, S);
        // 12/2026 sequence (intentional): READY drops = fire condition ends: the gate CLOSES
        // (was latched OPEN) and the transfer goes back to LOW (was 0) in the same loop.
        x.shooterReady = false;
        Output o = step(c, x);
        assertOut(o, Status.WAITING_FOR_GATE, 0, 1, GateCommand.CLOSED, S);
        assertEquals(IntakeTransferController.TransferLevel.LOW, o.transferLevel);
    }

    @Test
    public void shooterReadyIgnoredByDefault() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        x.shooterReady = false;
        assertEquals(1, step(c, x).transferDir);
    }

    @Test
    public void sensor2UnsetRunsTransferOnlyWhileFeedHeldAndNeverSwitches() {
        Config cf = cfg();
        cf.sensor2ThresholdIn = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        // 12/2026 sequence (intentional): the gate opens only with the fire button (was latched
        // OPEN on entering SHOOT), the intake runs full while firing (was 0), and on release the gate
        // closes and the transfer goes back to LOW (was 0, gate OPEN).
        assertOut(step(c, x), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.CLOSED, S);
        x.feed = true;
        for (int k = 0; k < 200; k++) {
            assertOut(step(c, x), Status.SENSOR_UNCONFIGURED, 1, 1, GateCommand.OPEN, S);
        }
        x.feed = false;
        Output o = step(c, x);
        assertOut(o, Status.SENSOR_UNCONFIGURED, 0, 1, GateCommand.CLOSED, S);
        assertEquals(IntakeTransferController.TransferLevel.LOW, o.transferLevel);
    }

    @Test
    public void sensor2UnsetFeedStillWaitsForGate() {
        Config cf = cfg();
        cf.sensor2ThresholdIn = Double.NaN;
        cf.gateOpenDelaySec = 1.0;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.feed = true;
        assertOut(step(c, x), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.CLOSED, S);
    }

    @Test
    public void sensor2EmptyDebounceUnsetOrReadingNaNIsUnconfigured() {
        Config cf = cfg();
        cf.emptyDebounceSec = Double.NaN;
        assertEquals(Status.SENSOR_UNCONFIGURED, step(new IntakeTransferController(cf), in(S)).status);

        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S);
        x.sensor2DistIn = Double.NaN;
        assertEquals(Status.SENSOR_UNCONFIGURED, step(c, x).status);
    }

    // ── Mode switching ──

    @Test
    public void gateClosesImmediatelyOnManualSwitchToIntake() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        assertEquals(GateCommand.OPEN, step(c, x).gate);
        assertEquals(GateCommand.CLOSED, step(c, in(I)).gate);
    }

    @Test
    public void manualSwitchToIntakeKeepsCount() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        step(c, x);
        Output o = step(c, in(I));
        assertEquals(4, o.count);
        assertEquals(Status.FULL, o.status);
    }

    // ── Run 3 item 8: override cases listed as missing in REVIEW_REPORT.md Stream 0 (current behavior) ──

    @Test
    public void reverseDuringFullRunOnStopsTransferAndRestartsTheRunOn() {
        Config cf = cfg();
        cf.runOnSec = 0.5;
        IntakeTransferController c = new IntakeTransferController(cf);
        passBalls(c, 3);
        Inputs ball = in(I);
        ball.sensor1DistIn = BALL;
        Output o = null;
        for (int k = 0; k < 7; k++) o = step(c, ball);
        assertOut(o, Status.FULL, 0, 1, GateCommand.CLOSED, I);   // run-on running
        Inputs rev = in(I);
        rev.intakeReverse = true;
        for (int k = 0; k < 10; k++) o = step(c, rev);
        assertOut(o, Status.MANUAL_REVERSE, -1, 0, GateCommand.CLOSED, I);
        assertEquals(4, o.count);                                  // R5: no reset
        // Released: still FULL; the reverse cleared the run-on timer, so it runs runOnSec again.
        double released = t;
        o = step(c, in(I));
        assertOut(o, Status.FULL, 0, 1, GateCommand.CLOSED, I);
        t = released + 0.49;
        assertOut(step(c, in(I)), Status.FULL, 0, 1, GateCommand.CLOSED, I);
        t = released + 0.51;
        assertOut(step(c, in(I)), Status.FULL, 0, 0, GateCommand.CLOSED, I);
    }

    @Test
    public void reverseInShootDoesNotRestartTheTransferStartDelay() {
        Config cf = cfg();
        cf.transferStartDelaySec = 0.5;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs ball = in(S);
        ball.sensor2DistIn = BALL;
        double open = t;
        assertEquals(Status.WAITING_FOR_GATE, step(c, ball).status); // gate opens now (delay 0)
        Inputs rev = in(S);
        rev.sensor2DistIn = BALL;
        rev.transferReverse = true;
        t = open + 0.1;
        assertOut(step(c, rev), Status.MANUAL_REVERSE, 0, -1, GateCommand.OPEN, S);
        t = open + 0.3;
        // 12/2026 sequence (intentional): the intake runs full while firing, including the
        // transfer start delay (was 0).
        assertOut(step(c, ball), Status.WAITING_FOR_GATE, 1, 0, GateCommand.OPEN, S); // released early
        t = open + 0.51;
        assertOut(step(c, ball), Status.WAITING_FOR_EMPTY, 1, 1, GateCommand.OPEN, S); // from the opening
    }

    @Test
    public void reverseHeldPastTheStartDelayFeedsAtOnceOnRelease() {
        Config cf = cfg();
        cf.transferStartDelaySec = 0.5;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs ball = in(S);
        ball.sensor2DistIn = BALL;
        double open = t;
        step(c, ball);
        Inputs rev = in(S);
        rev.sensor2DistIn = BALL;
        rev.transferReverse = true;
        t = open + 0.1;
        step(c, rev);
        t = open + 0.8;
        step(c, rev);
        t = open + 0.81;
        // 12/2026 sequence (intentional): the intake runs full while firing (was 0).
        assertOut(step(c, ball), Status.WAITING_FOR_EMPTY, 1, 1, GateCommand.OPEN, S);
    }

    @Test
    public void manualIntakeInShootIsCounted() {
        // Review Run 4 item 4 (was manualIntakeInShootIsNotCounted, which documented the R5
        // remainder: count 1 here). Balls taken in SHOOT with Right trigger now count at the entry
        // sensor with the same debounces, so the count is 1 + 3 = 4, and a manual switch keeps it.
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 1);
        Inputs x = in(S);
        x.manualIntake = true;
        x.sensor2DistIn = BALL;
        for (int b = 0; b < 3; b++) {
            x.sensor1DistIn = BALL;
            for (int k = 0; k < 7; k++) assertEquals(1, step(c, x).intakePower, 0.0);
            x.sensor1DistIn = NO_BALL;
            for (int k = 0; k < 7; k++) step(c, x);
        }
        assertEquals(4, c.getCount());
        assertEquals(4, step(c, in(I)).count);         // manual switch back keeps the count
    }

    // ── Config validation ──

    @Test(expected = IllegalArgumentException.class)
    public void nullConfigThrows() {
        new IntakeTransferController(null);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeRunOnThrows() {
        Config cf = cfg();
        cf.runOnSec = -1;
        new IntakeTransferController(cf);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanGateDelayThrows() {
        Config cf = cfg();
        cf.gateOpenDelaySec = Double.NaN;
        new IntakeTransferController(cf);
    }

    @Test(expected = IllegalArgumentException.class)
    public void zeroThresholdThrows() {
        Config cf = cfg();
        cf.sensor1ThresholdIn = 0;
        new IntakeTransferController(cf);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullModeThrows() {
        Inputs x = in(I);
        x.mode = null;
        new IntakeTransferController(cfg()).update(x);
    }

    @Test
    public void defaultConfigIsAllUnsetAndSafe() {
        IntakeTransferController c = new IntakeTransferController(new Config());
        assertOut(step(c, in(I)), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.CLOSED, I);
        // 12/2026 sequence (intentional): the gate stays CLOSED in SHOOT until the fire condition
        // (was latched OPEN on entering SHOOT with no button).
        assertOut(step(c, in(S)), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.CLOSED, S);
    }
}
