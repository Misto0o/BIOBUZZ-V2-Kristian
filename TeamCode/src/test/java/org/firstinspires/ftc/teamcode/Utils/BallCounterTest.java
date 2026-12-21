package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.BallCounter;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Status;
import org.junit.Before;
import org.junit.Test;

/**
 * Ball-count rework: IntakeLogic.BallCounter (digital entry beam + exit sensors) and the
 * controller's digital path. All times are arbitrary TEST values, not robot values.
 * Proves the logic on a PC only; nothing here is verified on the robot.
 */
public class BallCounterTest {

    private static final double DT = 0.01;

    private static BallCounter.Config cfg() {
        BallCounter.Config c = new BallCounter.Config();
        c.entryDebounceSec = 0.05;
        c.entryMinClearSec = 0.10;
        c.entryStuckSec = 2.0;
        c.exitDebounceSec = 0.02;
        c.exitMergeWindowSec = 0.15;
        c.driftFixSec = 0.5;
        return c;
    }

    private BallCounter c;
    private BallCounter.Readings r;
    private double t;
    private boolean reversing, hold, exitOn;

    @Before
    public void setUp() {
        c = new BallCounter(cfg());
        r = new BallCounter.Readings();
        r.entryAvailable = true;
        r.exitAvailable[0] = true;
        r.exitAvailable[1] = true;
        t = 0;
        reversing = hold = exitOn = false;
    }

    /** Holds the current readings for sec seconds in DT steps. */
    private void run(double sec) {
        int n = (int) Math.round(sec / DT);
        for (int k = 0; k < n; k++) {
            t += DT;
            c.update(t, r, reversing, hold, exitOn);
        }
    }

    private void entry(boolean blocked, double sec) {
        r.entryBlocked = blocked;
        run(sec);
    }

    /** Clear (arm), block long enough to count, clear again. */
    private void entryPass() {
        entry(false, 0.2);
        entry(true, 0.1);
        entry(false, 0.2);
    }

    private void exitPass(int i) {
        r.exitSeen[i] = true;
        run(0.05);
        r.exitSeen[i] = false;
        run(0.05);
    }

    // ── NaN defaults ──

    @Test
    public void nanDefaultsDoNothingAndCountIsUnavailable() {
        BallCounter.Config d = new BallCounter.Config();
        assertTrue(Double.isNaN(d.entryDebounceSec));
        assertTrue(Double.isNaN(d.entryMinClearSec));
        assertTrue(Double.isNaN(d.entryStuckSec));
        assertTrue(Double.isNaN(d.exitDebounceSec));
        assertTrue(Double.isNaN(d.exitMergeWindowSec));
        assertTrue(Double.isNaN(d.driftFixSec));
        c = new BallCounter(d);
        assertFalse(c.isEntryConfigured());
        assertFalse(c.isExitConfigured());
        entryPass();
        entryPass();
        assertEquals(0, c.getCount());
        assertFalse("unset times: count unavailable, not zero", c.isCountAvailable());
        c.setCount(2);
        exitOn = true;
        exitPass(0);
        assertEquals("exit times unset: no exit counting", 2, c.getCount());
        c.setCount(0);
        r.exitSeen[0] = true;
        run(3.0);
        assertEquals("drift fix unset: nothing", 0, c.getCount());
        r.entryBlocked = true;
        run(10.0);
        assertFalse("stuck time unset: never stuck", c.isEntryStuck());
    }

    // ── Entry ──

    @Test
    public void entryCountsOnePerBall() {
        entryPass();
        assertEquals(1, c.getCount());
        entryPass();
        entryPass();
        assertEquals(3, c.getCount());
        assertEquals(3, c.getEntryEvents());
        assertTrue(c.isCountAvailable());
    }

    @Test
    public void countHappensOnTheBlockedEdgeAfterDebounce() {
        entry(false, 0.2);
        entry(true, 0.03);
        assertEquals("before the debounce", 0, c.getCount());
        entry(true, 0.03);
        assertEquals("after the debounce, while still blocked", 1, c.getCount());
    }

    @Test
    public void debounceRejectsShortBlocks() {
        entry(false, 0.2);
        for (int k = 0; k < 5; k++) {
            entry(true, 0.03);
            entry(false, 0.2);
        }
        assertEquals(0, c.getCount());
    }

    @Test
    public void minClearTimeKeepsOneBallFromCountingTwice() {
        entry(false, 0.2);
        entry(true, 0.1);
        entry(false, 0.05); // shorter than entryMinClearSec: a flicker in the same ball
        entry(true, 0.1);
        entry(false, 0.2);
        assertEquals(1, c.getCount());
    }

    @Test
    public void beamBlockedAtStartIsNotCounted() {
        entry(true, 0.5);
        assertEquals(0, c.getCount());
        entry(false, 0.2);
        entry(true, 0.1);
        assertEquals(1, c.getCount());
    }

    @Test
    public void countIsClampedToFourG407() {
        for (int k = 0; k < 6; k++) entryPass();
        assertEquals(BallCounter.MAX_BALLS, c.getCount());
        assertEquals(4, BallCounter.MAX_BALLS);
        assertTrue(c.isFull());
        assertEquals(2, c.getEntryIgnoredFull());
    }

    @Test
    public void reversingBlockThenClearSubtractsOne() {
        entryPass();
        entryPass();
        reversing = true;
        entry(false, 0.2);
        entry(true, 0.1);
        assertEquals("no +1 while reversing", 2, c.getCount());
        entry(false, 0.2);
        assertEquals("ball went out: -1", 1, c.getCount());
        assertEquals(1, c.getEntryReverseEvents());
    }

    @Test
    public void ballCountedInThenReversedBackOutNetsZero() {
        entryPass();
        entry(true, 0.1); // second ball counted in, still at the beam
        assertEquals(2, c.getCount());
        reversing = true;
        entry(false, 0.2); // reversed back out
        assertEquals(1, c.getCount());
    }

    @Test
    public void reverseNeverGoesBelowZero() {
        reversing = true;
        entryPass();
        entryPass();
        assertEquals(0, c.getCount());
    }

    @Test
    public void clearStartedForwardIsNotASubtraction() {
        entryPass();
        entry(true, 0.1);
        assertEquals(2, c.getCount());
        r.entryBlocked = false;
        run(DT);          // clear starts while NOT reversing (ball went in)
        reversing = true; // reverse pressed during the clear time
        run(0.2);
        assertEquals(2, c.getCount());
    }

    @Test
    public void entryHoldNeverCountsUp() {
        hold = true;
        entryPass();
        assertEquals(0, c.getCount());
    }

    // ── Exit ──

    @Test
    public void exitIgnoredWhileGateClosedOrNotShoot() {
        entryPass();
        entryPass();
        entryPass();
        exitOn = false;
        exitPass(0);
        assertEquals(3, c.getCount());
        assertEquals(1, c.getExitIgnoredClosed());
        exitOn = true;
        exitPass(0);
        assertEquals(2, c.getCount());
        assertEquals(1, c.getExitEvents());
    }

    @Test
    public void exitCountsWhenTheBallLeavesTheSensor() {
        c.setCount(2);
        exitOn = true;
        r.exitSeen[0] = true;
        run(0.2);
        assertEquals("still at the sensor", 2, c.getCount());
        r.exitSeen[0] = false;
        run(0.05);
        assertEquals(1, c.getCount());
    }

    @Test
    public void ballParkedWhileGateClosedCountsWhenItLeavesWithGateOpen() {
        c.setCount(1);
        r.exitSeen[0] = true;
        run(0.3); // parked under the sensor, gate closed
        exitOn = true;
        r.exitSeen[0] = false;
        run(0.05);
        assertEquals(0, c.getCount());
    }

    @Test
    public void exitDebounceRejectsGlitches() {
        c.setCount(2);
        exitOn = true;
        for (int k = 0; k < 5; k++) {
            r.exitSeen[0] = true;
            run(0.01);
            r.exitSeen[0] = false;
            run(0.05);
        }
        assertEquals(2, c.getCount());
    }

    @Test
    public void oneBallSeenByTwoSensorsIsOneExit() {
        c.setCount(3);
        exitOn = true;
        r.exitSeen[0] = true;
        r.exitSeen[1] = true;
        run(0.05);
        r.exitSeen[0] = false;
        run(0.05);
        r.exitSeen[1] = false; // 50 ms later: inside the merge window
        run(0.05);
        assertEquals(2, c.getCount());
        assertEquals(1, c.getExitEvents());
        assertEquals(1, c.getExitMerged());
    }

    @Test
    public void twoBallsOnTwoSensorsOutsideTheWindowAreTwoExits() {
        c.setCount(3);
        exitOn = true;
        exitPass(0);
        run(0.3);
        exitPass(1);
        assertEquals(1, c.getCount());
    }

    @Test
    public void sameSensorAgainInsideTheWindowIsANewBall() {
        c.setCount(3);
        exitOn = true;
        exitPass(0);
        exitPass(0); // 100 ms apart, same sensor: it had to clear, so a second ball
        assertEquals(1, c.getCount());
        assertEquals(0, c.getExitMerged());
    }

    @Test
    public void exitNeverGoesBelowZero() {
        BallCounter.Config d = cfg();
        d.driftFixSec = Double.NaN;
        c = new BallCounter(d);
        exitOn = true;
        exitPass(0);
        exitPass(1);
        assertEquals(0, c.getCount());
    }

    @Test
    public void fourExitSensorsSupported() {
        for (int i = 0; i < BallCounter.MAX_EXIT_SENSORS; i++) r.exitAvailable[i] = true;
        c.setCount(4);
        exitOn = true;
        for (int i = 0; i < 4; i++) {
            exitPass(i);
            run(0.3);
        }
        assertEquals(0, c.getCount());
        assertEquals(4, c.getExitEvents());
    }

    // ── Drift fix ──

    @Test
    public void driftFixSetsAtLeastOneWhenAnExitSensorHoldsABall() {
        r.exitSeen[0] = true;
        run(0.4);
        assertEquals(0, c.getCount());
        run(0.2);
        assertEquals(1, c.getCount());
        assertEquals(1, c.getDriftFixes());
        exitOn = true;
        r.exitSeen[0] = false;
        run(0.05);
        assertEquals("the fixed ball leaving is still counted", 0, c.getCount());
    }

    @Test
    public void driftFixNeverLowersTheCount() {
        c.setCount(3);
        r.exitSeen[0] = true;
        run(2.0);
        assertEquals(3, c.getCount());
        assertEquals(0, c.getDriftFixes());
    }

    // ── Faults / missing hardware ──

    @Test
    public void entryStuckRaisesFlagAndStopsEntryCounting() {
        entryPass();
        entry(false, 0.2);
        entry(true, 2.1);
        assertTrue(c.isEntryStuck());
        assertFalse(c.isCountAvailable());
        int before = c.getCount();
        reversing = true;
        entry(false, 0.2); // clear while stuck: no -1
        assertEquals(before, c.getCount());
        assertFalse("clear for the min clear time ends the fault", c.isEntryStuck());
        assertTrue(c.isCountAvailable());
        reversing = false;
        entry(true, 0.1);
        assertEquals("counting resumes", before + 1, c.getCount());
    }

    @Test
    public void entryNotStuckWhenFull() {
        for (int k = 0; k < 4; k++) entryPass();
        entry(true, 5.0); // the last ball may rest at the beam with a full magazine
        assertFalse(c.isEntryStuck());
        assertTrue(c.isCountAvailable());
    }

    @Test
    public void missingEntryMakesCountUnavailableNotZero() {
        entryPass();
        entryPass();
        r.entryAvailable = false;
        run(0.1);
        assertFalse(c.isCountAvailable());
        assertEquals("the number is kept but must not be trusted", 2, c.getCount());
        r.entryAvailable = true;
        r.entryBlocked = true;
        run(0.2);
        assertEquals("a reappearing beam must read clear first", 2, c.getCount());
        assertTrue(c.isCountAvailable());
    }

    @Test
    public void missingExitSensorIsSkipped() {
        c.setCount(2);
        exitOn = true;
        r.exitAvailable[0] = false;
        r.exitSeen[0] = true; // ignored
        run(1.0);
        r.exitSeen[0] = false;
        run(0.1);
        assertEquals(2, c.getCount());
        assertFalse(c.isAnyExitSeen());
        r.exitAvailable[1] = false;
        assertTrue(c.isAnyExitAvailable()); // last update still had sensor 1
        run(DT);
        assertFalse(c.isAnyExitAvailable());
    }

    @Test
    public void allSensorsMissingNeverThrows() {
        r = new BallCounter.Readings();
        run(1.0);
        assertFalse(c.isCountAvailable());
        assertFalse(c.isAnyExitAvailable());
        assertEquals(0, c.getCount());
    }

    // ── Reset, helpers, validation ──

    @Test
    public void resetToZeroKeepsSensorState() {
        entryPass();
        entry(true, 0.1);
        assertEquals(2, c.getCount());
        c.resetCount();
        assertEquals(0, c.getCount());
        entry(true, 0.5);
        assertEquals("the ball already at the beam is not counted again", 0, c.getCount());
        entry(false, 0.2);
        entry(true, 0.1);
        assertEquals(1, c.getCount());
    }

    @Test
    public void detectedHandlesPolarity() {
        assertTrue("active-low, pin low = detected", BallCounter.detected(false, true));
        assertFalse(BallCounter.detected(true, true));
        assertTrue(BallCounter.detected(true, false));
        assertFalse(BallCounter.detected(false, false));
    }

    @Test
    public void rejectsBadValues() {
        BallCounter.Config d = cfg();
        d.entryDebounceSec = -1;
        try {
            new BallCounter(d);
            fail();
        } catch (IllegalArgumentException expected) { /* ok */ }
        d = cfg();
        d.exitMergeWindowSec = Double.POSITIVE_INFINITY;
        try {
            new BallCounter(d);
            fail();
        } catch (IllegalArgumentException expected) { /* ok */ }
        try {
            new BallCounter(null);
            fail();
        } catch (IllegalArgumentException expected) { /* ok */ }
        try {
            c.update(Double.NaN, r, false, false, false);
            fail();
        } catch (IllegalArgumentException expected) { /* ok */ }
        try {
            c.update(1.0, null, false, false, false);
            fail();
        } catch (IllegalArgumentException expected) { /* ok */ }
        try {
            c.setCount(5);
            fail();
        } catch (IllegalArgumentException expected) { /* ok */ }
        try {
            c.setCount(-1);
            fail();
        } catch (IllegalArgumentException expected) { /* ok */ }
    }

    // ── Controller, digital path ──

    private IntakeTransferController itc;
    private IntakeTransferController.Inputs in;
    private RobotMode mode;

    private void newController(boolean requireShooterReady) {
        IntakeTransferController.Config k = new IntakeTransferController.Config();
        k.digitalCounter = cfg();
        k.emptyDebounceSec = 0.3;
        k.requireShooterReady = requireShooterReady;
        itc = new IntakeTransferController(k);
        in = new IntakeTransferController.Inputs();
        in.gateConfigured = true;
        in.digital.entryAvailable = true;
        in.digital.exitAvailable[0] = true;
        mode = RobotMode.INTAKE;
        t = 0;
    }

    private IntakeTransferController.Output tick(double sec) {
        IntakeTransferController.Output o = null;
        int n = (int) Math.round(sec / DT);
        for (int k = 0; k < n; k++) {
            t += DT;
            in.nowSec = t;
            in.mode = mode;
            o = itc.update(in);
            mode = o.requestedMode;
        }
        return o;
    }

    private void ctlEntryPass() {
        in.digital.entryBlocked = false;
        tick(0.2);
        in.digital.entryBlocked = true;
        tick(0.1);
        in.digital.entryBlocked = false;
        tick(0.2);
    }

    private IntakeTransferController.Output ctlExitPass() {
        in.digital.exitSeen[0] = true;
        tick(0.05);
        in.digital.exitSeen[0] = false;
        return tick(0.05);
    }

    @Test
    public void controllerFullAfterFourEntries() {
        newController(false);
        IntakeTransferController.Output o = tick(0.1);
        assertEquals(Status.INTAKING, o.status);
        for (int k = 0; k < 4; k++) ctlEntryPass();
        o = tick(DT);
        assertEquals(Status.FULL, o.status);
        assertEquals(0.0, o.intakePower, 0);
        assertEquals(4, o.count);
        assertTrue(o.countAvailable);
    }

    @Test
    public void controllerEntryMissingIsUnconfiguredAndUnavailable() {
        newController(false);
        in.digital.entryAvailable = false;
        in.manualIntake = true;
        IntakeTransferController.Output o = tick(0.1);
        assertEquals(Status.SENSOR_UNCONFIGURED, o.status);
        assertFalse(o.countAvailable);
        assertFalse(itc.isCountAvailable());
        assertEquals("manual intake still works", 1.0, o.intakePower, 0);
    }

    @Test
    public void controllerExitNotCountedInIntake() {
        newController(false);
        ctlEntryPass();
        ctlEntryPass();
        IntakeTransferController.Output o = ctlExitPass();
        assertEquals(2, o.count);
    }

    @Test
    public void controllerExitCountedInShootWithGateOpen() {
        newController(false);
        ctlEntryPass();
        ctlEntryPass();
        mode = RobotMode.SHOOT;
        IntakeTransferController.Output o = tick(0.05);
        assertEquals(GateCommand.OPEN, o.gate);
        o = ctlExitPass();
        assertEquals(1, o.count);
    }

    @Test
    public void controllerExitNotCountedWhileGateHeldClosed() {
        newController(true); // gate waits for shooterReady, which stays false
        ctlEntryPass();
        ctlEntryPass();
        mode = RobotMode.SHOOT;
        IntakeTransferController.Output o = tick(0.05);
        assertEquals(GateCommand.CLOSED, o.gate);
        o = ctlExitPass();
        assertEquals(2, o.count);
        in.fireOverride = true; // override opens the gate: exits count again
        o = ctlExitPass();
        assertEquals(1, o.count);
    }

    @Test
    public void controllerEmptiesFromExitSensors() {
        newController(false);
        ctlEntryPass();
        mode = RobotMode.SHOOT;
        in.digital.exitSeen[0] = true;
        tick(0.1);
        in.digital.exitSeen[0] = false;
        IntakeTransferController.Output o = tick(0.2);
        assertEquals(0, o.count);
        assertEquals(RobotMode.SHOOT, o.requestedMode);
        for (int k = 0; k < 15 && o.status != Status.EMPTIED; k++) o = tick(DT);
        assertEquals(Status.EMPTIED, o.status);
        assertEquals(RobotMode.INTAKE, o.requestedMode);
    }

    @Test
    public void controllerShootWithoutExitSensorsIsUnconfigured() {
        newController(false);
        in.digital.exitAvailable[0] = false;
        mode = RobotMode.SHOOT;
        assertEquals(Status.SENSOR_UNCONFIGURED, tick(0.1).status);
    }

    @Test
    public void controllerIntakeReverseCountsDown() {
        newController(false);
        ctlEntryPass();
        ctlEntryPass();
        in.intakeReverse = true;
        IntakeTransferController.Output o = null;
        in.digital.entryBlocked = true;
        tick(0.1);
        in.digital.entryBlocked = false;
        o = tick(0.2);
        assertEquals(Status.MANUAL_REVERSE, o.status);
        assertEquals(1, o.count);
    }

    @Test
    public void controllerTransferReverseAloneNeverCountsUp() {
        newController(false);
        in.transferReverse = true;
        ctlEntryPass();
        assertEquals(0, itc.getCount());
    }

    @Test
    public void controllerResetAndStuckFlag() {
        newController(false);
        ctlEntryPass();
        ctlEntryPass();
        itc.resetCount();
        assertEquals(0, itc.getCount());
        assertTrue(itc.isCountResetWarning());
        in.digital.entryBlocked = true;
        IntakeTransferController.Output o = tick(2.2);
        assertTrue(itc.isEntryStuck());
        assertEquals(Status.SENSOR_UNCONFIGURED, o.status);
        assertFalse(o.countAvailable);
    }

    @Test
    public void distancePathUnchangedFlags() {
        IntakeTransferController d = new IntakeTransferController(new IntakeTransferController.Config());
        assertTrue("distance path: availability is reported by status, as before", d.isCountAvailable());
        assertFalse(d.isEntryStuck());
        assertEquals(null, d.getBallCounter());
    }
}
