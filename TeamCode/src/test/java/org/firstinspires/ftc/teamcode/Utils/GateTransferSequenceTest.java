package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Config;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Inputs;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Output;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Status;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.TransferLevel;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;
import org.junit.Test;

import java.util.Random;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic;

/**
 * 12/2026 gate / transfer sequence (mechanical team: the gate cannot hold 4 balls against the intake
 * and the transfer both pushing). Powers, thresholds and times are arbitrary TEST values, not robot
 * values. FULL = 0.9, LOW = 0.2 unless a test says otherwise.
 */
public class GateTransferSequenceTest {

    private static final double FULL = 0.9, LOW = 0.2;
    private static final double BALL = 1.0, NO_BALL = 6.0;
    private static final RobotMode I = RobotMode.INTAKE;
    private static final RobotMode S = RobotMode.SHOOT;

    private double t = 0;

    /** Manual path (sensor 2 unset), like V2TeleOp today; READY required. */
    private static Config manual() {
        Config c = new Config();
        c.sensor1ThresholdIn = 2.0;
        c.presentDebounceSec = 0.05;
        c.absentDebounceSec = 0.05;
        c.requireShooterReady = true;
        c.transferFullPower = FULL;
        c.transferLowPower = LOW;
        return c;
    }

    /** Automatic path (sensor 2 + empty debounce set). */
    private static Config auto() {
        Config c = manual();
        c.sensor2ThresholdIn = 2.0;
        c.emptyDebounceSec = 0.3;
        return c;
    }

    private static Inputs in(RobotMode m) {
        Inputs x = new Inputs();
        x.mode = m;
        x.sensor1DistIn = NO_BALL;
        x.sensor2DistIn = BALL;
        x.gateConfigured = true;
        return x;
    }

    private Output step(IntakeTransferController c, Inputs x) {
        x.nowSec = t;
        t += 0.01;
        return c.update(x);
    }

    private static void assertState(Output o, double intake, TransferLevel level, double power, GateCommand gate) {
        assertEquals(o.toString(), intake, o.intakePower, 0.0);
        assertEquals(o.toString(), level, o.transferLevel);
        assertEquals(o.toString(), power, o.transferPower, 1e-12);
        assertEquals(o.toString(), gate, o.gate);
    }

    // ── The pure interlock rule ──

    @Test
    public void interlockRule() {
        assertEquals(0.2, IntakeTransferController.interlockedTransferPower(0.9, GateCommand.CLOSED, 0.2), 0.0);
        assertEquals(0.9, IntakeTransferController.interlockedTransferPower(0.9, GateCommand.OPEN, 0.2), 0.0);
        assertEquals(0.1, IntakeTransferController.interlockedTransferPower(0.1, GateCommand.CLOSED, 0.2), 0.0);
        assertEquals("NaN low = 0", 0.0, IntakeTransferController.interlockedTransferPower(0.5, GateCommand.CLOSED, Double.NaN), 0.0);
        assertEquals("NaN request = 0", 0.0, IntakeTransferController.interlockedTransferPower(Double.NaN, GateCommand.OPEN, 0.2), 0.0);
        assertEquals("null gate = closed", 0.2, IntakeTransferController.interlockedTransferPower(0.9, null, 0.2), 0.0);
    }

    @Test
    public void interlockNeverLimitsReverse() {
        assertEquals(-0.9, IntakeTransferController.interlockedTransferPower(-0.9, GateCommand.CLOSED, Double.NaN), 0.0);
        assertEquals(-1.0, IntakeTransferController.interlockedTransferPower(-1.0, GateCommand.CLOSED, 0.0), 0.0);
        assertEquals(0.0, IntakeTransferController.interlockedTransferPower(0.0, GateCommand.CLOSED, 0.2), 0.0);
    }

    // ── States ──

    @Test
    public void intakeModeIsIntakeFullTransferLowGateClosed() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Output o = step(c, in(I));
        assertEquals(Status.INTAKING, o.status);
        assertState(o, 1, TransferLevel.LOW, LOW, GateCommand.CLOSED);
        assertFalse(o.fireCondition);
    }

    @Test
    public void intakeModeWithLowUnsetKeepsTheTransferStoppedAsBefore() {
        Config cf = manual();
        cf.transferLowPower = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        Output o = step(c, in(I));
        assertEquals(1, o.transferDir); // same direction signal as before the change
        assertState(o, 1, TransferLevel.LOW, 0.0, GateCommand.CLOSED);
    }

    @Test
    public void fireButtonIgnoredInIntake() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(I);
        x.feed = true;
        x.fireOverride = true;
        x.shooterReady = true;
        Output o = step(c, x);
        assertState(o, 1, TransferLevel.LOW, LOW, GateCommand.CLOSED);
        assertFalse(o.fireCondition);
    }

    @Test
    public void shootBeforeFireKeepsTodaysBehavior() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(S);
        x.shooterReady = true;                  // at speed, but no fire button
        assertState(step(c, x), 0, TransferLevel.STOP, 0.0, GateCommand.CLOSED);
        x.manualIntake = true;                  // Right trigger: intake only
        assertState(step(c, x), 1, TransferLevel.STOP, 0.0, GateCommand.CLOSED);
    }

    @Test
    public void fireOpensGateAndRunsFullTransferInTheSameLoop() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(S);
        x.shooterReady = true;
        assertState(step(c, x), 0, TransferLevel.STOP, 0.0, GateCommand.CLOSED);
        x.feed = true;
        Output o = step(c, x);
        assertTrue(o.fireCondition);
        assertState(o, 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
    }

    @Test
    public void fireEndsClosesGateAndDropsToLowInTheSameLoop() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(S);
        x.shooterReady = true;
        x.feed = true;
        assertState(step(c, x), 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
        x.feed = false;
        Output o = step(c, x);
        assertFalse(o.fireCondition);
        assertState(o, 0, TransferLevel.LOW, LOW, GateCommand.CLOSED);
        x.feed = true;                           // fire again: same loop again
        assertState(step(c, x), 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
    }

    @Test
    public void fireButtonWithoutReadyDoesNothing() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(S);
        x.feed = true;                           // not at speed
        for (int k = 0; k < 50; k++) assertState(step(c, x), 0, TransferLevel.STOP, 0.0, GateCommand.CLOSED);
    }

    @Test
    public void flywheelDropsBelowSpeedMidShot() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(S);
        x.feed = true;
        x.shooterReady = true;
        assertState(step(c, x), 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
        x.shooterReady = false;                  // button still held
        assertState(step(c, x), 0, TransferLevel.LOW, LOW, GateCommand.CLOSED);
        x.shooterReady = true;
        assertState(step(c, x), 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
    }

    @Test
    public void fireOverrideWorksWithoutReady() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(S);
        x.fireOverride = true;
        Output o = step(c, x);
        assertEquals(Status.FIRE_OVERRIDE, o.status);
        assertState(o, 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
        x.fireOverride = false;
        assertState(step(c, x), 0, TransferLevel.LOW, LOW, GateCommand.CLOSED);
    }

    @Test
    public void modeSwitchToIntakeMidShot() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(S);
        x.feed = true;
        x.shooterReady = true;
        assertState(step(c, x), 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
        x.mode = I;                              // buttons still held
        assertState(step(c, x), 1, TransferLevel.LOW, LOW, GateCommand.CLOSED);
    }

    @Test
    public void modeSwitchMidOverride() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(S);
        x.fireOverride = true;
        assertState(step(c, x), 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
        x.mode = I;
        assertState(step(c, x), 1, TransferLevel.LOW, LOW, GateCommand.CLOSED);
        x.mode = S;                              // back to SHOOT with the override still held
        assertState(step(c, x), 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
    }

    @Test
    public void enteringShootStartsAtStopNotLow() {
        // "Before the fire button": today's behavior (transfer 0) even after a shot in an EARLIER session.
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(S);
        x.fireOverride = true;
        step(c, x);
        x.fireOverride = false;
        x.mode = I;
        step(c, x);
        x.mode = S;
        assertState(step(c, x), 0, TransferLevel.STOP, 0.0, GateCommand.CLOSED);
    }

    @Test
    public void gateDelayHoldsTheFireCondition() {
        Config cf = manual();
        cf.gateOpenDelaySec = 0.5;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.feed = true;
        x.shooterReady = true;
        double start = t;
        assertState(step(c, x), 0, TransferLevel.STOP, 0.0, GateCommand.CLOSED);
        t = start + 0.501;
        assertState(step(c, x), 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
    }

    // ── Automatic path ──

    @Test
    public void automaticPathFiresOnReadyAndClosesWhenEmptied() {
        IntakeTransferController c = new IntakeTransferController(auto());
        Inputs x = in(S);
        assertEquals(Status.WAITING_FOR_GATE, step(c, x).status);
        x.shooterReady = true;
        Output o = step(c, x);
        assertEquals(Status.WAITING_FOR_EMPTY, o.status);
        assertState(o, 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
        x.sensor2DistIn = NO_BALL;
        for (int k = 0; k < 100 && o.status != Status.EMPTIED; k++) {
            o = step(c, x);
            if (o.status != Status.EMPTIED) assertEquals(GateCommand.OPEN, o.gate);
        }
        assertEquals(Status.EMPTIED, o.status);
        assertState(o, 0, TransferLevel.STOP, 0.0, GateCommand.CLOSED);
        assertEquals(I, o.requestedMode);
    }

    @Test
    public void automaticPathReadyDropMidShot() {
        IntakeTransferController c = new IntakeTransferController(auto());
        Inputs x = in(S);
        x.shooterReady = true;
        assertState(step(c, x), 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
        x.shooterReady = false;
        Output o = step(c, x);
        assertEquals(Status.WAITING_FOR_GATE, o.status);
        assertState(o, 0, TransferLevel.LOW, LOW, GateCommand.CLOSED);
    }

    @Test
    public void startDelayKeepsGateOpenButTransferAtIdleUntilItPasses() {
        Config cf = manual();
        cf.transferStartDelaySec = 0.5;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.feed = true;
        x.shooterReady = true;
        double start = t;
        assertState(step(c, x), 1, TransferLevel.STOP, 0.0, GateCommand.OPEN);
        t = start + 0.501;
        assertState(step(c, x), 1, TransferLevel.FULL, FULL, GateCommand.OPEN);
    }

    // ── Gate missing / open position unset (firing blocked) ──

    @Test
    public void gateUnconfiguredBlocksFiringInEveryPath() {
        for (Config cf : new Config[]{manual(), auto()}) {
            IntakeTransferController c = new IntakeTransferController(cf);
            Inputs x = in(S);
            x.gateConfigured = false;
            x.shooterReady = true;
            x.feed = true;
            for (int k = 0; k < 20; k++) {
                Output o = step(c, x);
                assertTrue(o.toString(), o.fireCondition);
                assertState(o, 1, TransferLevel.LOW, LOW, GateCommand.CLOSED);
            }
            x.fireOverride = true;
            assertState(step(c, x), 1, TransferLevel.LOW, LOW, GateCommand.CLOSED);
        }
    }

    @Test
    public void gateUnconfiguredAutomaticPathReportsItAndNeverEmpties() {
        IntakeTransferController c = new IntakeTransferController(auto());
        Inputs x = in(S);
        x.gateConfigured = false;
        x.shooterReady = true;
        step(c, x);
        x.sensor2DistIn = NO_BALL;
        for (int k = 0; k < 100; k++) {
            Output o = step(c, x);
            assertEquals(Status.GATE_UNCONFIGURED, o.status);
            assertEquals(S, o.requestedMode);
        }
    }

    // ── Reverse ──

    @Test
    public void reverseIsNotBlockedInAnyMode() {
        for (RobotMode m : RobotMode.values()) {
            for (boolean gateOk : new boolean[]{true, false}) {
                IntakeTransferController c = new IntakeTransferController(manual());
                Inputs x = in(m);
                x.gateConfigured = gateOk;
                x.transferReverse = true;
                Output o = step(c, x);
                assertEquals(Status.MANUAL_REVERSE, o.status);
                assertEquals(TransferLevel.REVERSE, o.transferLevel);
                assertEquals(o.toString(), -FULL, o.transferPower, 0.0);
            }
        }
    }

    @Test
    public void reverseWithLowUnsetStillReverses() {
        Config cf = manual();
        cf.transferLowPower = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(I);
        x.transferReverse = true;
        assertEquals(-FULL, step(c, x).transferPower, 0.0);
    }

    @Test
    public void reverseMidShotWinsForTheMotorsGateFollowsFire() {
        IntakeTransferController c = new IntakeTransferController(manual());
        Inputs x = in(S);
        x.feed = true;
        x.shooterReady = true;
        step(c, x);
        x.transferReverse = true;
        Output o = step(c, x);
        assertEquals(TransferLevel.REVERSE, o.transferLevel);
        assertEquals(-FULL, o.transferPower, 0.0);
        assertEquals(GateCommand.OPEN, o.gate);
        x.feed = false;                          // fire ends while reversing: gate closes
        assertEquals(GateCommand.CLOSED, step(c, x).gate);
    }

    // ── NaN settings ──

    @Test
    public void allPowersUnsetNothingMovesButTheGateStillFollowsFire() {
        Config cf = manual();
        cf.transferFullPower = Double.NaN;
        cf.transferLowPower = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        assertState(step(c, in(I)), 1, TransferLevel.LOW, 0.0, GateCommand.CLOSED);
        Inputs x = in(S);
        x.feed = true;
        x.shooterReady = true;
        assertState(step(c, x), 1, TransferLevel.FULL, 0.0, GateCommand.OPEN);
        x.feed = false;
        assertState(step(c, x), 0, TransferLevel.LOW, 0.0, GateCommand.CLOSED);
        x.transferReverse = true;
        assertEquals(0.0, step(c, x).transferPower, 0.0);
    }

    @Test
    public void defaultConfigNeverMovesTheTransfer() {
        IntakeTransferController c = new IntakeTransferController(new Config());
        assertEquals(0.0, c.getTransferFullPower(), 0.0);
        assertEquals(0.0, c.getTransferLowPower(), 0.0);
        Inputs x = in(S);
        x.fireOverride = true;
        assertEquals(0.0, step(c, x).transferPower, 0.0);
    }

    @Test
    public void badPowersAreRejected() {
        double[][] bad = {{-0.1, Double.NaN}, {1.1, Double.NaN}, {Double.NaN, -0.1}, {Double.NaN, 1.5}, {0.3, 0.5}};
        for (double[] b : bad) {
            Config cf = new Config();
            cf.transferFullPower = b[0];
            cf.transferLowPower = b[1];
            try {
                new IntakeTransferController(cf);
                throw new AssertionError("accepted full=" + b[0] + " low=" + b[1]);
            } catch (IllegalArgumentException expected) {
                // ok
            }
        }
        Config ok = new Config();
        ok.transferFullPower = 0.5;
        ok.transferLowPower = 0.5;
        new IntakeTransferController(ok); // equal is allowed
    }

    // ── The interlock under every mode and input (exhaustive sweep + random walk) ──

    /** Checks the hard interlock invariants on one output. */
    private static void assertInterlock(Output o, Inputs x, double lowCap) {
        String m = o.toString();
        if (o.transferPower > lowCap + 1e-12) assertEquals(m, GateCommand.OPEN, o.gate);
        if (o.transferLevel == TransferLevel.FULL) assertEquals(m, GateCommand.OPEN, o.gate);
        if (o.gate == GateCommand.OPEN) {
            assertTrue(m, x.gateConfigured);
            assertTrue(m, o.fireCondition);
            assertEquals(m, S, x.mode);
            assertEquals(m, S, o.requestedMode);
        }
        if (o.transferPower < 0) assertEquals(m, TransferLevel.REVERSE, o.transferLevel);
    }

    @Test
    public void interlockHoldsForEveryInputCombination() {
        for (Config base : new Config[]{manual(), auto()}) {
            for (double low : new double[]{Double.NaN, 0.0, LOW}) {
                for (int bits = 0; bits < (1 << 9); bits++) {
                    Config cf = copy(base);
                    cf.transferLowPower = low;
                    IntakeTransferController c = new IntakeTransferController(cf);
                    double cap = Double.isNaN(low) ? 0.0 : low;
                    Inputs x = inputsFor(bits);
                    // Two loops: first entry, then steady (catches first-loop and latched cases).
                    assertInterlock(step(c, x), x, cap);
                    assertInterlock(step(c, x), x, cap);
                }
            }
        }
    }

    @Test
    public void interlockHoldsOnARandomWalk() {
        Random r = new Random(6183);
        for (Config base : new Config[]{manual(), auto()}) {
            Config cf = copy(base);
            cf.gateOpenDelaySec = 0.05;
            cf.transferStartDelaySec = 0.03;
            IntakeTransferController c = new IntakeTransferController(cf);
            for (int k = 0; k < 20000; k++) {
                Inputs x = inputsFor(r.nextInt(1 << 9));
                x.sensor1DistIn = r.nextBoolean() ? BALL : NO_BALL;
                x.sensor2DistIn = r.nextInt(4) == 0 ? NO_BALL : BALL;
                Output o = step(c, x);
                assertInterlock(o, x, LOW);
            }
        }
    }

    private static Inputs inputsFor(int bits) {
        Inputs x = in((bits & 1) != 0 ? S : I);
        x.gateConfigured = (bits & 2) != 0;
        x.shooterReady = (bits & 4) != 0;
        x.feed = (bits & 8) != 0;
        x.fireOverride = (bits & 16) != 0;
        x.manualIntake = (bits & 32) != 0;
        x.intakeReverse = (bits & 64) != 0;
        x.transferReverse = (bits & 128) != 0;
        x.sensor2DistIn = (bits & 256) != 0 ? BALL : NO_BALL;
        return x;
    }

    private static Config copy(Config b) {
        Config c = new Config();
        c.sensor1ThresholdIn = b.sensor1ThresholdIn;
        c.sensor2ThresholdIn = b.sensor2ThresholdIn;
        c.presentDebounceSec = b.presentDebounceSec;
        c.absentDebounceSec = b.absentDebounceSec;
        c.emptyDebounceSec = b.emptyDebounceSec;
        c.requireShooterReady = b.requireShooterReady;
        c.transferFullPower = b.transferFullPower;
        c.transferLowPower = b.transferLowPower;
        return c;
    }

    // ── Ball counting: exits count only while the gate is open (digital path) ──

    private static Inputs digital(RobotMode m, boolean exitSeen) {
        Inputs x = new Inputs();
        x.mode = m;
        x.gateConfigured = true;
        x.digital.entryAvailable = true;
        x.digital.exitAvailable[0] = true;
        x.digital.exitSeen[0] = exitSeen;
        return x;
    }

    private IntakeTransferController digitalController(int balls) {
        Config cf = new Config();
        IntakeLogic.BallCounter.Config bc = new IntakeLogic.BallCounter.Config();
        bc.entryDebounceSec = 0.02;
        bc.entryMinClearSec = 0.02;
        bc.entryStuckSec = 2.0;
        bc.exitDebounceSec = 0.02;
        bc.exitMergeWindowSec = 0.05;
        bc.driftFixSec = 5.0;
        cf.digitalCounter = bc;
        cf.requireShooterReady = true;            // manual path: exits not configured for emptying (NaN debounce)
        cf.transferFullPower = FULL;
        cf.transferLowPower = LOW;
        IntakeTransferController c = new IntakeTransferController(cf);
        c.getBallCounter().setCount(balls);
        return c;
    }

    /** One exit-sensor pass (seen, then clear) with the given fire inputs; returns the count after. */
    private int exitPass(IntakeTransferController c, boolean feed, boolean override, boolean gateOk) {
        for (int k = 0; k < 10; k++) {
            Inputs x = digital(S, k < 5);
            x.feed = feed;
            x.shooterReady = true;
            x.fireOverride = override;
            x.gateConfigured = gateOk;
            step(c, x);
        }
        return c.getCount();
    }

    @Test
    public void exitsCountOnlyWhileTheGateIsOpen() {
        IntakeTransferController c = digitalController(3);
        assertEquals("gate closed (not firing): not counted", 3, exitPass(c, false, false, true));
        assertEquals("firing, gate open: counted", 2, exitPass(c, true, false, true));
        assertEquals("override, gate open: counted", 1, exitPass(c, false, true, true));
    }

    @Test
    public void exitsNotCountedWhenTheGateCannotOpen() {
        IntakeTransferController c = digitalController(3);
        assertEquals(3, exitPass(c, true, false, false));
        assertEquals(3, exitPass(c, false, true, false));
    }
}
