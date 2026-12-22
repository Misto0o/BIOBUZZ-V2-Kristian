package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Utils.Automation.BallCounter;
import org.firstinspires.ftc.teamcode.Utils.Automation.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.Utils.Automation.IntakeTransferController;
import org.firstinspires.ftc.teamcode.Utils.Automation.IntakeTransferController.Config;
import org.firstinspires.ftc.teamcode.Utils.Automation.IntakeTransferController.Inputs;
import org.firstinspires.ftc.teamcode.Utils.Automation.IntakeTransferController.Output;
import org.firstinspires.ftc.teamcode.Utils.Automation.IntakeTransferController.Status;
import org.firstinspires.ftc.teamcode.Utils.Automation.IntakeTransferController.TransferLevel;
import org.firstinspires.ftc.teamcode.Utils.Automation.RobotMode;
import org.firstinspires.ftc.teamcode.Utils.Automation.ShootSequence;
import org.firstinspires.ftc.teamcode.Utils.Automation.UnjamHold;
import org.junit.Test;

/** Unjam (hold Left trigger in V2 TeleOp). Powers and times are arbitrary TEST values, except the 0.2 limit. */
public class UnjamTest {

    private static final double FULL = 0.9, LOW = 0.3, DT = 0.01;
    private static final RobotMode I = RobotMode.INTAKE, S = RobotMode.SHOOT;

    private double t = 0;

    /** The digital path, like V2 TeleOp. */
    private static Config cfg() {
        BallCounter.Config b = new BallCounter.Config();
        b.entryDebounceSec = 0.02;
        b.entryMinClearSec = 0.02;
        b.exitDebounceSec = 0.02;
        b.exitMergeWindowSec = 0.05;
        Config c = new Config();
        c.digitalCounter = b;
        c.requireShooterReady = true;
        c.transferFullPower = FULL;
        c.transferLowPower = LOW;
        return c;
    }

    private static Inputs in(RobotMode m) {
        Inputs x = new Inputs();
        x.mode = m;
        x.gateConfigured = true;
        x.shooterReady = true;
        x.manualIntake = true;
        x.digital.entryAvailable = true;
        x.digital.exitAvailable[0] = true;
        return x;
    }

    private Output step(IntakeTransferController c, Inputs x, boolean unjam) {
        x.unjam = unjam;
        x.nowSec = t;
        t += DT;
        return c.update(x);
    }

    private static void assertUnjam(Output o, RobotMode mode) {
        String m = o.toString();
        assertEquals(m, Status.UNJAM, o.status);
        assertEquals(m, -1, o.intakePower, 0.0);
        assertEquals(m, TransferLevel.REVERSE, o.transferLevel);
        assertEquals(m, -0.2, o.transferPower, 0.0);
        assertEquals(m, GateCommand.CLOSED, o.gate);
        assertFalse(m, o.fireCondition);
        assertEquals(m, mode, o.requestedMode);
    }

    private static void assertSame(Output a, Output b) { assertEquals(a.toString(), b.toString()); }

    @Test
    public void offByDefault() {
        assertFalse(new Inputs().unjam);
    }

    @Test
    public void winsOverEveryOtherInputAndNeverOpensTheGate() {
        for (double full : new double[]{Double.NaN, 0.1, FULL}) {
            for (double empty : new double[]{Double.NaN, 0.05}) { // set = fires without Square
                for (int bits = 0; bits < 128; bits++) {
                    Config cf = cfg();
                    cf.transferFullPower = full;
                    cf.transferLowPower = Double.NaN;
                    cf.emptyDebounceSec = empty;
                    IntakeTransferController c = new IntakeTransferController(cf);
                    RobotMode m = (bits & 1) != 0 ? S : I;
                    Inputs x = in(m);
                    x.feed = (bits & 2) != 0;
                    x.fireOverride = (bits & 4) != 0;
                    x.intakeReverse = (bits & 8) != 0;
                    x.transferReverse = (bits & 16) != 0;
                    x.gateConfigured = (bits & 32) != 0;
                    x.digital.exitSeen[0] = (bits & 64) != 0;
                    for (int k = 0; k < 20; k++) assertUnjam(step(c, x, true), m);
                }
            }
        }
    }

    @Test
    public void releaseGoesBackToIntaking() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Output before = step(c, in(I), false);
        assertEquals(Status.INTAKING, before.status);
        assertUnjam(step(c, in(I), true), I);
        assertSame(before, step(c, in(I), false));
    }

    @Test
    public void releaseGoesBackToFiringOnlyWhileSquareIsHeld() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs fire = in(S);
        fire.feed = true;
        Output before = step(c, fire, false);
        assertEquals(GateCommand.OPEN, before.gate);
        assertEquals(FULL, before.transferPower, 0.0);
        assertUnjam(step(c, fire, true), S);
        assertSame(before, step(c, fire, false));

        assertUnjam(step(c, fire, true), S);
        Output idle = step(c, in(S), false);
        assertEquals(GateCommand.CLOSED, idle.gate);
        assertTrue(idle.transferPower <= LOW);
    }

    @Test
    public void transferWaitsForTheGateAgainAfterAnUnjam() {
        Config cf = cfg();
        cf.transferStartDelaySec = 0.05;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs fire = in(S);
        fire.feed = true;
        for (int k = 0; k < 10; k++) step(c, fire, false);
        assertEquals(TransferLevel.FULL, step(c, fire, false).transferLevel);
        for (int k = 0; k < 10; k++) assertUnjam(step(c, fire, true), S);
        assertEquals(TransferLevel.LOW, step(c, fire, false).transferLevel);
        for (int k = 0; k < 10; k++) step(c, fire, false);
        assertEquals(TransferLevel.FULL, step(c, fire, false).transferLevel);
    }

    @Test
    public void anUnjamIsNotTakenForAnEmptyMagazine() {
        Config cf = cfg();
        cf.emptyDebounceSec = 0.05;
        IntakeTransferController c = new IntakeTransferController(cf);
        c.getBallCounter().setCount(3);
        Inputs top = in(S);
        top.digital.exitSeen[0] = true;
        step(c, top, false);
        step(c, top, true);
        for (int k = 0; k < 10; k++) step(c, in(S), true); // the ball moved back down
        for (int k = 0; k < 20; k++) {
            Output o = step(c, in(S), false);
            assertEquals(o.toString(), Status.WAITING_FOR_EMPTY, o.status);
            assertEquals(3, o.count);
        }
    }

    @Test
    public void aBallPushedOutCountsDown() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        c.getBallCounter().setCount(2);
        for (int k = 0; k < 5; k++) step(c, in(I), true);
        Inputs ball = in(I);
        ball.digital.entryBlocked = true;
        for (int k = 0; k < 5; k++) assertEquals(2, step(c, ball, true).count);
        for (int k = 0; k < 5; k++) step(c, in(I), true);
        assertEquals(1, c.getCount());
    }

    @Test
    public void theShootSequenceIsKept() {
        ShootSequence s = new ShootSequence(0.0);
        s.update(0, false, false, true, true);
        s.update(1, false, false, false, false);
        assertEquals(ShootSequence.State.FIRING, s.update(2, false, false, true, true));
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(s.mode());
        x.feed = true;
        x.unjam = true;
        Automation.CycleResult r = Automation.cycleStep(s.mode(), 2, Double.NaN, Double.NaN, x, c, null, null, null);
        assertEquals(Status.UNJAM, r.intake.status);
        assertEquals("the mode is unchanged, so TeleOp does not end shoot mode", S, r.mode);
    }

    @Test
    public void holdFollowsTheTrigger() {
        UnjamHold h = new UnjamHold();
        assertFalse(h.update(false, false));
        assertTrue(h.update(true, false));
        assertTrue(h.update(true, false));
        assertFalse(h.update(false, false));
    }

    @Test
    public void killStopsItUntilHeldAgain() {
        UnjamHold h = new UnjamHold();
        h.update(false, false);
        assertTrue(h.update(true, false));
        assertFalse(h.update(true, true));
        assertFalse("still held after the kill", h.update(true, false));
        h.update(false, false);
        assertTrue(h.update(true, false));
    }

    @Test
    public void heldThroughStartDoesNotCount() {
        UnjamHold h = new UnjamHold();
        assertFalse(h.update(true, false));
        h.update(false, false);
        assertTrue(h.update(true, false));
    }
}
