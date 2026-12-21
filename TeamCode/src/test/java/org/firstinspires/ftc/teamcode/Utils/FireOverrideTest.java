package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Config;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Inputs;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Output;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Status;
import org.junit.Test;

// Stage F5: manual fire override. Thresholds, delays and times are arbitrary TEST values.
public class FireOverrideTest {

    private static final double BALL = 1.0, NO_BALL = 6.0;
    private static final RobotMode I = RobotMode.INTAKE;
    private static final RobotMode S = RobotMode.SHOOT;

    /** Shooter ready required, a gate delay and a transfer start delay: everything that normally waits. */
    private static Config cfg() {
        Config c = new Config();
        c.sensor1ThresholdIn = 2.0;
        c.sensor2ThresholdIn = 2.0;
        c.presentDebounceSec = 0.05;
        c.absentDebounceSec = 0.05;
        c.emptyDebounceSec = 0.3;
        c.gateOpenDelaySec = 1.0;
        c.transferStartDelaySec = 1.0;
        c.requireShooterReady = true;
        return c;
    }

    private static Inputs in(RobotMode m, double t, double s2, boolean override) {
        Inputs x = new Inputs();
        x.mode = m;
        x.nowSec = t;
        x.sensor1DistIn = NO_BALL;
        x.sensor2DistIn = s2;
        x.gateConfigured = true;
        x.fireOverride = override;
        return x;
    }

    private static void assertOut(Output o, Status s, int transfer, GateCommand gate, RobotMode mode) {
        assertEquals(o.toString(), s, o.status);
        assertEquals(o.toString(), transfer, o.transferDir);
        assertEquals(o.toString(), gate, o.gate);
        assertEquals(o.toString(), mode, o.requestedMode);
    }

    @Test
    public void defaultIsOff() {
        assertFalse(new Inputs().fireOverride);
    }

    @Test
    public void overrideFiresWithoutReadyOrDelays() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        assertOut(c.update(in(S, 0, BALL, false)), Status.WAITING_FOR_GATE, 0, GateCommand.CLOSED, S);
        assertOut(c.update(in(S, 0.01, BALL, true)), Status.FIRE_OVERRIDE, 1, GateCommand.OPEN, S);
    }

    @Test
    public void overrideIgnoresSensor2Unconfigured() {
        Config cf = cfg();
        cf.sensor2ThresholdIn = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        assertOut(c.update(in(S, 0, BALL, true)), Status.FIRE_OVERRIDE, 1, GateCommand.OPEN, S);
    }

    @Test
    public void noAutoSwitchWhileHeldThenNormalAfterRelease() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        // Run 3 (R14): a ball at the top on the first loop, so the empty timer can arm later.
        for (double t = 0; t < 1.0; t += 0.01) {
            assertOut(c.update(in(S, t, t == 0 ? BALL : NO_BALL, true)), Status.FIRE_OVERRIDE, 1, GateCommand.OPEN, S);
        }
        // 12/2026 sequence (intentional): released = fire condition ends: the gate CLOSES (was
        // latched OPEN) and the transfer goes back to LOW (was 0) in the same loop.
        assertOut(c.update(in(S, 1.0, NO_BALL, false)), Status.WAITING_FOR_GATE, 1, GateCommand.CLOSED, S);
        // With shooterReady back, the empty timer starts fresh (no instant EMPTIED).
        Inputs x = in(S, 1.01, NO_BALL, false);
        x.shooterReady = true;
        assertOut(c.update(x), Status.WAITING_FOR_EMPTY, 1, GateCommand.OPEN, S); // start delay not repeated
        x = in(S, 1.2, NO_BALL, false);
        x.shooterReady = true;
        assertOut(c.update(x), Status.WAITING_FOR_EMPTY, 1, GateCommand.OPEN, S);
        x = in(S, 1.32, NO_BALL, false);
        x.shooterReady = true;
        assertOut(c.update(x), Status.EMPTIED, 0, GateCommand.CLOSED, I);
    }

    @Test
    public void manualReverseWins() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S, 0, BALL, true);
        x.transferReverse = true;
        // 12/2026 sequence (intentional): reverse still wins for the motors, but the gate
        // follows the fire condition (override held), which reverse is not part of (was CLOSED).
        Output o = c.update(x);
        assertOut(o, Status.MANUAL_REVERSE, -1, GateCommand.OPEN, S);
        assertEquals(0, o.intakePower, 0.0); // transfer reverse alone: intake idle, nothing forward
    }

    @Test
    public void ignoredInIntakeAndCountUnaffected() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        double t = 0;
        for (int b = 0; b < 4; b++) {
            Inputs x = in(I, t, NO_BALL, true);
            x.sensor1DistIn = BALL;
            for (int k = 0; k < 7; k++, t += 0.01) { x.nowSec = t; c.update(x); }
            x.sensor1DistIn = NO_BALL;
            for (int k = 0; k < 7; k++, t += 0.01) { x.nowSec = t; c.update(x); }
        }
        Output o = c.update(in(I, t, NO_BALL, true));
        assertEquals(Status.FULL, o.status);
        assertEquals(4, o.count);
        assertEquals(0, o.intakePower, 0.0);  // 4-ball cap still holds
        assertEquals(GateCommand.CLOSED, o.gate);
    }

    @Test
    public void overrideKeepsManualIntake() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S, 0, BALL, true);
        x.manualIntake = true;
        assertEquals(1, c.update(x).intakePower, 0.0);
    }

    @Test
    public void intakeClosesTheLatchedGate() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        c.update(in(S, 0, BALL, true));
        assertOut(c.update(in(I, 0.01, NO_BALL, false)), Status.INTAKING, 1, GateCommand.CLOSED, I);
    }

    @Test
    public void overrideWithGateUnconfiguredStillRunsTransfer() {
        // 12/2026 sequence (intentional): the gate interlock. With the gate unconfigured (open
        // position unset or servo missing) the override can no longer open it (output was OPEN) and
        // the transfer is capped at LOW instead of running full. Firing is blocked until the open
        // position is set. The test name is kept; "runs" now means LOW only.
        Config cf = cfg();
        cf.transferFullPower = 0.9;
        cf.transferLowPower = 0.2;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S, 0, BALL, true);
        x.gateConfigured = false;
        Output o = c.update(x);
        assertOut(o, Status.FIRE_OVERRIDE, 1, GateCommand.CLOSED, S);
        assertEquals(0.2, o.transferPower, 0.0);
        x = in(S, 0.01, BALL, false);
        x.gateConfigured = false;
        // Released: never went FULL this session, so back to STOP; shooterReady still unset.
        assertOut(c.update(x), Status.WAITING_FOR_GATE, 0, GateCommand.CLOSED, S);
    }

    @Test
    public void gateLogicForceOpenOnlyInShoot() {
        GateLogic g = new GateLogic(5.0, true);
        assertFalse(g.forceOpen());                 // no update yet
        g.update(I, 0, false);
        assertFalse(g.forceOpen());                 // INTAKE
        g.update(S, 0.01, false);
        assertTrue(g.forceOpen());
        assertEquals(GateCommand.OPEN, g.update(S, 0.02, false)); // latched
        assertEquals(GateCommand.CLOSED, g.update(I, 0.03, false));
    }
}
