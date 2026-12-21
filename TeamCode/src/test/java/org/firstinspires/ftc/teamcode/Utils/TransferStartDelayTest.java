package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Config;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Inputs;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Output;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Status;
import org.junit.Test;

// Stage F Part 1(c): transfer start delay. Thresholds, delays and times are arbitrary TEST values.
// Times are kept off the delay boundaries (floating point).
public class TransferStartDelayTest {

    private static final double BALL = 1.0;
    private static final RobotMode I = RobotMode.INTAKE;
    private static final RobotMode S = RobotMode.SHOOT;

    private static Config cfg(double delay) {
        Config c = new Config();
        c.sensor1ThresholdIn = 2.0;
        c.sensor2ThresholdIn = 2.0;
        c.presentDebounceSec = 0.05;
        c.absentDebounceSec = 0.05;
        c.emptyDebounceSec = 0.3;
        c.transferStartDelaySec = delay;
        return c;
    }

    /** SHOOT with a ball still at sensor 2 (so the transfer would run). */
    private static Inputs shoot(double t) {
        Inputs x = new Inputs();
        x.mode = S;
        x.nowSec = t;
        x.sensor1DistIn = 6.0;
        x.sensor2DistIn = BALL;
        x.gateConfigured = true;
        return x;
    }

    private static void assertTransfer(Output o, int dir, Status s) {
        assertEquals(o.toString(), dir, o.transferDir);
        assertEquals(o.toString(), s, o.status);
    }

    @Test
    public void defaultIsZero() {
        assertEquals(0.0, new Config().transferStartDelaySec, 0.0);
    }

    @Test
    public void zeroDelayStartsWithGate() {
        IntakeTransferController c = new IntakeTransferController(cfg(0));
        assertTransfer(c.update(shoot(0)), 1, Status.WAITING_FOR_EMPTY);
    }

    @Test
    public void transferHeldForDelayAfterGateOpens() {
        IntakeTransferController c = new IntakeTransferController(cfg(0.5));
        assertTransfer(c.update(shoot(1.0)), 0, Status.WAITING_FOR_GATE);  // gate opens here
        assertTransfer(c.update(shoot(1.3)), 0, Status.WAITING_FOR_GATE);
        assertTransfer(c.update(shoot(1.51)), 1, Status.WAITING_FOR_EMPTY);
    }

    @Test
    public void delayCountsFromGateOpeningNotShootEntry() {
        Config cf = cfg(0.5);
        cf.gateOpenDelaySec = 1.0;
        IntakeTransferController c = new IntakeTransferController(cf);
        assertTransfer(c.update(shoot(0)), 0, Status.WAITING_FOR_GATE);      // gate closed
        assertTransfer(c.update(shoot(1.01)), 0, Status.WAITING_FOR_GATE);   // gate opens
        assertTransfer(c.update(shoot(1.4)), 0, Status.WAITING_FOR_GATE);
        assertTransfer(c.update(shoot(1.52)), 1, Status.WAITING_FOR_EMPTY);
    }

    @Test
    public void ignoredWhenGateNotConfigured() {
        IntakeTransferController c = new IntakeTransferController(cfg(0.5));
        Inputs x = shoot(0);
        x.gateConfigured = false;
        assertTransfer(c.update(x), 1, Status.GATE_UNCONFIGURED);
    }

    @Test
    public void ignoredWhenTransferDoesNotWaitForGate() {
        Config cf = cfg(0.5);
        cf.transferWaitsForGate = false;
        IntakeTransferController c = new IntakeTransferController(cf);
        assertTransfer(c.update(shoot(0)), 1, Status.WAITING_FOR_EMPTY);
    }

    @Test
    public void reenteringShootRestartsDelay() {
        IntakeTransferController c = new IntakeTransferController(cfg(0.5));
        c.update(shoot(0));
        assertTransfer(c.update(shoot(0.51)), 1, Status.WAITING_FOR_EMPTY);
        Inputs in = shoot(1.0);
        in.mode = I;
        c.update(in);
        assertTransfer(c.update(shoot(2.0)), 0, Status.WAITING_FOR_GATE);
        assertTransfer(c.update(shoot(2.3)), 0, Status.WAITING_FOR_GATE);
        assertTransfer(c.update(shoot(2.51)), 1, Status.WAITING_FOR_EMPTY);
    }

    @Test
    public void notRepeatedWhenShooterReadyDropsAndReturns() {
        Config cf = cfg(0.5);
        cf.requireShooterReady = true;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = shoot(0);
        x.shooterReady = true;
        assertTransfer(c.update(x), 0, Status.WAITING_FOR_GATE);  // gate opens
        x = shoot(0.51);
        x.shooterReady = true;
        assertTransfer(c.update(x), 1, Status.WAITING_FOR_EMPTY);
        x = shoot(0.6);
        x.shooterReady = false;                                    // ready drops: fire condition ends
        // 12/2026 sequence (intentional): back to LOW (dir +1, was 0) with the gate CLOSED.
        Output o = c.update(x);
        assertTransfer(o, 1, Status.WAITING_FOR_GATE);
        assertEquals(IntakeTransferController.TransferLevel.LOW, o.transferLevel);
        assertEquals(org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand.CLOSED, o.gate);
        x = shoot(0.61);
        x.shooterReady = true;                                     // ready back: no new delay
        assertTransfer(c.update(x), 1, Status.WAITING_FOR_EMPTY);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanDelayThrows() {
        new IntakeTransferController(cfg(Double.NaN));
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeDelayThrows() {
        new IntakeTransferController(cfg(-0.1));
    }
}
