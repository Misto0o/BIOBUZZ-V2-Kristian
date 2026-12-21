package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic;

// Delays below are arbitrary TEST values, not robot values.
public class GateLogicTest {

    private static final RobotMode I = RobotMode.INTAKE;
    private static final RobotMode S = RobotMode.SHOOT;

    @Test
    public void closedInIntake() {
        GateLogic g = new GateLogic(0, false);
        assertEquals(GateCommand.CLOSED, g.update(I, 0, true));
        assertEquals(GateCommand.CLOSED, g.update(I, 5, true));
        assertFalse(g.isOpen());
    }

    @Test
    public void zeroDelayOpensOnFirstShootLoop() {
        GateLogic g = new GateLogic(0, false);
        g.update(I, 0, false);
        assertEquals(GateCommand.OPEN, g.update(S, 0.02, false));
    }

    @Test
    public void firstEverCallInShootStartsTheDelay() {
        GateLogic g = new GateLogic(0.5, false);
        assertEquals(GateCommand.CLOSED, g.update(S, 10.0, false));
        assertEquals(GateCommand.OPEN, g.update(S, 10.5, false));
    }

    @Test
    public void delayHoldsThenOpens() {
        GateLogic g = new GateLogic(0.5, false);
        g.update(I, 0, false);
        assertEquals(GateCommand.CLOSED, g.update(S, 1.0, false));
        assertEquals(GateCommand.CLOSED, g.update(S, 1.49, false));
        assertEquals(GateCommand.OPEN, g.update(S, 1.5, false));
    }

    @Test
    public void waitsForShooterReadyWhenRequired() {
        GateLogic g = new GateLogic(0, true);
        assertEquals(GateCommand.CLOSED, g.update(S, 0, false));
        assertEquals(GateCommand.CLOSED, g.update(S, 3, false));
        assertEquals(GateCommand.OPEN, g.update(S, 3.1, true));
    }

    @Test
    public void ignoresShooterReadyWhenNotRequired() {
        GateLogic g = new GateLogic(0, false);
        assertEquals(GateCommand.OPEN, g.update(S, 0, false));
    }

    @Test
    public void staysOpenWhenShooterReadyDrops() {
        GateLogic g = new GateLogic(0, true);
        assertEquals(GateCommand.OPEN, g.update(S, 0, true));
        assertEquals(GateCommand.OPEN, g.update(S, 0.1, false));
        assertTrue(g.isOpen());
    }

    @Test
    public void closesImmediatelyOnIntake() {
        GateLogic g = new GateLogic(0, false);
        assertEquals(GateCommand.OPEN, g.update(S, 0, false));
        assertEquals(GateCommand.CLOSED, g.update(I, 0.01, false));
        assertFalse(g.isOpen());
    }

    @Test
    public void reenteringShootRestartsDelay() {
        GateLogic g = new GateLogic(0.5, false);
        g.update(S, 0, false);
        assertEquals(GateCommand.OPEN, g.update(S, 0.6, false));
        g.update(I, 1.0, false);
        assertEquals(GateCommand.CLOSED, g.update(S, 2.0, false));
        assertEquals(GateCommand.CLOSED, g.update(S, 2.4, false));
        assertEquals(GateCommand.OPEN, g.update(S, 2.5, false));
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanDelayThrows() {
        new GateLogic(Double.NaN, false);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeDelayThrows() {
        new GateLogic(-1, false);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullModeThrows() {
        new GateLogic(0, false).update(null, 0, false);
    }
}
