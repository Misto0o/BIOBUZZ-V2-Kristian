package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.Gate;

// Tests only the pure position helper; positions are arbitrary TEST values.
public class GateTest {

    @Test
    public void picksOpenOrClosed() {
        assertEquals(0.7, Gate.positionFor(GateCommand.OPEN, 0.7, 0.2), 0.0);
        assertEquals(0.2, Gate.positionFor(GateCommand.CLOSED, 0.7, 0.2), 0.0);
    }

    @Test
    public void nanPositionGivesNaN() {
        assertTrue(Double.isNaN(Gate.positionFor(GateCommand.OPEN, Double.NaN, 0.2)));
        // 12/2026 (intentional, Change B): CLOSED needs only the closed position, so the gate can be
        // held closed (0.0, servos zeroed 12/16) while OPEN_POS is still unset. Was NaN.
        assertEquals(0.2, Gate.positionFor(GateCommand.CLOSED, Double.NaN, 0.2), 0.0);
        assertTrue(Double.isNaN(Gate.positionFor(GateCommand.OPEN, 0.7, Double.NaN)));
        assertTrue(Double.isNaN(Gate.positionFor(GateCommand.CLOSED, 0.7, Double.NaN)));
    }

    @Test
    public void placeholderPositionsAreUnset() {
        assertTrue(Double.isNaN(Gate.positionFor(GateCommand.OPEN, Gate.OPEN_POS, Gate.CLOSED_POS)));
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullCommandThrows() {
        Gate.positionFor(null, 0.7, 0.2);
    }
}
