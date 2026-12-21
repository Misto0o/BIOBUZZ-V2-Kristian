package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic.Status;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic.WedgeState;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.Intake.Wedge;

// Tests only the pure helpers and the placeholder constants (no hardware).
public class WedgeTest {

    @Test
    public void placeholderPositionsAreUnset() {
        assertFalse(Wedge.positionsSet());
        assertEquals(Status.POSITIONS_UNSET, Wedge.outputFor(WedgeState.UP).status);
        assertEquals(Status.POSITIONS_UNSET, Wedge.outputFor(WedgeState.DOWN).status);
        assertEquals(Status.NO_COMMAND_YET, Wedge.outputFor(WedgeState.UNKNOWN).status);
    }

    @Test
    public void notConfiguredBeforeInit() {
        assertFalse(Wedge.INSTANCE.isPresent());
        assertFalse(Wedge.INSTANCE.isConfigured());
        assertTrue(Double.isNaN(Wedge.INSTANCE.getLastLeft()));
    }

    @Test
    public void setPositionsWithoutServosDoesNothing() {
        Wedge.INSTANCE.setPositions(0.3, 0.7);   // no servos: must not throw, nothing recorded
        assertTrue(Double.isNaN(Wedge.INSTANCE.getLastLeft()));
        assertTrue(Double.isNaN(Wedge.INSTANCE.getLastRight()));
        Wedge.INSTANCE.command(null);
    }

    @Test
    public void directionsAreMirrored() {
        assertNotNull(Wedge.LEFT_DIRECTION);
        assertNotEquals(Wedge.LEFT_DIRECTION, Wedge.RIGHT_DIRECTION);
    }

    @Test
    public void firstPressStateIsAPosition() {
        assertNotEquals(WedgeState.UNKNOWN, Wedge.FIRST_PRESS_STATE);
        assertNotNull(Wedge.FIRST_PRESS_STATE);
    }

    @Test
    public void namesAreDistinct() {
        assertNotEquals(Wedge.LEFT_NAME, Wedge.RIGHT_NAME);
    }
}
