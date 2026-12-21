package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic.Output;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic.Status;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic.WedgeState;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic.WedgeToggle;
import org.junit.Test;

import java.util.List;

// Positions below are arbitrary TEST values, not tuned robot values.
public class WedgeLogicTest {

    private static final double EPS = 1e-9;
    private static final double NAN = Double.NaN;

    // ── WedgeToggle ─────────────────────────────────────────────────────────

    @Test
    public void startsUnknown() {
        assertEquals(WedgeState.UNKNOWN, new WedgeToggle(WedgeState.DOWN).getState());
    }

    @Test
    public void pressesBeforeStartIgnored() {
        WedgeToggle t = new WedgeToggle(WedgeState.DOWN);
        t.update(true, false);
        t.update(false, false);
        t.update(true, false);
        assertEquals(WedgeState.UNKNOWN, t.getState());
    }

    @Test
    public void pressHeldThroughStartDoesNotCount() {
        WedgeToggle t = new WedgeToggle(WedgeState.DOWN);
        t.update(true, false);
        assertEquals(WedgeState.UNKNOWN, t.update(true, true));
        t.update(false, true);
        assertEquals(WedgeState.DOWN, t.update(true, true));
    }

    @Test
    public void firstPressGoesToFirstPressStateThenFlips() {
        WedgeToggle t = new WedgeToggle(WedgeState.DOWN);
        assertEquals(WedgeState.DOWN, t.update(true, true));
        assertEquals(WedgeState.DOWN, t.update(true, true));   // held: no repeat
        t.update(false, true);
        assertEquals(WedgeState.UP, t.update(true, true));
        t.update(false, true);
        assertEquals(WedgeState.DOWN, t.update(true, true));

        WedgeToggle u = new WedgeToggle(WedgeState.UP);
        assertEquals(WedgeState.UP, u.update(true, true));
    }

    @Test(expected = IllegalArgumentException.class)
    public void firstPressStateCannotBeUnknown() {
        new WedgeToggle(WedgeState.UNKNOWN);
    }

    @Test(expected = IllegalArgumentException.class)
    public void firstPressStateCannotBeNull() {
        new WedgeToggle(null);
    }

    // ── outputFor ───────────────────────────────────────────────────────────

    @Test
    public void unknownSendsNothing() {
        Output o = WedgeLogic.outputFor(WedgeState.UNKNOWN, 0.1, 0.9, 0.2, 0.8);
        assertEquals(Status.NO_COMMAND_YET, o.status);
        assertFalse(o.shouldSend());
        assertTrue(Double.isNaN(o.leftPos));
        assertTrue(Double.isNaN(o.rightPos));
    }

    @Test
    public void picksPairForState() {
        Output up = WedgeLogic.outputFor(WedgeState.UP, 0.1, 0.9, 0.2, 0.8);
        assertEquals(Status.OK, up.status);
        assertTrue(up.shouldSend());
        assertEquals(0.1, up.leftPos, EPS);
        assertEquals(0.2, up.rightPos, EPS);
        Output down = WedgeLogic.outputFor(WedgeState.DOWN, 0.1, 0.9, 0.2, 0.8);
        assertEquals(0.9, down.leftPos, EPS);
        assertEquals(0.8, down.rightPos, EPS);
        assertEquals(WedgeState.DOWN, down.state);
    }

    @Test
    public void nanForEitherServoSendsNeither() {
        Output o = WedgeLogic.outputFor(WedgeState.UP, 0.1, 0.9, NAN, 0.8);
        assertEquals(Status.POSITIONS_UNSET, o.status);
        assertTrue(Double.isNaN(o.leftPos));                // never one side only
        assertTrue(Double.isNaN(o.rightPos));
        assertEquals(Status.POSITIONS_UNSET, WedgeLogic.outputFor(WedgeState.DOWN, 0.1, NAN, 0.2, 0.8).status);
        // The other state's NaN doesn't matter.
        assertEquals(Status.OK, WedgeLogic.outputFor(WedgeState.UP, 0.1, NAN, 0.2, NAN).status);
        assertEquals(Status.POSITIONS_UNSET, WedgeLogic.outputFor(WedgeState.UP, NAN, NAN, NAN, NAN).status);
    }

    @Test
    public void outOfRangeIsInvalid() {
        assertEquals(Status.POSITIONS_INVALID, WedgeLogic.outputFor(WedgeState.UP, 1.1, 0.9, 0.2, 0.8).status);
        assertEquals(Status.POSITIONS_INVALID, WedgeLogic.outputFor(WedgeState.UP, 0.1, 0.9, -0.1, 0.8).status);
        assertEquals(Status.POSITIONS_INVALID,
                WedgeLogic.outputFor(WedgeState.DOWN, 0.1, Double.POSITIVE_INFINITY, 0.2, 0.8).status);
        Output o = WedgeLogic.outputFor(WedgeState.UP, 0.0, 1.0, 1.0, 0.0);  // edges are valid
        assertEquals(Status.OK, o.status);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullStateThrows() {
        WedgeLogic.outputFor(null, 0.1, 0.9, 0.2, 0.8);
    }

    // ── Tuning helpers ──────────────────────────────────────────────────────

    @Test
    public void stepMovesAndClamps() {
        assertEquals(0.51, WedgeLogic.step(0.5, 0.01, 1), EPS);
        assertEquals(0.49, WedgeLogic.step(0.5, 0.01, -1), EPS);
        assertEquals(1.0, WedgeLogic.step(0.995, 0.01, 1), EPS);
        assertEquals(0.0, WedgeLogic.step(0.005, 0.01, -1), EPS);
        assertEquals(0.5, WedgeLogic.step(0.5, 0.01, 0), EPS);
        assertEquals(0.5, WedgeLogic.step(0.5, NAN, 1), EPS);
        assertEquals(0.5, WedgeLogic.step(0.5, -0.01, 1), EPS);
        assertTrue(Double.isNaN(WedgeLogic.step(NAN, 0.01, 1)));
        double v = 0.5;
        for (int i = 0; i < 10; i++) v = WedgeLogic.step(v, 0.01, 1);
        assertEquals(0.6, v, 0.0);                           // no float noise
    }

    @Test
    public void trimStepsAndClamps() {
        assertEquals(0.01, WedgeLogic.stepTrim(0, 0.01, 1, 0.05), EPS);
        assertEquals(-0.05, WedgeLogic.stepTrim(-0.05, 0.01, -1, 0.05), EPS);
        assertEquals(0.05, WedgeLogic.stepTrim(0.045, 0.01, 1, 0.05), EPS);
        assertEquals(0.02, WedgeLogic.stepTrim(0.02, 0.01, 1, NAN), EPS);
        assertEquals(0.02, WedgeLogic.stepTrim(0.02, NAN, 1, 0.05), EPS);
    }

    @Test
    public void trimmedClamps() {
        assertEquals(0.53, WedgeLogic.trimmed(0.5, 0.03), EPS);
        assertEquals(1.0, WedgeLogic.trimmed(0.99, 0.05), EPS);
        assertEquals(0.0, WedgeLogic.trimmed(0.01, -0.05), EPS);
        assertTrue(Double.isNaN(WedgeLogic.trimmed(NAN, 0)));
        assertTrue(Double.isNaN(WedgeLogic.trimmed(0.5, NAN)));
    }

    @Test
    public void validPosition() {
        assertTrue(WedgeLogic.validPosition(0));
        assertTrue(WedgeLogic.validPosition(1));
        assertFalse(WedgeLogic.validPosition(NAN));
        assertFalse(WedgeLogic.validPosition(1.0001));
        assertFalse(WedgeLogic.validPosition(-0.0001));
    }

    @Test
    public void pasteLines() {
        List<String> l = WedgeLogic.pasteLines(0.12, NAN, 0.5, 1.0);
        assertTrue(l.contains("public static final double LEFT_UP = 0.120;"));
        assertTrue(l.contains("public static final double LEFT_DOWN = Double.NaN;"));
        assertTrue(l.contains("public static final double RIGHT_UP = 0.500;"));
        assertTrue(l.contains("public static final double RIGHT_DOWN = 1.000;"));
    }
}
