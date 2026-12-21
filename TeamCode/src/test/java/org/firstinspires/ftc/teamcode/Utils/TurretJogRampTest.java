package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.JogRamp;
import org.junit.Test;

// Powers, rates and deadbands below are arbitrary TEST values, not tuned robot values.
public class TurretJogRampTest {

    private static final double EPS = 1e-9;
    private static final double NAN = Double.NaN;

    @Test
    public void settingsValidation() {
        assertTrue(JogRamp.settingsValid(0.2, 1.0, 0.05));
        assertTrue(JogRamp.settingsValid(1.0, 1.0, 0.0));
        assertFalse(JogRamp.settingsValid(NAN, 1.0, 0.05));
        assertFalse(JogRamp.settingsValid(0.0, 1.0, 0.05));
        assertFalse(JogRamp.settingsValid(1.1, 1.0, 0.05));
        assertFalse(JogRamp.settingsValid(0.2, NAN, 0.05));
        assertFalse(JogRamp.settingsValid(0.2, 0.0, 0.05));
        assertFalse(JogRamp.settingsValid(0.2, 1.0, NAN));
        assertFalse(JogRamp.settingsValid(0.2, 1.0, -0.1));
        assertFalse(JogRamp.settingsValid(0.2, 1.0, 1.0));
    }

    @Test
    public void invalidSettingsGiveZeroAndReset() {
        JogRamp r = new JogRamp();
        r.update(1, 0.2, 10, 0.05, 1.0);
        assertEquals(0.2, r.getCurrent(), EPS);
        assertEquals(0.0, r.update(1, NAN, 10, 0.05, 0.02), EPS);
        assertEquals(0.0, r.getCurrent(), EPS);
        assertEquals(0.0, r.update(NAN, 0.2, 10, 0.05, 0.02), EPS);
    }

    @Test
    public void rampsUpSlowly() {
        JogRamp r = new JogRamp();
        assertEquals(0.02, r.update(1, 0.2, 1.0, 0.05, 0.02), EPS);
        assertEquals(0.04, r.update(1, 0.2, 1.0, 0.05, 0.02), EPS);
        for (int i = 0; i < 100; i++) r.update(1, 0.2, 1.0, 0.05, 0.02);
        assertEquals(0.2, r.getCurrent(), EPS);   // capped at maxJogPower
    }

    @Test
    public void noRiseWithZeroOrBadDt() {
        JogRamp r = new JogRamp();
        assertEquals(0.0, r.update(1, 0.2, 1.0, 0.05, 0.0), EPS);
        assertEquals(0.0, r.update(1, 0.2, 1.0, 0.05, NAN), EPS);
    }

    @Test
    public void releaseDropsInstantly() {
        JogRamp r = new JogRamp();
        for (int i = 0; i < 100; i++) r.update(1, 0.2, 1.0, 0.05, 0.02);
        assertEquals(0.0, r.update(0, 0.2, 1.0, 0.05, 0.02), EPS);
        r.update(1, 0.2, 10, 0.05, 1.0);
        assertEquals(0.0, r.update(0.04, 0.2, 1.0, 0.05, 0.02), EPS); // inside deadband
    }

    @Test
    public void smallerStickDropsInstantly() {
        JogRamp r = new JogRamp();
        r.update(1, 0.2, 10, 0.05, 1.0);
        assertEquals(0.1, r.update(0.5, 0.2, 1.0, 0.05, 0.02), EPS);
    }

    @Test
    public void reversalGoesThroughZeroThenRamps() {
        JogRamp r = new JogRamp();
        r.update(1, 0.2, 10, 0.05, 1.0);
        assertEquals(-0.02, r.update(-1, 0.2, 1.0, 0.05, 0.02), EPS);
    }

    @Test
    public void stickClampedToOne() {
        JogRamp r = new JogRamp();
        assertEquals(0.2, r.update(5, 0.2, 10, 0.05, 1.0), EPS);
        r.reset();
        assertEquals(0.0, r.getCurrent(), EPS);
    }
}
