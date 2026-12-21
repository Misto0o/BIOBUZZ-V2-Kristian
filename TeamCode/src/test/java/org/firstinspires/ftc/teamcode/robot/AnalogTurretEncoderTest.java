package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.AnalogTurretEncoder;

// Tests only the pure conversion; no hardware.
public class AnalogTurretEncoderTest {

    private static final double EPS = 1e-9;

    @Test
    public void conversion() {
        assertEquals(0.0, AnalogTurretEncoder.voltsToDegrees(0, 3.3), EPS);
        assertEquals(180.0, AnalogTurretEncoder.voltsToDegrees(1.65, 3.3), EPS);
        assertEquals(360.0, AnalogTurretEncoder.voltsToDegrees(3.3, 3.3), EPS);
    }

    @Test
    public void invalidMaxVoltageGivesNaN() {
        assertTrue(Double.isNaN(AnalogTurretEncoder.voltsToDegrees(1, 0)));
        assertTrue(Double.isNaN(AnalogTurretEncoder.voltsToDegrees(1, -3.3)));
        assertTrue(Double.isNaN(AnalogTurretEncoder.voltsToDegrees(1, Double.NaN)));
    }

    @Test
    public void invalidVoltageGivesNaN() {
        assertTrue(Double.isNaN(AnalogTurretEncoder.voltsToDegrees(Double.NaN, 3.3)));
    }
}
