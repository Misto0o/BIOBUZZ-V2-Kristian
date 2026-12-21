package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.TransferMotor;

// Tests only the pure power helper; powers are arbitrary TEST values.
public class TransferMotorTest {

    @Test
    public void scalesByDirection() {
        assertEquals(0.8, TransferMotor.powerFor(1, 0.8), 0.0);
        assertEquals(-0.8, TransferMotor.powerFor(-1, 0.8), 0.0);
        assertEquals(0.0, TransferMotor.powerFor(0, 0.8), 0.0);
    }

    @Test
    public void nanPowerSendsZero() {
        assertEquals(0.0, TransferMotor.powerFor(1, Double.NaN), 0.0);
        assertEquals(0.0, TransferMotor.powerFor(-1, Double.NaN), 0.0);
    }

    @Test
    public void placeholderPowerSendsZero() {
        assertEquals(0.0, TransferMotor.powerFor(1, TransferMotor.POWER), 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void badDirThrows() {
        TransferMotor.powerFor(2, 0.5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void powerAboveOneThrows() {
        TransferMotor.powerFor(1, 1.5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativePowerThrows() {
        TransferMotor.powerFor(1, -0.5);
    }
}
