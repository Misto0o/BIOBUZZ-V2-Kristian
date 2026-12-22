package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.Utils.Automation.GateLogic.GateCommand;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.Transfer;

// Tests only the pure power helper; powers are arbitrary TEST values.
public class TransferTest {

    @Test
    public void scalesByDirection() {
        assertEquals(0.8, Transfer.powerFor(1, 0.8), 0.0);
        assertEquals(-0.8, Transfer.powerFor(-1, 0.8), 0.0);
        assertEquals(0.0, Transfer.powerFor(0, 0.8), 0.0);
    }

    @Test
    public void nanPowerSendsZero() {
        assertEquals(0.0, Transfer.powerFor(1, Double.NaN), 0.0);
        assertEquals(0.0, Transfer.powerFor(-1, Double.NaN), 0.0);
    }

    @Test
    public void placeholderPowerSendsZero() {
        assertEquals(0.0, Transfer.powerFor(1, Transfer.POWER), 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void badDirThrows() {
        Transfer.powerFor(2, 0.5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void powerAboveOneThrows() {
        Transfer.powerFor(1, 1.5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativePowerThrows() {
        Transfer.powerFor(1, -0.5);
    }

    // ── manual (Tune: V2 Lower Body): capped unless the gate is open ──

    @Test
    public void manualIsCappedUnlessTheGateIsOpen() {
        assertEquals(0.2, Transfer.MANUAL_CAP, 0.0);
        assertEquals(0.2, Transfer.manualPower(1.0, GateCommand.CLOSED), 0.0);
        assertEquals("reverse is capped too", -0.2, Transfer.manualPower(-1.0, GateCommand.CLOSED), 0.0);
        assertEquals("unknown gate = closed", 0.2, Transfer.manualPower(1.0, null), 0.0);
        assertEquals("below the cap is unchanged", 0.1, Transfer.manualPower(0.1, GateCommand.CLOSED), 0.0);
        assertEquals(0.9, Transfer.manualPower(0.9, GateCommand.OPEN), 0.0);
        assertEquals(-0.9, Transfer.manualPower(-0.9, GateCommand.OPEN), 0.0);
        assertEquals("NaN = 0", 0.0, Transfer.manualPower(Double.NaN, GateCommand.OPEN), 0.0);
    }
}
