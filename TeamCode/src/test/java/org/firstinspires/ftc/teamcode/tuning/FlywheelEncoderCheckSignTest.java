package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel;
import org.junit.Test;


/**
 * Flywheel signed speeds: NaN before init, so nobody reads a made-up 0. (The check of the hand-spin test in
 * the deleted V2MechanismTest was removed with that OpMode.)
 */
public class FlywheelEncoderCheckSignTest {

    @Test
    public void signedReadingsAreNaNBeforeInit() {
        // No hardware on a PC: the wrapper was never initialized here, so there is no reading.
        assertTrue(Double.isNaN(Flywheel.INSTANCE.getSignedVelocity1Tps()));
        assertTrue(Double.isNaN(Flywheel.INSTANCE.getSignedVelocity2Tps()));
    }
}
