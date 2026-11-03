package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.Utils.RawAngleSource;

/**
 * ASSUMES ANALOG, UNVERIFIED: reads an analog absolute encoder as
 * voltage / max voltage * 360 degrees.
 *
 * The V2 turret encoder's sensor type is not confirmed. If it isn't analog, write
 * another RawAngleSource and change the one line in TurretServos.init() that creates this.
 */
public final class AnalogTurretEncoder implements RawAngleSource {

    private final AnalogInput input;

    public AnalogTurretEncoder(AnalogInput input) {
        if (input == null) throw new IllegalArgumentException("input must not be null");
        this.input = input;
    }

    /** Raw encoder angle in degrees (0-360), or NaN if the max voltage is invalid. */
    @Override
    public double readRawDegrees() {
        return voltsToDegrees(input.getVoltage(), input.getMaxVoltage());
    }

    /** volts / maxVolts * 360. NaN if maxVolts is not a positive finite number, or volts is not finite. */
    public static double voltsToDegrees(double volts, double maxVolts) {
        if (Double.isNaN(maxVolts) || Double.isInfinite(maxVolts) || maxVolts <= 0) return Double.NaN;
        if (Double.isNaN(volts) || Double.isInfinite(volts)) return Double.NaN;
        return volts / maxVolts * 360.0;
    }
}
