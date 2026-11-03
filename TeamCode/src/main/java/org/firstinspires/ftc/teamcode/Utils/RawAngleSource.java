package org.firstinspires.ftc.teamcode.Utils;

/**
 * A raw absolute-encoder reading in degrees (0-360), from any kind of sensor.
 * Keeps the turret math hardware-free: the hardware wrapper implements this for
 * whatever the V2 encoder turns out to be (sensor type UNVERIFIED).
 */
public interface RawAngleSource {
    /** Raw encoder angle in degrees, 0-360. Return NaN if the reading is unavailable. */
    double readRawDegrees();
}
