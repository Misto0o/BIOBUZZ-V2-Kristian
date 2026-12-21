package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.BallSensors;

import java.util.Locale;

/**
 * TUNING ONLY. One-time I2C setup of the Brushland Labs Color Rangefinder exit sensors (ball-count
 * rework). Compiles; NOT verified on hardware. No drivetrain, no mechanisms: only the sensors.
 *
 * Procedure (see tuning/README): plug ONE sensor into an I2C port, configure it there as a
 * "REV Color Sensor V3" named exitSensor1..exitSensor4 (default address 0x52, so one sensor per I2C
 * bus), run this OpMode, set PIN0_MAX_DISTANCE_MM on Dashboard from the live distance reading, press
 * Cross to write. The sensor keeps its setup; then move its cable to a DIGITAL port and configure
 * that port's Pin 0 channel as a Digital Device with the same name. Holding the sensor's reset
 * button returns it to I2C mode (and its address to 0x52).
 *
 * NOTHING IS WRITTEN AUTOMATICALLY. Writes happen only on a button press, and every write is
 * printed (register and bytes). Reading the distance over I2C (7 ms a read) is fine here; the
 * robot code never does it.
 *
 * Controls (gamepad 1):
 *   Dpad left / right  select the sensor (only names found as REV Color Sensor V3)
 *   Cross              write Pin 0 = DIGITAL, DISTANCE from 0 to PIN0_MAX_DISTANCE_MM (NaN = refused)
 *   Pin 1 is unused for now and is never written.
 */
@Config
@TeleOp(name = "Tune: V2 Exit Sensor Setup", group = "Tuning")
public class V2ExitSensorSetup extends LinearOpMode {

    /** Pin 0 "ball present" when the distance is at or below this, mm. UNVERIFIED; NaN = nothing written. */
    public static double PIN0_MAX_DISTANCE_MM = Double.NaN;

    @Override
    public void runOpMode() {
        int n = BallSensors.EXIT_COUNT;
        ColorRangefinder[] crf = new ColorRangefinder[n];
        String[] err = new String[n];
        for (int i = 0; i < n; i++) {
            err[i] = "";
            try {
                crf[i] = new ColorRangefinder(hardwareMap.get(RevColorSensorV3.class, BallSensors.EXIT_NAMES[i]));
            } catch (RuntimeException e) {
                err[i] = String.valueOf(e.getMessage());
            }
        }
        int sel = 0;
        for (int i = 0; i < n; i++) if (crf[i] != null) { sel = i; break; }
        String lastWrite = "nothing written yet";
        boolean lastLeft = false, lastRight = false, lastCross = false;

        while (!isStopRequested()) {
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right, cross = gamepad1.cross;
            if (left && !lastLeft) sel = (sel + n - 1) % n;
            if (right && !lastRight) sel = (sel + 1) % n;
            if (cross && !lastCross) {
                lastWrite = write(crf[sel], BallSensors.EXIT_NAMES[sel], PIN0_MAX_DISTANCE_MM);
            }
            lastLeft = left;
            lastRight = right;
            lastCross = cross;

            telemetry.addLine("TUNING ONLY - sensors only, nothing moves. Docs: https://docs.brushlandlabs.com");
            telemetry.addLine("Dpad L/R: select   Cross: write Pin 0 distance threshold (only on press)");
            telemetry.addData("PIN0_MAX_DISTANCE_MM (Dashboard)", Double.isNaN(PIN0_MAX_DISTANCE_MM)
                    ? "NaN = unset, Cross does nothing" : String.format(Locale.US, "%.1f mm", PIN0_MAX_DISTANCE_MM));
            for (int i = 0; i < n; i++) {
                String mark = i == sel ? ">> " : "   ";
                String name = BallSensors.EXIT_NAMES[i];
                if (crf[i] == null) {
                    telemetry.addData(mark + name, "not found as REV Color Sensor V3 on I2C");
                    continue;
                }
                String dist;
                try {
                    dist = String.format(Locale.US, "%.1f mm (sensor's own reading, I2C)", crf[i].readDistance());
                } catch (RuntimeException e) {
                    dist = "read failed: " + e.getMessage();
                }
                telemetry.addData(mark + name, dist);
            }
            telemetry.addData("Last write", lastWrite);
            telemetry.addLine("After writing: move the cable to a DIGITAL port; hold the sensor's reset button to return to I2C mode.");
            telemetry.update();
        }
    }

    /** Validates, writes once, and returns exactly what was written (or why nothing was). */
    static String write(ColorRangefinder c, String name, double maxMm) {
        if (c == null) return "REFUSED: " + name + " not found on I2C";
        if (Double.isNaN(maxMm)) return "REFUSED: PIN0_MAX_DISTANCE_MM is NaN (unset)";
        // Helper: distance bounds are 0-100 mm.
        if (!(maxMm > 0 && maxMm <= 100)) return "REFUSED: PIN0_MAX_DISTANCE_MM must be > 0 and <= 100 mm, got " + maxMm;
        try {
            c.setPin0Digital(ColorRangefinder.DigitalMode.DISTANCE, 0, maxMm);
            return name + ": " + c.getLastWrite() + " (Pin 0 DISTANCE 0.." + maxMm + " mm)";
        } catch (RuntimeException e) {
            return "WRITE FAILED on " + name + ": " + e.getMessage();
        }
    }
}

/**
 * Helper class for configuring the Brushland Labs Color Rangefinder.
 * Online documentation: <a href="https://docs.brushlandlabs.com">https://docs.brushlandlabs.com</a>
 *
 * Ported from the team-provided ConfigureColorRangefinder file (credit: its authors; register map and
 * conversions from the Brushland docs). Changes from that file: package-private class here, and
 * every I2C write is recorded in getLastWrite() so the setup OpMode can print it. The example OpMode
 * from that file (which wrote color thresholds automatically after Start) is NOT ported.
 */
class ColorRangefinder {
    private final I2cDeviceSynchSimple i2c;
    private String lastWrite = "none";

    public ColorRangefinder(RevColorSensorV3 emulator) {
        this.i2c = emulator.getDeviceClient();
        this.i2c.enableWriteCoalescing(true);
    }

    /** The last register write: "reg 0xNN <- [b0, b1, ...]". */
    public String getLastWrite() { return lastWrite; }

    private void record(int reg, byte[] data) {
        StringBuilder b = new StringBuilder(String.format(Locale.US, "reg 0x%02X <- [", reg & 0xFF));
        for (int k = 0; k < data.length; k++) {
            if (k > 0) b.append(", ");
            b.append(String.format(Locale.US, "0x%02X", data[k] & 0xFF));
        }
        lastWrite = b.append(']').toString();
    }

    private void write(byte reg, byte[] data) {
        i2c.write(reg, data);
        record(reg, data);
    }

    private void write8(byte reg, int value) {
        i2c.write8(reg, value);
        record(reg, new byte[]{(byte) value});
    }

    /**
     * Configure Pin 0 to be in digital mode, and add a threshold.
     * Multiple thresholds can be added to the same pin by calling this function repeatedly.
     * For colors, bounds should be from 0-255, and for distance, bounds should be from 0-100 (mm).
     */
    public void setPin0Digital(DigitalMode digitalMode, double lowerBound, double higherBound) {
        setDigital(PinNum.PIN0, digitalMode, lowerBound, higherBound);
    }

    /**
     * Configure Pin 1 to be in digital mode, and add a threshold.
     * Multiple thresholds can be added to the same pin by calling this function repeatedly.
     * For colors, bounds should be from 0-255, and for distance, bounds should be from 0-100 (mm).
     */
    public void setPin1Digital(DigitalMode digitalMode, double lowerBound, double higherBound) {
        setDigital(PinNum.PIN1, digitalMode, lowerBound, higherBound);
    }

    /**
     * Sets the maximum distance (in millimeters) within which an object must be located for Pin 0's thresholds to trigger.
     * This is most useful when we want to know if an object is both close and the correct color.
     */
    public void setPin0DigitalMaxDistance(DigitalMode digitalMode, double mmRequirement) {
        setPin0Digital(digitalMode, mmRequirement, mmRequirement);
    }

    /**
     * Sets the maximum distance (in millimeters) within which an object must be located for Pin 1's thresholds to trigger.
     * This is most useful when we want to know if an object is both close and the correct color.
     */
    public void setPin1DigitalMaxDistance(DigitalMode digitalMode, double mmRequirement) {
        setPin1Digital(digitalMode, mmRequirement, mmRequirement);
    }

    /**
     * Invert the hue value before thresholding it, meaning that the colors become their opposite.
     * This is useful if we want to threshold red; instead of having two thresholds we would invert
     * the color and look for blue.
     */
    public void setPin0InvertHue() {
        setPin0DigitalMaxDistance(DigitalMode.HSV, 200);
    }

    /**
     * Invert the hue value before thresholding it, meaning that the colors become their opposite.
     * This is useful if we want to threshold red; instead of having two thresholds we would invert
     * the color and look for blue.
     */
    public void setPin1InvertHue() {
        setPin1DigitalMaxDistance(DigitalMode.HSV, 200);
    }

    /**
     * The denominator is what the raw sensor readings will be divided by before being scaled to 12-bit analog.
     * For the full range of that channel, leave the denominator as 65535 for colors or 100 for distance.
     * Smaller values will clip off higher ranges of the data in exchange for higher resolution within a lower range.
     */
    public void setPin0Analog(AnalogMode analogMode, int denominator) {
        byte denom0 = (byte) (denominator & 0xFF);
        byte denom1 = (byte) ((denominator & 0xFF00) >> 8);
        write(PinNum.PIN0.modeAddress, new byte[]{analogMode.value, denom0, denom1});
    }

    /**
     * Configure Pin 0 as analog output of one of the six data channels.
     * To read analog, make sure the physical switch on the sensor is flipped away from the
     * connector side.
     */
    public void setPin0Analog(AnalogMode analogMode) {
        setPin0Analog(analogMode, analogMode == AnalogMode.DISTANCE ? 100 : 0xFFFF);
    }

    public float[] getCalibration() {
        java.nio.ByteBuffer bytes =
                java.nio.ByteBuffer.wrap(i2c.read(CALIB_A_VAL_0, 16)).order(java.nio.ByteOrder.LITTLE_ENDIAN);
        return new float[]{bytes.getFloat(), bytes.getFloat(), bytes.getFloat(), bytes.getFloat()};
    }

    /**
     * Save a brightness value of the LED to the sensor.
     *
     * @param value brightness between 0-255
     */
    public void setLedBrightness(int value) {
        write8(LED_BRIGHTNESS, value);
    }

    /**
     * Change the I2C address at which the sensor will be found. The address can be reset to the
     * default of 0x52 by holding the reset button.
     *
     * @param value new I2C address from 1 to 127
     */
    public void setI2cAddress(int value) {
        write8(I2C_ADDRESS_REG, value << 1);
    }

    /**
     * Read distance via I2C
     * @return distance in millimeters
     */
    public double readDistance() {
        java.nio.ByteBuffer bytes =
                java.nio.ByteBuffer.wrap(i2c.read(PS_DISTANCE_0, 4)).order(java.nio.ByteOrder.LITTLE_ENDIAN);
        return bytes.getFloat();
    }

    private void setDigital(
            PinNum pinNum,
            DigitalMode digitalMode,
            double lowerBound,
            double higherBound
    ) {
        int lo, hi;
        if (lowerBound == higherBound) {
            lo = (int) lowerBound;
            hi = (int) higherBound;
        } else if (digitalMode.value <= DigitalMode.HSV.value) { // color value 0-255
            lo = (int) Math.round(lowerBound / 255.0 * 65535);
            hi = (int) Math.round(higherBound / 255.0 * 65535);
        } else { // distance in mm
            float[] calib = getCalibration();
            if (lowerBound < .5) hi = 2048;
            else hi = rawFromDistance(calib[0], calib[1], calib[2], calib[3], lowerBound);
            lo = rawFromDistance(calib[0], calib[1], calib[2], calib[3], higherBound);
        }

        byte lo0 = (byte) (lo & 0xFF);
        byte lo1 = (byte) ((lo & 0xFF00) >> 8);
        byte hi0 = (byte) (hi & 0xFF);
        byte hi1 = (byte) ((hi & 0xFF00) >> 8);
        write(pinNum.modeAddress, new byte[]{digitalMode.value, lo0, lo1, hi0, hi1});
        try {
            Thread.sleep(25);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }
    }

    private double root(double n, double v) {
        double val = Math.pow(v, 1.0 / Math.abs(n));
        if (n < 0) val = 1.0 / val;
        return val;
    }

    private int rawFromDistance(float a, float b, float c, float x0, double mm) {
        return (int) (root(b, (mm - c) / a) + x0);
    }

    private enum PinNum {
        PIN0(0x28), PIN1(0x2D);

        private final byte modeAddress;

        PinNum(int modeAddress) {
            this.modeAddress = (byte) modeAddress;
        }
    }

    // other writeable registers
    private static final byte CALIB_A_VAL_0 = 0x32;
    private static final byte PS_DISTANCE_0 = 0x42;
    private static final byte LED_BRIGHTNESS = 0x46;
    private static final byte I2C_ADDRESS_REG = 0x47;

    /** As in the original helper. Note: Java % keeps the sign, so hues below 180 give a negative result. */
    public static int invertHue(int hue360) {
        return ((hue360 - 180) % 360);
    }

    public enum DigitalMode {
        RED(1), BLUE(2), GREEN(3), ALPHA(4), HSV(5), DISTANCE(6);
        public final byte value;

        DigitalMode(int value) {
            this.value = (byte) value;
        }
    }

    public enum AnalogMode {
        RED(13), BLUE(14), GREEN(15), ALPHA(16), HSV(17), DISTANCE(18);
        public final byte value;

        AnalogMode(int value) {
            this.value = (byte) value;
        }
    }
}
