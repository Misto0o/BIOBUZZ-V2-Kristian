// ════════════════════════════════════════════════════════════════════════
// EXIT SENSORS: 1 to 4 Brushland Color Rangefinders at the top of the magazine.
// While running, Pin 0 is a digital input ("a ball is here"). I2C is only for the one-time setup.
// https://docs.brushlandlabs.com
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.Utils;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;

import org.firstinspires.ftc.teamcode.Utils.Automation.BallCounter;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** A missing sensor is skipped. The code can't tell if a sensor really has power. */
public final class BrushlandColorSensor {
    /** UNVERIFIED. Fit 1 to 4. */
    public static final String[] NAMES = { "exitSensor1", "exitSensor2", "exitSensor3", "exitSensor4" };
    public static final int COUNT = NAMES.length;
    /** UNVERIFIED: check with Tune: V2 Ball Sensors. */
    public static final boolean ACTIVE_LOW = false;

    public enum Pin0Channel { UNVERIFIED, EVEN, ODD }
    /** Which channel of the digital port carries Pin 0. UNVERIFIED: find it by waving a ball. */
    public static final Pin0Channel PIN0_CHANNEL = Pin0Channel.UNVERIFIED;

    public static final BrushlandColorSensor INSTANCE = new BrushlandColorSensor();
    private BrushlandColorSensor() {}

    private final DigitalChannel[] pins = new DigitalChannel[COUNT];
    private final String[] errors = { "", "", "", "" };
    private final boolean[] pinHigh = new boolean[COUNT];

    public void init(HardwareMap hardwareMap) {
        for (int i = 0; i < COUNT; i++) {
            pins[i] = null;
            errors[i] = "";
            pinHigh[i] = false;
            try {
                DigitalChannel c = hardwareMap.get(DigitalChannel.class, NAMES[i]);
                c.setMode(DigitalChannel.Mode.INPUT);
                pins[i] = c;
            } catch (RuntimeException e) {
                errors[i] = String.valueOf(e.getMessage());
            }
        }
    }

    public void update() {
        for (int i = 0; i < COUNT; i++) {
            if (pins[i] == null) continue;
            try {
                pinHigh[i] = pins[i].getState();
            } catch (RuntimeException e) {
                pins[i] = null;
                errors[i] = "read failed: " + e.getMessage();
            }
        }
    }

    public void fill(BallCounter.Readings r) {
        for (int i = 0; i < BallCounter.MAX_EXIT_SENSORS; i++) {
            r.exitAvailable[i] = i < COUNT && isPresent(i);
            r.exitSeen[i] = i < COUNT && seesBall(i);
        }
    }

    public boolean isPresent(int i) { return pins[check(i)] != null; }

    public boolean seesBall(int i) { return isPresent(i) && BallCounter.detected(pinHigh[i], ACTIVE_LOW); }

    public boolean isPinHigh(int i) { return pinHigh[check(i)]; }

    public String getError(int i) { return errors[check(i)]; }

    public int found() {
        int n = 0;
        for (DigitalChannel c : pins) if (c != null) n++;
        return n;
    }

    public String getConnectionInfo(int i) {
        if (!isPresent(i)) return "";
        try {
            return pins[i].getConnectionInfo();
        } catch (RuntimeException e) {
            return "?";
        }
    }

    public String describe() {
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < COUNT; i++) {
            if (i > 0) s.append("  ");
            s.append(i + 1).append(':').append(!isPresent(i) ? "-" : seesBall(i) ? "BALL" : "no");
        }
        return s.toString();
    }

    /** Port number from "...; digital port N" (SDK 12.0 text), or -1. */
    public static int digitalChannel(String connectionInfo) {
        if (connectionInfo == null) return -1;
        Matcher m = Pattern.compile("digital port (\\d+)\\s*$").matcher(connectionInfo);
        if (!m.find()) return -1;
        try {
            return Integer.parseInt(m.group(1));
        } catch (NumberFormatException e) {
            return -1;
        }
    }

    public static String pin0ChannelCheck(String connectionInfo, Pin0Channel expected) {
        int ch = digitalChannel(connectionInfo);
        if (ch < 0) return "channel unknown";
        if (expected == null || expected == Pin0Channel.UNVERIFIED) {
            return "channel " + ch + " (PIN0_CHANNEL UNVERIFIED)";
        }
        boolean odd = ch % 2 == 1;
        return odd == (expected == Pin0Channel.ODD)
                ? "channel " + ch + " = Pin 0 (" + expected + ")"
                : "channel " + ch + " is NOT Pin 0 (expected " + expected + "): move it to the other channel of this port in Configure Robot";
    }

    private static int check(int i) {
        if (i < 0 || i >= COUNT) throw new IllegalArgumentException("exit sensor index must be 0-" + (COUNT - 1) + ", got " + i);
        return i;
    }

    // ════════════════════════════════════════════════════════════════════════
    // SETUP over I2C (tuning only, never while driving)
    // ════════════════════════════════════════════════════════════════════════

    /**
     * Plug ONE sensor into an I2C port as a "REV Color Sensor V3".
     * From the team-provided ConfigureColorRangefinder file (credit: its authors) and the Brushland docs.
     */
    public static final class Setup {
        private static final byte PIN0_MODE = 0x28;
        private static final byte DISTANCE_MODE = 6;
        private static final byte CALIB_A_VAL_0 = 0x32;
        private static final byte PS_DISTANCE_0 = 0x42;

        private final I2cDeviceSynchSimple i2c;
        private String lastWrite = "none";

        public Setup(RevColorSensorV3 emulator) {
            this.i2c = emulator.getDeviceClient();
            this.i2c.enableWriteCoalescing(true);
        }

        /** Millimeters. */
        public double readDistance() {
            return ByteBuffer.wrap(i2c.read(PS_DISTANCE_0, 4)).order(ByteOrder.LITTLE_ENDIAN).getFloat();
        }

        /** WRITES to the sensor: Pin 0 turns on for an object 0 to maxMm (0-100) away. */
        public void setPin0Distance(double maxMm) {
            ByteBuffer cal = ByteBuffer.wrap(i2c.read(CALIB_A_VAL_0, 16)).order(ByteOrder.LITTLE_ENDIAN);
            int hi = 2048; // raw value for 0 mm in the original helper
            int lo = rawFromDistance(cal.getFloat(), cal.getFloat(), cal.getFloat(), cal.getFloat(), maxMm);
            byte[] data = {DISTANCE_MODE, (byte) (lo & 0xFF), (byte) ((lo & 0xFF00) >> 8),
                    (byte) (hi & 0xFF), (byte) ((hi & 0xFF00) >> 8)};
            i2c.write(PIN0_MODE, data);
            record(data);
            try {
                Thread.sleep(25);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }

        public String getLastWrite() { return lastWrite; }

        private void record(byte[] data) {
            StringBuilder b = new StringBuilder(String.format(Locale.US, "reg 0x%02X <- [", PIN0_MODE & 0xFF));
            for (int k = 0; k < data.length; k++) {
                if (k > 0) b.append(", ");
                b.append(String.format(Locale.US, "0x%02X", data[k] & 0xFF));
            }
            lastWrite = b.append(']').toString();
        }

        /** Uses the sensor's own calibration values. */
        static int rawFromDistance(float a, float b, float c, float x0, double mm) {
            double root = Math.pow((mm - c) / a, 1.0 / Math.abs((double) b));
            if (b < 0) root = 1.0 / root;
            return (int) (root + x0);
        }
    }
}
