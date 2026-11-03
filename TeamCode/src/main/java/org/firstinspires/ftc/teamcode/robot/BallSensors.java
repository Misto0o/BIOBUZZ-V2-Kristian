package org.firstinspires.ftc.teamcode.robot;

import android.graphics.Color;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * V2 ball sensors: two REV Color Sensor V3 (Stage E Part 2). Compiles; NOT verified on hardware.
 * Not used by any OpMode yet.
 *
 * Sensor 1 sits at the intake entry (counts balls); sensor 2 at the top of the magazine
 * (detects empty). Each sensor is fetched in its own try/catch: a missing sensor just reads NaN.
 * This class only reads distances; "ball present" is decided by Utils/IntakeTransferController
 * using the thresholds below.
 */
public final class BallSensors {

    // ── Config (ALL UNVERIFIED placeholders) ──
    public static final String SENSOR1_NAME = "intakeColorSensor";
    public static final String SENSOR2_NAME = "magazineColorSensor";
    /** "Ball present" when distance <= threshold, inches. NaN = unset. */
    public static final double SENSOR1_THRESHOLD_IN = Double.NaN;
    public static final double SENSOR2_THRESHOLD_IN = Double.NaN;
    /** Sensor gain. NaN = never call setGain (sensor keeps its default). Old robot used 2 (reference only). */
    public static final float GAIN = Float.NaN;

    public static final BallSensors INSTANCE = new BallSensors();
    private BallSensors() {}

    private RevColorSensorV3 s1, s2;
    private String error1 = "", error2 = "";
    private double dist1In = Double.NaN, dist2In = Double.NaN;

    /** Gets each sensor separately; never throws for a missing sensor. Sends no actuator command. */
    public void init(HardwareMap hardwareMap) {
        s1 = null;
        s2 = null;
        error1 = "";
        error2 = "";
        dist1In = Double.NaN;
        dist2In = Double.NaN;
        try {
            s1 = hardwareMap.get(RevColorSensorV3.class, SENSOR1_NAME);
        } catch (RuntimeException e) {
            error1 = String.valueOf(e.getMessage());
        }
        try {
            s2 = hardwareMap.get(RevColorSensorV3.class, SENSOR2_NAME);
        } catch (RuntimeException e) {
            error2 = String.valueOf(e.getMessage());
        }
        if (!Float.isNaN(GAIN)) {
            if (s1 != null) s1.setGain(GAIN);
            if (s2 != null) s2.setGain(GAIN);
        }
    }

    /** Reads distance only, once per loop (one I2C read per present sensor). */
    public void update() {
        dist1In = s1 == null ? Double.NaN : s1.getDistance(DistanceUnit.INCH);
        dist2In = s2 == null ? Double.NaN : s2.getDistance(DistanceUnit.INCH);
    }

    /** Last distance from sensor 1 in inches, NaN if missing. */
    public double getDistance1In() { return dist1In; }
    /** Last distance from sensor 2 in inches, NaN if missing. */
    public double getDistance2In() { return dist2In; }

    public boolean isSensor1Present() { return s1 != null; }
    public boolean isSensor2Present() { return s2 != null; }
    public String getError1() { return error1; }
    public String getError2() { return error2; }

    /**
     * Reads hue (0-360), saturation and value (0-1) into hsvOut, for tuning.
     * @return false (hsvOut untouched) if that sensor is missing
     * @throws IllegalArgumentException if which is not 1 or 2, or hsvOut is not length 3
     */
    public boolean readHsv(int which, float[] hsvOut) {
        if (which != 1 && which != 2) throw new IllegalArgumentException("which must be 1 or 2, got " + which);
        if (hsvOut == null || hsvOut.length != 3) throw new IllegalArgumentException("hsvOut must be float[3]");
        RevColorSensorV3 s = which == 1 ? s1 : s2;
        if (s == null) return false;
        Color.colorToHSV(s.getNormalizedColors().toColor(), hsvOut);
        return true;
    }
}
