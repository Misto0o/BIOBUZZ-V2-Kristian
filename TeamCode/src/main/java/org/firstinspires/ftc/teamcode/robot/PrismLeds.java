package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.LedStatus;

/**
 * goBILDA Prism RGB LED Driver over I2C (vendor driver in teamcode/Prism, copied unchanged).
 * Compiles; NOT verified on the robot. I2C only, never PWM.
 *
 * Never throws: a missing device gives NOT_CONFIGURED, an I2C error gives ERROR, and every call
 * then does nothing. Sends to the device ONLY when the requested state differs from the last one
 * sent. No FTC Dashboard here.
 *
 * Each change = clearAllAnimations() + one Solid or Blink animation on LAYER_0 covering LEDs
 * 0 .. lit-1 (vendor API names checked in the copied source).
 */
public class PrismLeds {

    /** Hardware-config name. UNVERIFIED (the vendor example uses the same name). */
    public static final String NAME = "prism";
    /** LEDs on the robot: 4 strips x 6 LEDs. UNVERIFIED. */
    public static final int LED_COUNT = 24;
    /** Animation brightness cap, 0..100 (vendor scale). UI choice (less glare and current), not measured. */
    public static final int BRIGHTNESS = 50;

    public enum Status { NOT_CONFIGURED, READY, ERROR }

    private GoBildaPrismDriver prism;
    private Status status = Status.NOT_CONFIGURED;
    private String error = "";
    private LedStatus.State lastSent = null;
    private int deviceLedCount = -1;
    private int sends = 0;
    private double lastSendMs = Double.NaN;
    private boolean lastSendOk = false;
    private int brightness = BRIGHTNESS;

    /** Gets the device and reads its LED count once (an I2C read, no light output). Never throws. */
    public void init(HardwareMap hardwareMap) {
        prism = null;
        lastSent = null;
        deviceLedCount = -1;
        try {
            prism = hardwareMap.get(GoBildaPrismDriver.class, NAME);
            status = Status.READY;
            error = "";
        } catch (RuntimeException e) {
            prism = null;
            status = Status.NOT_CONFIGURED;
            error = String.valueOf(e.getMessage());
            return;
        }
        try {
            deviceLedCount = prism.getNumberOfLEDs();
        } catch (RuntimeException e) {
            deviceLedCount = -1;   // not fatal: telemetry shows "unknown"
        }
    }

    /**
     * Shows a state. Sends ONLY if it differs from the last one sent; returns true if it sent.
     * After an I2C error the state is still remembered, so a failing device isn't retried every loop.
     */
    public boolean show(LedStatus.State state) {
        if (prism == null || state == null) return false;
        if (state.equals(lastSent)) return false;
        lastSent = state;
        long t0 = System.nanoTime();
        try {
            prism.clearAllAnimations();
            int lit = state.litCount(LED_COUNT);
            if (lit > 0) {
                Color c = colourOf(state.look);
                PrismAnimations.AnimationBase anim;
                if (state.pattern == LedStatus.Pattern.SLOW_BLINK) {
                    int periodMs = (int) Math.round(1000.0 / LedStatus.SLOW_BLINK_HZ);
                    anim = new PrismAnimations.Blink(c, Color.TRANSPARENT, periodMs, periodMs / 2);
                } else {
                    anim = new PrismAnimations.Solid(c);
                }
                anim.setBrightness(brightness);
                anim.setStartIndex(0);
                anim.setStopIndex(lit - 1);
                prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, anim);
            }
            lastSendOk = true;
            if (status == Status.ERROR) status = Status.READY;
        } catch (RuntimeException e) {
            lastSendOk = false;
            status = Status.ERROR;
            error = String.valueOf(e.getMessage());
        }
        lastSendMs = (System.nanoTime() - t0) / 1e6;
        sends++;
        return true;
    }

    /** All LEDs off (black). Safe to call at any time; sends only if they aren't already off. */
    public void off() {
        show(LedStatus.OFF);
    }

    /** Tuning only: brightness 0..BRIGHTNESS (never above the cap). Forces a re-send on the next show(). */
    public void setBrightness(int b) {
        int nb = Math.max(0, Math.min(BRIGHTNESS, b));
        if (nb != brightness) {
            brightness = nb;
            lastSent = null;
        }
    }

    public int getBrightness() {
        return brightness;
    }

    /** The real colour for each look. UI choice (alliance looks match the alliance), not a rule value. */
    static Color colourOf(LedStatus.Look look) {
        switch (look) {
            case FAULT:         return Color.ORANGE;
            case OVERRIDE:      return Color.WHITE;
            case READY:         return Color.GREEN;
            case SHOOT:         return Color.YELLOW;
            case FULL:          return Color.PURPLE;
            case INTAKE:        return Color.CYAN;
            case ALLIANCE_BLUE: return Color.BLUE;
            case ALLIANCE_RED:  return Color.RED;
            default:            return Color.TRANSPARENT;
        }
    }

    public Status getStatus() { return status; }
    public String getError() { return error; }
    public boolean isConfigured() { return prism != null; }
    /** The device's own LED count (read once in init), or -1 if unknown. */
    public int getDeviceLedCount() { return deviceLedCount; }
    public LedStatus.State getLastSent() { return lastSent; }
    public int getSendCount() { return sends; }
    public double getLastSendMs() { return lastSendMs; }
    public boolean isLastSendOk() { return lastSendOk; }

    /** One line for telemetry: "LEDs: <this>". */
    public String describe() {
        if (status == Status.NOT_CONFIGURED) return "not configured (" + NAME + ")";
        String s = status + ", " + (lastSent == null ? "nothing sent" : lastSent.toString());
        s += ", device LEDs " + (deviceLedCount < 0 ? "unknown" : String.valueOf(deviceLedCount));
        if (status == Status.ERROR) s += " (" + error + ")";
        return s;
    }
}
