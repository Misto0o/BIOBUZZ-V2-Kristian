// ════════════════════════════════════════════════════════════════════════
// ENTRY BEAM: Pololu Distance Sensor (5460) at the intake. One digital pin, LOW = something within 5 cm.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.Utils;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Utils.Automation.BallCounter;

/** A missing sensor reads "not present". The code can't tell if it really has power. */
public final class DistanceSensor {
    // UNVERIFIED.
    public static final String NAME = "entryBeam";
    /** Pin low = object seen. */
    public static final boolean ACTIVE_LOW = true;

    public static final DistanceSensor INSTANCE = new DistanceSensor();
    private DistanceSensor() {}

    private DigitalChannel pin;
    private String error = "";
    private boolean pinHigh = true;

    public void init(HardwareMap hardwareMap) {
        pin = null;
        error = "";
        pinHigh = true;
        try {
            DigitalChannel c = hardwareMap.get(DigitalChannel.class, NAME);
            c.setMode(DigitalChannel.Mode.INPUT);
            pin = c;
        } catch (RuntimeException e) {
            error = String.valueOf(e.getMessage());
        }
    }

    public void update() {
        if (pin == null) return;
        try {
            pinHigh = pin.getState();
        } catch (RuntimeException e) {
            pin = null;
            error = "read failed: " + e.getMessage();
        }
    }

    public void fill(BallCounter.Readings r) {
        r.entryAvailable = isPresent();
        r.entryBlocked = isBlocked();
    }

    public boolean isPresent() { return pin != null; }

    public boolean isBlocked() { return pin != null && BallCounter.detected(pinHigh, ACTIVE_LOW); }

    public boolean isPinHigh() { return pinHigh; }

    public String getError() { return error; }

    public String describe() {
        if (!isPresent()) return "missing (" + error + ")";
        return (isBlocked() ? "BLOCKED" : "clear") + " (pin " + (pinHigh ? "HIGH" : "LOW") + ")";
    }
}
