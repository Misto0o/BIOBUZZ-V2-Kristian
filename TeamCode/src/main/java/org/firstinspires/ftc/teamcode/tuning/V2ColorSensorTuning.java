package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Utils.BrushlandColorSensor;

import java.util.Locale;

/**
 * TUNING ONLY. One-time I2C setup of the exit sensors. Steps:
 * 1. Plug ONE sensor into an I2C port, set up as "REV Color Sensor V3" named exitSensor1..4.
 * 2. Set PIN0_MAX_DISTANCE_MM on Dashboard and press Cross to write. Nothing is written without a press.
 * 3. Move the cable to a DIGITAL port, set up as a Digital Device with the same name.
 * Holding the sensor's reset button puts it back in I2C mode.
 */
@Config
@TeleOp(name = "Tune: V2 Color Sensor", group = "Tuning")
public class V2ColorSensorTuning extends LinearOpMode {
    /** Pin 0 turns on at or below this distance, mm. UNVERIFIED; NaN = nothing is written. */
    public static double PIN0_MAX_DISTANCE_MM = Double.NaN;

    @Override
    public void runOpMode() {
        int n = BrushlandColorSensor.COUNT;
        BrushlandColorSensor.Setup[] crf = new BrushlandColorSensor.Setup[n];
        String[] err = new String[n];
        for (int i = 0; i < n; i++) {
            err[i] = "";
            try {
                crf[i] = new BrushlandColorSensor.Setup(hardwareMap.get(RevColorSensorV3.class, BrushlandColorSensor.NAMES[i]));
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
                lastWrite = write(crf[sel], BrushlandColorSensor.NAMES[sel], PIN0_MAX_DISTANCE_MM);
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
                String name = BrushlandColorSensor.NAMES[i];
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

    /** Returns what was written, or why nothing was. */
    static String write(BrushlandColorSensor.Setup c, String name, double maxMm) {
        if (c == null) return "REFUSED: " + name + " not found on I2C";
        if (Double.isNaN(maxMm)) return "REFUSED: PIN0_MAX_DISTANCE_MM is NaN (unset)";
        if (!(maxMm > 0 && maxMm <= 100)) return "REFUSED: PIN0_MAX_DISTANCE_MM must be > 0 and <= 100 mm, got " + maxMm;
        try {
            c.setPin0Distance(maxMm);
            return name + ": " + c.getLastWrite() + " (Pin 0 DISTANCE 0.." + maxMm + " mm)";
        } catch (RuntimeException e) {
            return "WRITE FAILED on " + name + ": " + e.getMessage();
        }
    }
}
