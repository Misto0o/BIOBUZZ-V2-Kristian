package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.LedStatus;
import org.firstinspires.ftc.teamcode.robot.PrismLeds;

import java.util.List;
import java.util.Locale;

/**
 * TUNING ONLY. goBILDA Prism status LEDs. LEDs only: no drivetrain, no mechanism, no Dashboard.
 * Compiles; NOT verified on hardware. Runs in INIT and after Start (LEDs are not an actuator).
 *
 * Controls (gamepad 1):
 *   Dpad right / left   next / previous LedStatus state (every state, both alliances, every fill)
 *   Dpad up / down      brightness +/- 10 (0 .. PrismLeds.BRIGHTNESS cap)
 *   Square              start / stop the ONE-minute loop-time test: the state changes every
 *                       AUTO_CYCLE_SEC, and loop and send times are recorded
 */
@TeleOp(name = "Tune: V2 LEDs", group = "Tuning")
public class V2LedTuning extends LinearOpMode {

    /** Loop-time test length. */
    private static final double TEST_SEC = 60.0;
    /** State change interval during the test. UI choice (1 Hz, under the 5 Hz limit). */
    private static final double AUTO_CYCLE_SEC = 1.0;
    private static final int BRIGHTNESS_STEP = 10;

    @Override
    public void runOpMode() {
        PrismLeds leds = new PrismLeds();
        leds.init(hardwareMap);   // never throws
        List<LedStatus.State> states = LedStatus.examples();
        int index = 0;
        String lastResult = "nothing sent yet";

        boolean lR = false, lL = false, lU = false, lD = false, lSq = false;
        boolean testing = false;
        double testStart = 0, lastCycle = 0, lastLoop = Double.NaN;
        long loops = 0, sendsInTest = 0;
        double loopSum = 0, loopMax = 0, sendSum = 0, sendMax = 0;
        String testResult = "not run (Square)";

        try {
            while (opModeInInit() || opModeIsActive()) {
                double now = getRuntime();
                boolean r = gamepad1.dpad_right, l = gamepad1.dpad_left, u = gamepad1.dpad_up, d = gamepad1.dpad_down;
                boolean sq = gamepad1.square;

                if (r && !lR) index = (index + 1) % states.size();
                if (l && !lL) index = (index - 1 + states.size()) % states.size();
                if (u && !lU) leds.setBrightness(leds.getBrightness() + BRIGHTNESS_STEP);
                if (d && !lD) leds.setBrightness(leds.getBrightness() - BRIGHTNESS_STEP);
                if (sq && !lSq) {
                    testing = !testing;
                    if (testing) {
                        testStart = now;
                        lastCycle = now;
                        lastLoop = Double.NaN;
                        loops = 0;
                        sendsInTest = 0;
                        loopSum = loopMax = sendSum = sendMax = 0;
                        testResult = "running...";
                    } else {
                        testResult = "stopped early";
                    }
                }
                lR = r; lL = l; lU = u; lD = d; lSq = sq;

                if (testing && now - lastCycle >= AUTO_CYCLE_SEC) {
                    index = (index + 1) % states.size();
                    lastCycle = now;
                }

                boolean sent = leds.show(states.get(index));   // sends only when the state changed
                if (sent) {
                    lastResult = (leds.isLastSendOk() ? "OK" : "FAILED (" + leds.getError() + ")")
                            + String.format(Locale.US, ", %.1f ms", leds.getLastSendMs());
                }

                if (testing) {
                    if (!Double.isNaN(lastLoop)) {
                        double ms = (now - lastLoop) * 1000.0;
                        loops++;
                        loopSum += ms;
                        loopMax = Math.max(loopMax, ms);
                    }
                    lastLoop = now;
                    if (sent) {
                        sendsInTest++;
                        sendSum += leds.getLastSendMs();
                        sendMax = Math.max(sendMax, leds.getLastSendMs());
                    }
                    if (now - testStart >= TEST_SEC) {
                        testing = false;
                        testResult = String.format(Locale.US,
                                "%d loops, mean %.2f ms, max %.1f ms; %d sends, mean %.1f ms, max %.1f ms",
                                loops, loops == 0 ? Double.NaN : loopSum / loops, loopMax,
                                sendsInTest, sendsInTest == 0 ? Double.NaN : sendSum / sendsInTest, sendMax);
                    }
                }

                telemetry.addLine("TUNING ONLY. LEDs only.");
                telemetry.addData("Prism", leds.describe());
                telemetry.addData("LED_COUNT (code) / device", PrismLeds.LED_COUNT + " / "
                        + (leds.getDeviceLedCount() < 0 ? "unknown" : String.valueOf(leds.getDeviceLedCount())));
                telemetry.addData("State " + (index + 1) + "/" + states.size(), states.get(index));
                telemetry.addData("Brightness", leds.getBrightness() + " (cap " + PrismLeds.BRIGHTNESS + ")");
                telemetry.addData("Last send", lastResult);
                telemetry.addData("Sends total", leds.getSendCount());
                telemetry.addData("Loop test", testing
                        ? String.format(Locale.US, "%.0f s left", TEST_SEC - (now - testStart)) : testResult);
                telemetry.addLine("Dpad R/L state, Dpad U/D brightness, Square 1-min loop test");
                telemetry.update();
                idle();
            }
        } finally {
            leds.off();
        }
    }
}
