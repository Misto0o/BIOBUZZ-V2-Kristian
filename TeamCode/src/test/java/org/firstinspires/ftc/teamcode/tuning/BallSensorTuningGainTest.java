package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

/**
 * Review R13 (REVIEW_REPORT.md, Run 3). The robot (BallSensors.init) applies BallSensors.GAIN when it
 * is set, so "Tune: V2 Ball Sensors" must apply the same gain at start-up, or the thresholds it
 * suggests are for a different gain. Reads the OpMode's SOURCE TEXT (an OpMode can't run on a PC),
 * like FlywheelEncoderCheckSignTest.
 */
public class BallSensorTuningGainTest {

    private static final String REL = "src/main/java/org/firstinspires/ftc/teamcode/tuning/V2BallSensorTuning.java";

    private static String source() throws IOException {
        File f = new File(REL);                       // Gradle runs unit tests from the TeamCode folder
        if (!f.exists()) f = new File("TeamCode/" + REL);
        if (!f.exists()) fail("Cannot find " + REL + " (working dir " + new File(".").getAbsolutePath() + ")");
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    @Test
    public void appliesBallSensorsGainWhenSet() throws IOException {
        String s = source();
        assertTrue("V2BallSensorTuning must call setGain(BallSensors.GAIN) on each found sensor",
                s.contains("setGain(BallSensors.GAIN)"));
        assertTrue("...and only when it is set (NaN = keep the sensor default, as BallSensors.init does)",
                s.contains("!Float.isNaN(BallSensors.GAIN)"));
    }

    @Test
    public void gainIsAppliedBeforeTheLoop() throws IOException {
        String s = source();
        int apply = s.indexOf("setGain(BallSensors.GAIN)");
        int loop = s.indexOf("while (!isStopRequested())");
        assertTrue("expected the main loop in V2BallSensorTuning", loop >= 0);
        assertTrue("BallSensors.GAIN must be applied at start-up, before the main loop", apply >= 0 && apply < loop);
    }
}
