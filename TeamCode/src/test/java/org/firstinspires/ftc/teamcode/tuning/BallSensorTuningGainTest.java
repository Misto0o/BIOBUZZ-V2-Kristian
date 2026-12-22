package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

/**
 * Review R13 (REVIEW_REPORT.md, Run 3): "Tune: V2 Ball Sensors" must use the same sensor settings as
 * the robot, or what it shows is not what V2TeleOp does. Originally this checked BallSensors.GAIN
 * (REV Color Sensor V3 gain). Ball-count rework (intentional change): the REV sensors and GAIN are
 * gone; the same rule now applies to the digital sensors: the OpMode starts from every
 * counting time in Utils/Automation, uses the robot's DistanceSensor and BrushlandColorSensor wrappers (same names, polarity, INPUT mode), and sets it
 * up before its main loop. Reads the OpMode's SOURCE TEXT (an OpMode can't run on a PC).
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
    public void startsFromEveryAutomationTime() throws IOException {
        String s = source();
        for (String c : new String[]{"ENTRY_DEBOUNCE_SEC", "ENTRY_MIN_CLEAR_SEC", "ENTRY_STUCK_SEC",
                "EXIT_DEBOUNCE_SEC", "EXIT_MERGE_WINDOW_SEC", "DRIFT_FIX_SEC"}) {
            assertTrue("V2BallSensorTuning must start " + c + " from Automation." + c,
                    s.matches("(?s).*" + c + "\\s*=\\s*Automation\\." + c + ";.*"));
        }
    }

    @Test
    public void robotWrapperIsSetUpBeforeTheLoop() throws IOException {
        String s = source();
        int loop = s.indexOf("while (!isStopRequested())");
        assertTrue("expected the main loop in V2BallSensorTuning", loop >= 0);
        for (String v : new String[]{"entry", "exits"}) {
            int init = s.indexOf(v + ".init(hardwareMap)");
            assertTrue(v + " (the robot's wrapper) must be set up before the main loop", init >= 0 && init < loop);
            assertTrue("decodes with the robot's fill() (same polarity as V2TeleOp)", s.contains(v + ".fill(r);"));
        }
        assertTrue("uses the robot's wrapper", s.contains("DistanceSensor entry = DistanceSensor.INSTANCE;"));
        assertTrue("uses the robot's wrapper", s.contains("BrushlandColorSensor exits = BrushlandColorSensor.INSTANCE;"));
    }
}
