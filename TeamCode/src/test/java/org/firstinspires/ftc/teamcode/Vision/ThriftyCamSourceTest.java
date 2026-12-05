package org.firstinspires.ftc.teamcode.Vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Source-text guards (an OpMode / camera can't run on a PC), like MatchRuleSourceTest:
 * - Vision/ThriftyCam.java: no FTC Dashboard code (com.acmerobotics), live view defaults to false,
 *   every threshold defaults to NaN, and the portal uses enableLiveView(settings) not a literal true.
 * - V2TeleOp does not use ThriftyCam (not wired in).
 * - tuning/V2CameraTuning.java: camera only (no other mechanism, no drivetrain).
 */
public class ThriftyCamSourceTest {

    private static final String PKG = "src/main/java/org/firstinspires/ftc/teamcode/";

    private static String code(String rel) throws IOException {
        File f = new File(PKG + rel);                 // Gradle runs unit tests from the TeamCode folder
        if (!f.exists()) f = new File("TeamCode/" + PKG + rel);
        if (!f.exists()) fail("Cannot find " + rel + " (working dir " + new File(".").getAbsolutePath() + ")");
        String src = new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
        String noBlock = Pattern.compile("/\\*.*?\\*/", Pattern.DOTALL).matcher(src).replaceAll(" ");
        return noBlock.replaceAll("(?m)//.*$", "");
    }

    @Test
    public void thriftyCamHasNoDashboard() throws IOException {
        assertFalse("Vision/ThriftyCam.java must not use FTC Dashboard",
                Pattern.compile("\\bcom\\.acmerobotics\\.").matcher(code("Vision/ThriftyCam.java")).find());
    }

    @Test
    public void liveViewDefaultsToFalse() throws IOException {
        String src = code("Vision/ThriftyCam.java");
        Matcher m = Pattern.compile("public\\s+boolean\\s+liveView\\s*=\\s*(\\w+)\\s*;").matcher(src);
        assertTrue("liveView field not found", m.find());
        assertEquals("false", m.group(1));
        assertFalse("only one liveView default expected", m.find());
        assertFalse("no hard-coded enableLiveView(true)",
                Pattern.compile("enableLiveView\\(\\s*true\\s*\\)").matcher(src).find());
        assertTrue("portal must take live view from the settings",
                Pattern.compile("enableLiveView\\(\\s*built\\.liveView\\s*\\)").matcher(src).find());
    }

    @Test
    public void thresholdsDefaultToNaN() throws IOException {
        String src = code("Vision/ThriftyCam.java");
        String[] fields = {"minBrightness", "maxBrightness", "minArea", "maxArea", "minCircularity",
                "exposureMs", "gain", "roiLeft", "roiTop", "roiRight", "roiBottom",
                "sizeA", "sizeB", "sizeTolerance", "persistHits", "persistFrames", "persistMaxDistPx"};
        for (String f : fields) {
            Matcher m = Pattern.compile("\\b" + f + "\\s*=\\s*([^,;]+)[,;]").matcher(src);
            assertTrue(f + " declaration not found", m.find());
            assertEquals(f + " must default to NaN", "Double.NaN", m.group(1).trim());
        }
    }

    @Test
    public void tuningDefaultsForNoiseFiltersAreNaN() throws IOException {
        String src = code("tuning/V2CameraTuning.java");
        String[] fields = {"SIZE_A", "SIZE_B", "SIZE_TOLERANCE", "PERSIST_HITS", "PERSIST_FRAMES", "PERSIST_MAX_DIST_PX"};
        for (String f : fields) {
            Matcher m = Pattern.compile("\\b" + f + "\\s*=\\s*([^,;]+)[,;]").matcher(src);
            assertTrue(f + " declaration not found", m.find());
            assertEquals(f + " must start NaN (not chosen for the team)", "Double.NaN", m.group(1).trim());
        }
    }

    @Test
    public void notWiredIntoTeleOp() throws IOException {
        assertFalse("ThriftyCam must not be wired into V2TeleOp",
                code("teleop/V2TeleOp.java").contains("ThriftyCam"));
    }

    @Test
    public void cameraTuningIsCameraOnly() throws IOException {
        String src = code("tuning/V2CameraTuning.java");
        String[] banned = {"Drivetrain", "Pinpoint", "Turret", "Intake", "Shooter", "Flywheel", "Hood",
                "Wedge", "Gate", "Transfer", "DcMotor", "Servo", "Limelight", "Follower"};
        for (String b : banned) assertFalse("V2CameraTuning must not reference " + b, src.contains(b));
        assertTrue(src.contains("settings.liveView = true"));
        assertTrue("camera must be closed in a finally block", Pattern.compile("finally\\s*\\{\\s*cam\\.close\\(\\)").matcher(src).find());
    }
}
