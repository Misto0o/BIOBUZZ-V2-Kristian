package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.regex.Pattern;

/**
 * Source-text guards for the Prism LEDs (like MatchRuleSourceTest):
 * - robot/PrismLeds.java: no FTC Dashboard, and show() returns before any device call when the state
 *   equals the last one sent.
 * - teleop/V2TeleOp.java: every LED call is guarded (Prism missing = no change).
 * - tuning/V2LedTuning.java: no Dashboard, LEDs only.
 * - Prism/ vendor files keep their MIT license header.
 */
public class PrismLedsSourceTest {

    private static final String PKG = "src/main/java/org/firstinspires/ftc/teamcode/";

    private static String raw(String rel) throws IOException {
        File f = new File(PKG + rel);
        if (!f.exists()) f = new File("TeamCode/" + PKG + rel);
        if (!f.exists()) fail("Cannot find " + rel + " (working dir " + new File(".").getAbsolutePath() + ")");
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    private static String code(String rel) throws IOException {
        String noBlock = Pattern.compile("/\\*.*?\\*/", Pattern.DOTALL).matcher(raw(rel)).replaceAll(" ");
        return noBlock.replaceAll("(?m)//.*$", "");
    }

    @Test
    public void prismLedsHasNoDashboard() throws IOException {
        assertFalse(Pattern.compile("\\bcom\\.acmerobotics\\.").matcher(code("robot/PrismLeds.java")).find());
    }

    @Test
    public void prismLedsSendsOnlyOnChange() throws IOException {
        String src = code("robot/PrismLeds.java");
        int show = src.indexOf("public boolean show(");
        assertTrue("show() not found", show >= 0);
        int guard = src.indexOf("if (state.equals(lastSent)) return false;", show);
        int firstDeviceCall = src.indexOf("prism.", show);
        assertTrue("change check missing in show()", guard > 0);
        assertTrue("change check must come before any device call", guard < firstDeviceCall);
        // Only show() talks to the animations: every clearAllAnimations / insertAndUpdateAnimation is inside it.
        int showEnd = src.indexOf("public void off()");
        for (String call : new String[]{"clearAllAnimations(", "insertAndUpdateAnimation("}) {
            int k = src.indexOf(call);
            assertTrue(call + " must be inside show()", k > show && k < showEnd);
            assertTrue(call + " used once", src.indexOf(call, k + 1) < 0);
        }
    }

    @Test
    public void teleopLedCallsAreGuarded() throws IOException {
        String src = code("teleop/V2TeleOp.java");
        assertTrue(src.contains("leds.init(hardwareMap)"));
        assertTrue("LED loop work only when the Prism is configured",
                src.contains("if (!leds.isConfigured()) {"));
        assertTrue(Pattern.compile("try\\s*\\{\\s*leds\\.init\\(hardwareMap\\);").matcher(src).find());
        assertTrue(Pattern.compile("try\\s*\\{\\s*leds\\.off\\(\\);").matcher(src).find());
    }

    @Test
    public void ledTuningHasNoDashboardAndOnlyLeds() throws IOException {
        String src = code("tuning/V2LedTuning.java");
        assertFalse(Pattern.compile("\\bcom\\.acmerobotics\\.").matcher(src).find());
        String[] banned = {"Drivetrain", "Pinpoint", "Turret", "Intake", "Shooter", "Flywheel", "Hood",
                "Wedge", "Gate", "Transfer", "DcMotor", "Servo", "Limelight", "ThriftyCam"};
        for (String b : banned) assertFalse("V2LedTuning must not reference " + b, src.contains(b));
        assertTrue(Pattern.compile("finally\\s*\\{\\s*leds\\.off\\(\\)").matcher(src).find());
    }

    @Test
    public void vendorFilesKeepLicenseHeader() throws IOException {
        for (String f : new String[]{"Color", "Direction", "GoBildaPrismDriver", "PrismAnimations"}) {
            String src = raw("Prism/" + f + ".java");
            assertTrue(f + " MIT header", src.startsWith("/*   MIT License"));
            assertTrue(f + " copyright", src.contains("Copyright (c) [2025] [Base 10 Assets, LLC]"));
            assertTrue(f + " package", src.contains("package org.firstinspires.ftc.teamcode.Prism;"));
        }
    }
}
