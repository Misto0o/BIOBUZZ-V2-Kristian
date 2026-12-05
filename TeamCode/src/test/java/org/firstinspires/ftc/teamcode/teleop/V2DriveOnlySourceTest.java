package org.firstinspires.ftc.teamcode.teleop;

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
 * Source-text guard for teleop/V2DriveOnly.java: it must stay drive-only and Dashboard-free.
 * Code only (comments are stripped): no com.acmerobotics, and no reference to Pinpoint, Turret or
 * Intake (also catches TurretServos, IntakeHardware, ...).
 */
public class V2DriveOnlySourceTest {

    private static final String FILE = "src/main/java/org/firstinspires/ftc/teamcode/teleop/V2DriveOnly.java";

    static final Pattern DASHBOARD = Pattern.compile("\\bcom\\.acmerobotics\\.");
    static final Pattern OTHER_SUBSYSTEM = Pattern.compile("\\b(Pinpoint|Turret|Intake)");

    static String stripComments(String src) {
        String noBlock = Pattern.compile("/\\*.*?\\*/", Pattern.DOTALL).matcher(src).replaceAll(" ");
        return noBlock.replaceAll("(?m)//.*$", "");
    }

    private static String code() throws IOException {
        File f = new File(FILE);                         // Gradle runs unit tests from the TeamCode folder
        if (!f.isFile()) f = new File("TeamCode/" + FILE);
        if (!f.isFile()) fail("Cannot find " + FILE + " (working dir " + new File(".").getAbsolutePath() + ")");
        return stripComments(new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8));
    }

    @Test
    public void hasNoDashboardCode() throws IOException {
        assertFalse("V2DriveOnly must not use com.acmerobotics (R704 / CLAUDE.md)", DASHBOARD.matcher(code()).find());
    }

    @Test
    public void referencesNoPinpointTurretOrIntake() throws IOException {
        assertFalse("V2DriveOnly must start only the drivetrain", OTHER_SUBSYSTEM.matcher(code()).find());
    }

    @Test
    public void usesTheDrivetrain() throws IOException {
        assertTrue(code().contains("Drivetrain.getInstance()"));
    }

    // The patterns can fail, so the tests above can't pass by accident.
    @Test
    public void patternsCatchViolationsAndIgnoreComments() {
        assertTrue(DASHBOARD.matcher("import com.acmerobotics.dashboard.FtcDashboard;").find());
        assertTrue(OTHER_SUBSYSTEM.matcher("import org.firstinspires.ftc.teamcode.robot.Pinpoint;").find());
        assertTrue(OTHER_SUBSYSTEM.matcher("TurretServos t;").find());
        assertTrue(OTHER_SUBSYSTEM.matcher("Intake.getInstance();").find());
        assertFalse(OTHER_SUBSYSTEM.matcher(stripComments("// no Pinpoint, Turret or Intake\n/* Turret */")).find());
    }
}
