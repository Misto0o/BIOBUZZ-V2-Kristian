package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.Utils.BringUpLogic;
import org.firstinspires.ftc.teamcode.Utils.BringUpLogic.DriveCheck;
import org.firstinspires.ftc.teamcode.Utils.BringUpLogic.ProtectedNames;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Keeps the bring-up tools in sync with names that only exist as string literals inside protected
 * files (Drivetrain, Pinpoint, Intake, Limelight), by reading their SOURCE TEXT. Narrow on purpose:
 * only hardware-name strings and the drivetrain setDirection lines. A failure names the file and line.
 */
public class HardwareNamesSyncTest {

    private static final String PKG = "src/main/java/org/firstinspires/ftc/teamcode/";

    private static File source(String rel) {
        File f = new File(PKG + rel);                 // Gradle runs unit tests from the TeamCode folder
        if (!f.exists()) f = new File("TeamCode/" + PKG + rel);
        if (!f.exists()) fail("Cannot find source file " + rel + " (working dir " + new File(".").getAbsolutePath() + ")");
        return f;
    }

    private static List<String> lines(String rel) throws IOException {
        return Files.readAllLines(source(rel).toPath(), StandardCharsets.UTF_8);
    }

    /** Asserts that exactly one line matches the pattern and its group(1) equals expected. */
    private static void expectOne(String rel, Pattern p, String expected, String what) throws IOException {
        List<String> l = lines(rel);
        int count = 0;
        for (int i = 0; i < l.size(); i++) {
            Matcher m = p.matcher(l.get(i));
            if (m.find()) {
                count++;
                if (!m.group(1).equals(expected)) {
                    fail(what + " drifted: " + rel + " line " + (i + 1) + " has \"" + m.group(1)
                            + "\" but the bring-up tools use \"" + expected + "\"");
                }
            }
        }
        if (count != 1) fail(what + ": expected exactly 1 matching line in " + rel + ", found " + count);
    }

    @Test
    public void drivetrainNames() throws IOException {
        for (int i = 0; i < 4; i++) {
            Pattern p = Pattern.compile(Pattern.quote(DriveCheck.FIELD_NAMES[i])
                    + "\\s*=\\s*hardwareMap\\.get\\(DcMotorEx\\.class,\\s*\"([^\"]*)\"\\)");
            expectOne("robot/Drivetrain.java", p, ProtectedNames.DRIVE[i], DriveCheck.FIELD_NAMES[i] + " name");
        }
    }

    @Test
    public void drivetrainSetDirectionLines() throws IOException {
        // The Drive Test prints a flip line per field; each field must have exactly one setDirection line.
        for (String field : DriveCheck.FIELD_NAMES) {
            List<String> l = lines("robot/Drivetrain.java");
            Pattern p = Pattern.compile(Pattern.quote(field) + "\\.setDirection\\(DcMotor\\.Direction\\.(FORWARD|REVERSE)\\);");
            int count = 0;
            for (String s : l) if (p.matcher(s).find()) count++;
            if (count != 1) {
                fail("robot/Drivetrain.java: expected exactly 1 line '" + field
                        + ".setDirection(DcMotor.Direction.X);', found " + count);
            }
        }
    }

    @Test
    public void pinpointName() throws IOException {
        expectOne("robot/Pinpoint.java",
                Pattern.compile("hardwareMap\\.get\\(GoBildaPinpointDriver\\.class,\\s*\"([^\"]*)\"\\)"),
                ProtectedNames.PINPOINT, "Pinpoint name");
    }

    @Test
    public void intakeName() throws IOException {
        expectOne("robot/Intake.java",
                Pattern.compile("hardwareMap\\.get\\(DcMotor\\.class,\\s*\"([^\"]*)\"\\)"),
                ProtectedNames.INTAKE, "Intake name");
    }

    @Test
    public void limelightName() throws IOException {
        expectOne("Vision/Limelight.java",
                Pattern.compile("hardwareMap\\.get\\(Limelight3A\\.class,\\s*\"([^\"]*)\"\\)"),
                ProtectedNames.LIMELIGHT, "Limelight name");
    }

    @Test
    public void configCheckTable() {
        V2ConfigCheck.Entry[] e = V2ConfigCheck.ENTRIES;
        assertEquals(22, e.length);
        String[] names = new String[e.length];
        BringUpLogic.Tally t = new BringUpLogic.Tally();
        for (int i = 0; i < e.length; i++) {
            names[i] = e[i].name;
            t.add(e[i].kind);
        }
        assertNull("duplicate name", BringUpLogic.firstDuplicate(names));
        assertEquals(8, t.motors());
        assertEquals(7, t.servos());
        assertEquals(5, t.i2c());
        assertEquals(1, t.analog());
        assertEquals(1, t.limelight());
    }
}
