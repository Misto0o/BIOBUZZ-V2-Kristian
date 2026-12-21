package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.DriveCheck;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.ProtectedNames;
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
        // Drivetrain.java sets each direction from its own constant (FL_DIR, BL_DIR, FR_DIR, BR_DIR) and
        // the Drive Test prints a constant line to flip. Each field must have exactly one
        // "field.setDirection(ITS_CONSTANT);" line, and each constant exactly one declaration holding
        // FORWARD or REVERSE, written in the same form the Drive Test prints.
        String rel = "robot/Drivetrain.java";
        List<String> l = lines(rel);
        for (int i = 0; i < 4; i++) {
            String field = DriveCheck.FIELD_NAMES[i];
            String constant = V2DriveTest.DIR_CONSTANTS[i];
            String name = ProtectedNames.DRIVE[i];

            expectOne(rel, Pattern.compile(Pattern.quote(field) + "\\.setDirection\\(\\s*(\\w+)\\s*\\);"),
                    constant, field + " setDirection constant");

            Pattern decl = Pattern.compile("\\b" + Pattern.quote(constant)
                    + "\\s*=\\s*DcMotor\\.Direction\\.(FORWARD|REVERSE)\\s*;");
            String value = null;
            int count = 0;
            for (int n = 0; n < l.size(); n++) {
                Matcher m = decl.matcher(l.get(n));
                if (m.find()) {
                    count++;
                    value = m.group(1);
                    String printed = V2DriveTest.directionConstantLine(name, value);
                    if (!l.get(n).contains(printed)) {
                        fail(rel + " line " + (n + 1) + " does not contain the Drive Test's line \"" + printed
                                + "\" (the printed format drifted from the file)");
                    }
                }
            }
            if (count != 1) {
                fail(rel + ": expected exactly 1 line '" + constant + " = DcMotor.Direction.X;', found " + count);
            }
            String opposite = "FORWARD".equals(value) ? "REVERSE" : "FORWARD";
            assertEquals(constant + " = DcMotor.Direction." + opposite, V2DriveTest.flipConstantLine(name, value));
        }
    }

    @Test
    public void driveTestAdvicePrintsConstantLine() {
        DriveCheck.Results r = new DriveCheck.Results();
        r.recordMotor("fr", DriveCheck.Verdict.BACKWARD);
        String advice = V2DriveTest.motorAdvice(r, "fr", "FORWARD");
        org.junit.Assert.assertTrue(advice, advice.contains("FR_DIR = DcMotor.Direction.REVERSE"));
        org.junit.Assert.assertTrue(advice, advice.contains("re-run the COMPOSITE"));
        org.junit.Assert.assertFalse("old setDirection format printed: " + advice, advice.contains(".setDirection("));
        assertEquals("not run", V2DriveTest.motorAdvice(r, "fl", "FORWARD"));
        r.recordMotor("fl", DriveCheck.Verdict.FORWARD);
        assertEquals("OK (rolls the robot forward)", V2DriveTest.motorAdvice(r, "fl", "REVERSE"));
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

    /**
     * Ball-count rework (intentional change): the 4 REV Color Sensor V3 names (I2C) were removed and
     * entryBeam + exitSensor1..4 (digital), prism (I2C) and "Webcam 1" were added: 22 -> 25 names,
     * I2C 5 -> 2 (pinpoint + prism), digital 0 -> 5, webcam 0 -> 1. Motors, servos, analog and
     * Limelight are unchanged.
     * Turret 3 -> 2 servos (intentional change, mechanical team 12/2026: the super servos did not
     * arrive; 2 Axons in CR mode): turretServoC removed, 25 -> 24 names, servos 7 -> 6.
     */
    @Test
    public void configCheckTable() {
        V2ConfigCheck.Entry[] e = V2ConfigCheck.ENTRIES;
        assertEquals(24, e.length);
        String[] names = new String[e.length];
        BringUpLogic.Tally t = new BringUpLogic.Tally();
        for (int i = 0; i < e.length; i++) {
            names[i] = e[i].name;
            t.add(e[i].kind);
        }
        assertNull("duplicate name", BringUpLogic.firstDuplicate(names));
        assertEquals(8, t.motors());
        assertEquals(6, t.servos());
        assertEquals(2, t.i2c());
        assertEquals(1, t.analog());
        assertEquals(1, t.limelight());
        assertEquals(5, t.digital());
        assertEquals(1, t.webcam());
        assertEquals(0, t.get(BringUpLogic.Kind.COLOR_V3));
        java.util.List<String> l = java.util.Arrays.asList(names);
        for (String n : new String[]{"entryBeam", "exitSensor1", "exitSensor2", "exitSensor3", "exitSensor4",
                "prism", "Webcam 1"}) {
            org.junit.Assert.assertTrue("config check must list " + n, l.contains(n));
        }
        for (String n : new String[]{"intakeColorSensor", "intakeColorSensor2", "magazineColorSensor",
                "magazineColorSensor2", "turretServoC"}) {
            org.junit.Assert.assertFalse("removed REV sensor still listed: " + n, l.contains(n));
        }
    }

    /** Turret 3 -> 2 servos: exactly turretServoA / turretServoB, one direction per servo. */
    @Test
    public void turretHasTwoServosWithOneDirectionEach() {
        org.junit.Assert.assertArrayEquals(new String[]{"turretServoA", "turretServoB"},
                org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.TurretServos.SERVO_NAMES);
        assertEquals(org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.TurretServos.SERVO_NAMES.length,
                org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.TurretServos.SERVO_DIRECTIONS.length);
    }
}
