package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.SourceText;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Source guards for the tuning OpModes (they can't run on a PC). Replaces FieldCentricAndLowerMechSourceTest:
 * its field-centric checks are kept here, and its lower-mechanism checks now cover V2LowerBodyTest.
 */
public class TuningOpModesSourceTest {

    static final Pattern DASHBOARD = Pattern.compile("\\bcom\\.acmerobotics\\b|@Config\\b|FtcDashboard|MultipleTelemetry");
    static final Pattern MOTION = Pattern.compile(
            "\\.(setPower|setPosition|drive|apply|on|reverse|manual|command|commandOne)\\s*\\(|\\b\\w+Step\\s*\\(");
    static final Pattern DRIVE_INTERNALS = Pattern.compile(
            "\\b(frontLeftMotor|backLeftMotor|frontRightMotor|backRightMotor|DcMotor\\w*|setPower|getDeclaredField|setAccessible)\\b");
    static final Pattern FIELD_OTHER = Pattern.compile(
            "\\b(Turret|Intake|Transfer|Shooter|Flywheel|Hood|FlowerWedge|Wedge|Gate|Limelight|ThriftyCam|Vision|Prism|Led)");

    /** Every tuning OpMode that moves something: each must drive from the sticks too. */
    static final String[] MOVING = { "V2LowerBodyTest", "V2ServoZero", "V2TurretTest", "V2ShooterDataCollection",
            "throwaway/V2DriveTest", "throwaway/V2FieldCentricTest" };
    /** Every tuning OpMode that moves nothing. */
    static final String[] READ_ONLY = { "V2ConfigCheck", "V2BallSensorTuning", "V2ColorSensorTuning", "V2LedTuning",
            "V2CameraTuning", "throwaway/V2PinpointCheck", "throwaway/V2DriftLogger" };
    /** Pure helper classes, not OpModes: checked by helpersAreNotOpModes. */
    static final String[] HELPERS = { "TurretTools" };

    private static String code(String name) throws IOException { return SourceText.code("tuning/" + name + ".java"); }

    @Test
    public void everyTuningFileIsInOneList() {
        Set<String> listed = new HashSet<>(Arrays.asList(MOVING)), found = new HashSet<>();
        listed.addAll(Arrays.asList(READ_ONLY));
        listed.addAll(Arrays.asList(HELPERS));
        for (String dir : new String[]{"", "throwaway/"}) {
            for (File f : SourceText.file("tuning/" + dir).listFiles()) {
                if (f.getName().endsWith(".java")) found.add(dir + f.getName().replace(".java", ""));
            }
        }
        assertEquals("add a new OpMode to MOVING or READ_ONLY", listed, found);
    }

    /** So an OpMode can't skip the checks below by being listed as a helper. */
    @Test
    public void helpersAreNotOpModes() throws IOException {
        for (String n : HELPERS) {
            Matcher m = Pattern.compile("@TeleOp|@Autonomous|\\bOpMode\\b|HardwareMap|\\.(setPower|setPosition|drive)\\s*\\(")
                    .matcher(code(n));
            if (m.find()) fail(n + " must be a pure helper: " + m.group());
        }
    }

    @Test
    public void movingOpModesDriveFromTheSticks() throws IOException {
        for (String n : MOVING) {
            String c = code(n);
            assertTrue(n + " must init the drivetrain", c.contains("Drivetrain.getInstance().init(hardwareMap)"));
            assertTrue(n + " must drive", c.contains("Drivetrain.getInstance().drive("));
            for (String s : new String[]{"-gamepad1.left_stick_y", "gamepad1.left_stick_x", "gamepad1.right_stick_x"}) {
                assertTrue(n + " must read " + s, c.contains(s));
            }
            assertTrue(n + ": a missing drivetrain must not crash init",
                    Pattern.compile("try\\s*\\{\\s*Drivetrain\\.getInstance\\(\\)\\.init").matcher(c).find());
        }
    }

    @Test
    public void readOnlyOpModesMoveNothing() throws IOException {
        for (String n : READ_ONLY) {
            Matcher m = Pattern.compile("\\.(setPower|setPosition|drive)\\s*\\(|Drivetrain\\.getInstance").matcher(code(n));
            if (m.find()) fail(n + " must move nothing: " + m.group());
        }
        assertFalse("config check sets no direction or mode",
                Pattern.compile("\\.(setDirection|setMode|setZeroPowerBehavior)\\s*\\(").matcher(code("V2ConfigCheck")).find());
    }

    @Test
    public void nothingMovesInInit() throws IOException {
        for (String n : MOVING) {
            String c = code(n);
            for (String method : new String[]{"init", "init_loop"}) {
                Matcher m = MOTION.matcher(SourceText.body(c, method));
                if (m.find()) fail(n + " " + method + "() commands motion (G403): " + m.group());
            }
        }
    }

    @Test
    public void opModeNamesAreUniqueAndInTheTuningGroup() throws IOException {
        Map<String, String> seen = new HashMap<>();
        for (String[] list : new String[][]{MOVING, READ_ONLY}) {
            for (String n : list) {
                Matcher m = Pattern.compile("@TeleOp\\(name = \"(Tune: V2 [^\"]+)\", group = \"Tuning\"\\)").matcher(code(n));
                assertTrue(n + " needs a \"Tune: V2 ...\" name in the Tuning group", m.find());
                String other = seen.put(m.group(1), n);
                if (other != null) fail(other + " and " + n + " have the same OpMode name");
            }
        }
    }

    @Test
    public void newBenchTestsUseNoDashboard() throws IOException {
        for (String n : new String[]{"V2LowerBodyTest", "V2ServoZero", "V2ConfigCheck", "throwaway/V2FieldCentricTest"}) {
            assertFalse(n + " must not use Dashboard", DASHBOARD.matcher(code(n)).find());
        }
    }

    @Test
    public void fieldCentricUsesOnlyDrivetrainPublicApi() throws IOException {
        String c = code("throwaway/V2FieldCentricTest");
        Matcher m = DRIVE_INTERNALS.matcher(c);
        if (m.find()) fail("V2FieldCentricTest touches drivetrain internals / motors: " + m.group());
        assertTrue(c.contains("FieldCentricMath.fieldCentricCommand("));
        Matcher o = FIELD_OTHER.matcher(c);
        if (o.find()) fail("V2FieldCentricTest must be drivetrain only, found " + o.group());
    }

    @Test
    public void lowerBodyTransferIsAlwaysLimitedAndHoldToRun() throws IOException {
        String c = code("V2LowerBodyTest");
        assertFalse("no raw writes", Pattern.compile("\\.(setPower|setPosition|setDir)\\s*\\(").matcher(c).find());
        String t = SourceText.body(c, "transferStep");
        assertTrue(t.contains("if (fwd == rev) Transfer.INSTANCE.stop();"));
        assertTrue(t.contains("else Transfer.INSTANCE.manual(fwd ? transferPower : -transferPower, gateForTransfer());"));
        assertTrue("open only if commanded open AND the position is known",
                c.contains("boolean known = openConfirmed || gateOpenPos == Gate.OPEN_POS;"));
        String g = SourceText.body(c, "gateStep");
        assertEquals("a step and a close both cancel the confirmation", 3, g.split("openConfirmed = false;", -1).length);
        assertTrue(SourceText.body(c, "stop").contains("Transfer.INSTANCE.stop()"));
    }

    @Test
    public void onlyTheLowerBodyTestUsesManualGateAndTransfer() throws IOException {
        for (String[] list : new String[][]{MOVING, READ_ONLY}) {
            for (String n : list) {
                if (n.equals("V2LowerBodyTest")) continue;
                assertFalse(n, Pattern.compile("(Transfer|Gate)\\.INSTANCE\\.manual").matcher(code(n)).find());
            }
        }
    }

    @Test
    public void servoZeroSendsAPositionOnlyAfterSquare() throws IOException {
        String c = code("V2ServoZero");
        assertEquals("one place sends positions", 2, c.split("\\.setPosition\\(", -1).length);
        assertTrue(SourceText.body(c, "positionStep").contains("if (send || (armed[i] && up != down)) servo[i].setPosition(value[i]);"));
        assertTrue("says continuous servos cannot be zeroed", c.contains("CANNOT BE ZEROED"));
        assertTrue(c.contains("spinSent = plus == minus ? 0.0"));
        Set<String> names = new HashSet<>();
        for (V2ServoZero.Item i : V2ServoZero.ITEMS) {
            names.add(i.name);
            assertEquals(i.name + ": only the turret servos are continuous", i.name.startsWith("turretServo"), i.continuous);
        }
        assertEquals(new HashSet<>(Arrays.asList("gate", "wedgeLeft", "wedgeRight", "hood", "turretServoA", "turretServoB")), names);
    }

    @Test
    public void everyScreenShowsItsButtons() throws IOException {
        for (String n : new String[]{"V2LowerBodyTest", "V2ServoZero", "V2TurretTest", "V2ShooterDataCollection"}) {
            assertTrue(n, code(n).contains("for (String b : BUTTONS) telemetry.addLine(b);"));
        }
        Map<String, String> label = new HashMap<>();
        label.put("triangle", "Triangle");
        label.put("circle", "Circle");
        label.put("square", "Square");
        label.put("cross", "Cross");
        label.put("options", "Options");
        label.put("right_trigger", "Right trigger");
        label.put("left_trigger", "Left trigger");
        label.put("right_bumper", "RB");
        label.put("left_bumper", "LB");
        label.put("dpad_up", "Dpad up");
        label.put("dpad_down", "Dpad up / down");
        label.put("dpad_left", "Dpad left");
        label.put("dpad_right", "Dpad left / right");
        label.put("share", "Share");
        label.put("right_stick_button", "Right stick BUTTON");
        checkLabels("V2LowerBodyTest", V2LowerBodyTest.BUTTONS, label);
        checkLabels("V2ServoZero", V2ServoZero.BUTTONS, label);
        checkLabels("V2TurretTest", V2TurretTest.BUTTONS, label);
        checkLabels("V2ShooterDataCollection", V2ShooterDataCollection.BUTTONS, label);
    }

    private static void checkLabels(String n, String[] buttons, Map<String, String> label) throws IOException {
        String screen = String.join("\n", buttons);
        assertTrue(n + " sticks", screen.contains("Sticks = drive"));
        Matcher m = Pattern.compile("\\bgamepad1\\.(\\w+)").matcher(code(n));
        while (m.find()) {
            String f = m.group(1);
            if (f.startsWith("rumble") || f.endsWith("stick_x") || f.endsWith("stick_y")) continue;
            assertTrue(n + ": no label known for " + f, label.containsKey(f));
            assertTrue(n + " screen must show " + label.get(f), screen.contains(label.get(f)));
        }
    }

    // The patterns can fail, so the tests above can't pass by accident.
    @Test
    public void patternsCatchViolations() {
        assertTrue(DASHBOARD.matcher("import com.acmerobotics.dashboard.config.Config;").find());
        assertTrue(DRIVE_INTERNALS.matcher("DcMotorEx m;").find());
        assertTrue(FIELD_OTHER.matcher("FlowerWedge.INSTANCE").find());
        assertTrue(MOTION.matcher("Gate.INSTANCE.manual(x, 0.5);").find());
        assertTrue(MOTION.matcher(SourceText.body("public void init() { if (a) { b(); } x.setPower(0); }", "init")).find());
        assertEquals(" if (a) { b(); } ", SourceText.body("void init() { if (a) { b(); } }", "init"));
    }
}
