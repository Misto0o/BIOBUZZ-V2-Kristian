package org.firstinspires.ftc.teamcode.tuning;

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
 * Source-text guards for tuning/V2FieldCentricTest and tuning/V2LowerMechTest (OpModes can't run
 * on a PC). Code only, comments stripped:
 * - neither imports or uses com.acmerobotics (no Dashboard) or @Config;
 * - the field-centric test only calls Drivetrain's public init / drive, never its motor fields,
 *   DcMotor, setPower or reflection;
 * - the lower-mechanism test never touches the drivetrain, turret, shooter, vision or LEDs;
 * - init() and init_loop() of both send no power, no servo position and no drive() (G403).
 */
public class FieldCentricAndLowerMechSourceTest {

    private static final String DIR = "src/main/java/org/firstinspires/ftc/teamcode/tuning/";
    private static final String FIELD = "V2FieldCentricTest.java";
    private static final String LOWER = "V2LowerMechTest.java";

    static final Pattern DASHBOARD = Pattern.compile("\\bcom\\.acmerobotics\\b|@Config\\b|FtcDashboard|MultipleTelemetry");
    static final Pattern DRIVE_INTERNALS = Pattern.compile(
            "\\b(frontLeftMotor|backLeftMotor|frontRightMotor|backRightMotor|DcMotor\\w*|setPower|getDeclaredField|setAccessible)\\b");
    static final Pattern FIELD_OTHER = Pattern.compile("\\b(Turret|Intake|Transfer|Shooter|Flywheel|Hood|Wedge|Gate|Limelight|ThriftyCam|Vision|Prism|Led)");
    static final Pattern LOWER_FORBIDDEN = Pattern.compile("\\b(Drivetrain|Pinpoint|Turret|Shooter|Flywheel|Hood|Limelight|ThriftyCam|Vision|Prism|Led)");
    static final Pattern MOTION = Pattern.compile("\\.(setPower|setPosition|drive)\\s*\\(");

    static String stripComments(String src) {
        String noBlock = Pattern.compile("/\\*.*?\\*/", Pattern.DOTALL).matcher(src).replaceAll(" ");
        return noBlock.replaceAll("(?m)//.*$", "");
    }

    private static String raw(String name) throws IOException {
        File f = new File(DIR + name);                    // Gradle runs unit tests from the TeamCode folder
        if (!f.isFile()) f = new File("TeamCode/" + DIR + name);
        if (!f.isFile()) fail("Cannot find " + DIR + name + " (working dir " + new File(".").getAbsolutePath() + ")");
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    private static String code(String name) throws IOException {
        return stripComments(raw(name));
    }

    /** Body of "public void <method>()" by brace matching; fails if not found exactly once. */
    static String methodBody(String code, String method) {
        Matcher m = Pattern.compile("public\\s+void\\s+" + method + "\\s*\\(\\s*\\)\\s*\\{").matcher(code);
        if (!m.find()) fail("method " + method + "() not found");
        int start = m.end(), depth = 1, i = start;
        while (i < code.length() && depth > 0) {
            char c = code.charAt(i++);
            if (c == '{') depth++;
            else if (c == '}') depth--;
        }
        if (depth != 0) fail("unbalanced braces in " + method + "()");
        if (m.find()) fail("method " + method + "() found more than once");
        return code.substring(start, i - 1);
    }

    @Test
    public void noDashboardInEither() throws IOException {
        assertFalse(FIELD + " must not use Dashboard", DASHBOARD.matcher(code(FIELD)).find());
        assertFalse(LOWER + " must not use Dashboard", DASHBOARD.matcher(code(LOWER)).find());
    }

    @Test
    public void fieldCentricUsesOnlyDrivetrainPublicApi() throws IOException {
        String c = code(FIELD);
        Matcher m = DRIVE_INTERNALS.matcher(c);
        if (m.find()) fail(FIELD + " touches drivetrain internals / motors: " + m.group());
        assertTrue(c.contains("Drivetrain.getInstance().drive("));
        assertTrue(c.contains("FieldCentricMath.fieldCentricCommand("));
        Matcher o = FIELD_OTHER.matcher(c);
        if (o.find()) fail(FIELD + " must be drivetrain only, found " + o.group());
    }

    @Test
    public void lowerMechTouchesOnlyItsFourDevices() throws IOException {
        Matcher m = LOWER_FORBIDDEN.matcher(code(LOWER));
        if (m.find()) fail(LOWER + " must not reference " + m.group());
    }

    @Test
    public void lowerMechIsMarkedDeletable() throws IOException {
        assertTrue(raw(LOWER).contains("DELETABLE"));
        assertTrue(raw(LOWER).contains("TUNING ONLY"));
        assertTrue(raw(FIELD).contains("TUNING ONLY"));
    }

    @Test
    public void nothingMovesInInit() throws IOException {
        for (String f : new String[]{FIELD, LOWER}) {
            String c = code(f);
            for (String method : new String[]{"init", "init_loop"}) {
                Matcher m = MOTION.matcher(methodBody(c, method));
                if (m.find()) fail(f + " " + method + "() commands motion (G403): " + m.group());
            }
        }
    }

    @Test
    public void tuningGroupAndNames() throws IOException {
        assertTrue(code(FIELD).contains("@TeleOp(name = \"Tune: V2 Field Centric\", group = \"Tuning\")"));
        assertTrue(code(LOWER).contains("@TeleOp(name = \"Tune: V2 Lower Mechanisms\", group = \"Tuning\")"));
    }

    // The patterns can fail, so the tests above can't pass by accident.
    @Test
    public void patternsCatchViolationsAndIgnoreComments() {
        assertTrue(DASHBOARD.matcher("import com.acmerobotics.dashboard.config.Config;").find());
        assertTrue(DASHBOARD.matcher("@Config").find());
        assertTrue(DRIVE_INTERNALS.matcher("frontLeftMotor.setPower(1);").find());
        assertTrue(DRIVE_INTERNALS.matcher("DcMotorEx m;").find());
        assertTrue(LOWER_FORBIDDEN.matcher("Drivetrain.getInstance()").find());
        assertTrue(LOWER_FORBIDDEN.matcher("TurretServos.INSTANCE").find());
        assertTrue(LOWER_FORBIDDEN.matcher("PrismLeds.INSTANCE").find());
        assertTrue(FIELD_OTHER.matcher("Wedge.INSTANCE").find());
        assertFalse(LOWER_FORBIDDEN.matcher(stripComments("// no Drivetrain\n/* Turret, Limelight */")).find());
        String body = methodBody("public void init() { if (a) { b(); } x.setPower(0); }", "init");
        assertTrue(MOTION.matcher(body).find());
        assertEquals(" if (a) { b(); } x.setPower(0); ", body);
    }
}
