package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Match-rule and layout guards on the SOURCE TEXT (review Run 3, item 9), like HardwareNamesSyncTest.
 * - teleop/ (competition OpModes): no FTC Dashboard code at all (com.acmerobotics), per CLAUDE.md
 *   "Competition OpModes must not send Dashboard telemetry or packets" (R704).
 * - Utils/ pure files (Automation, ShooterTables, Aliance): no hardware or android code.
 * - Files with both kinds of code (robot/FlowerWedge, robot/Shooter, robot/V2Turret, Utils/Leds, Vision/Vision): every "SECTION: PURE LOGIC, NO HARDWARE" part uses no SDK hardware type
 *   (com.qualcomm, HardwareMap, DcMotor, Servo, DigitalChannel, ...). Comments and string literals
 *   are ignored there. This replaces the Utils/ folder rule for the logic that moved out of Utils/.
 * Comments are ignored; imports AND fully qualified names in code both count. An exception must be
 * added to the EXCEPTIONS set below on purpose (it is empty: none exist).
 */
public class MatchRuleSourceTest {

    private static final String PKG = "src/main/java/org/firstinspires/ftc/teamcode/";

    /** "folder/File.java" entries allowed to break their folder's rule. None today. */
    private static final Set<String> EXCEPTIONS = Collections.unmodifiableSet(new HashSet<>(Arrays.<String>asList()));

    private static final Pattern DASHBOARD = Pattern.compile("\\bcom\\.acmerobotics\\.");
    private static final Pattern HARDWARE = Pattern.compile("\\b(com\\.qualcomm|android)\\.");

    private static File folder(String rel) {
        File f = new File(PKG + rel);                 // Gradle runs unit tests from the TeamCode folder
        if (!f.isDirectory()) f = new File("TeamCode/" + PKG + rel);
        if (!f.isDirectory()) fail("Cannot find folder " + rel + " (working dir " + new File(".").getAbsolutePath() + ")");
        return f;
    }

    /** Removes block and line comments (strings containing comment markers are not expected here). */
    static String stripComments(String src) {
        String noBlock = Pattern.compile("/\\*.*?\\*/", Pattern.DOTALL).matcher(src).replaceAll(" ");
        return noBlock.replaceAll("(?m)//.*$", "");
    }

    /** "File.java line N: text" for each code line matching p. */
    static List<String> violations(String fileName, String src, Pattern p) {
        List<String> out = new ArrayList<>();
        String[] lines = stripComments(src).split("\n", -1);
        for (int i = 0; i < lines.length; i++) {
            Matcher m = p.matcher(lines[i]);
            if (m.find()) out.add(fileName + " line " + (i + 1) + ": " + lines[i].trim());
        }
        return out;
    }

    private static void checkFolder(String rel, Pattern p, String rule) throws IOException {
        File[] files = folder(rel).listFiles((d, n) -> n.endsWith(".java"));
        assertTrue("no .java files found in " + rel, files != null && files.length > 0);
        List<String> bad = new ArrayList<>();
        for (File f : files) {
            if (EXCEPTIONS.contains(rel + "/" + f.getName())) continue;
            String src = new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
            bad.addAll(violations(rel + "/" + f.getName(), src, p));
        }
        if (!bad.isEmpty()) fail(rule + ":\n" + String.join("\n", bad));
    }

    @Test
    public void teleopHasNoDashboardCode() throws IOException {
        checkFolder("teleop", DASHBOARD,
                "Competition OpModes in teleop/ must not use FTC Dashboard (com.acmerobotics), R704 / CLAUDE.md");
    }

    /** Utils/ files that are hardware wrappers on purpose (12/2026 layout). They hold no robot decisions. */
    static final Set<String> UTILS_HARDWARE = Collections.unmodifiableSet(new HashSet<>(Arrays.asList(
            "Utils/DistanceSensor.java", "Utils/BrushlandColorSensor.java")));

    /**
     * 12/2026 layout: Utils/ also holds the sensor and LED files. Every other Utils/ file is still pure, so a
     * new file is checked unless it is added to UTILS_HARDWARE or MECHANISM_FILES on purpose.
     */
    @Test
    public void utilsHasNoHardwareOrAndroidCode() throws IOException {
        List<String> bad = new ArrayList<>(), pure = new ArrayList<>();
        for (File f : folder("Utils").listFiles((d, n) -> n.endsWith(".java"))) {
            String rel = "Utils/" + f.getName();
            if (UTILS_HARDWARE.contains(rel) || Arrays.asList(MECHANISM_FILES).contains(rel)) continue;
            pure.add(rel);
            String src = read(rel);
            bad.addAll(violations(rel, src, HARDWARE));
            if (rel.equals("Utils/Automation.java")) bad.addAll(pureSectionViolations(rel, PURE_BANNER + src));
        }
        if (!bad.isEmpty()) fail("pure Utils/ files must have no hardware code:\n" + String.join("\n", bad));
        assertTrue("Automation must be checked", pure.contains("Utils/Automation.java"));
        assertEquals("Automation, ShooterTables, Aliance", 3, pure.size());
    }

    /** Makes the section checker read a whole file as one pure section. */
    private static final String PURE_BANNER = "// SECTION: PURE LOGIC, NO HARDWARE\n";

    @Test
    public void noExceptionsAreListed() {
        assertEquals("exceptions must be reviewed and listed in REVIEW_REPORT.md", 0, EXCEPTIONS.size());
    }

    // ── The checker itself can fail (so the two tests above can't pass by accident) ──

    @Test
    public void checkerFindsImportsAndQualifiedNames() {
        assertEquals(1, violations("X.java", "import com.acmerobotics.dashboard.FtcDashboard;\n", DASHBOARD).size());
        assertEquals(1, violations("X.java", "class X { Object o = com.acmerobotics.dashboard.FtcDashboard.getInstance(); }", DASHBOARD).size());
        assertEquals(1, violations("X.java", "import com.qualcomm.robotcore.hardware.DcMotor;\n", HARDWARE).size());
        assertEquals(1, violations("X.java", "import android.graphics.Color;\n", HARDWARE).size());
        assertEquals(1, violations("X.java", "import static android.os.SystemClock.sleep;\n", HARDWARE).size());
    }

    @Test
    public void checkerIgnoresCommentsAndLookalikes() {
        assertEquals(0, violations("X.java", "// uses com.acmerobotics.dashboard in tuning only\n", DASHBOARD).size());
        assertEquals(0, violations("X.java", "/* android.graphics.Color\n com.qualcomm.X */ class X {}", HARDWARE).size());
        assertEquals(0, violations("X.java", "import org.firstinspires.ftc.teamcode.Utils.IntakeLogic;\n", HARDWARE).size());
        assertEquals(0, violations("X.java", "int notandroid = 0; double xandroid.y;\n", HARDWARE).size());
    }

    // ════════════════════════════════════════════════════════════════════════
    // PURE-LOGIC SECTIONS OF THE MECHANISM FILES (Run 2 consolidation)
    // ════════════════════════════════════════════════════════════════════════

    /** Mechanism files: each has a "SECTION: PURE LOGIC, NO HARDWARE" part and a "SECTION: HARDWARE" part. */
    static final String[] MECHANISM_FILES = {
            "robot/FlowerWedge.java", "robot/Shooter.java", "robot/V2Turret.java",
            "Utils/Leds.java", "Vision/Vision.java"};

    /** A section starts on a line holding only this marker comment (the banner text mentioning it does not count). */
    static final Pattern PURE_MARKER = Pattern.compile("^\\s*// SECTION: PURE LOGIC, NO HARDWARE\\s*$");
    /** Any section marker line ends the section before it. */
    static final Pattern ANY_MARKER = Pattern.compile("^\\s*// SECTION: [A-Z ,]+\\s*$");

    /** SDK hardware / vision / OpMode packages and types that pure logic must not use. */
    static final Pattern HARDWARE_TYPES = Pattern.compile(
            "\\b(com\\.qualcomm|android|org\\.firstinspires\\.ftc\\.robotcore|org\\.firstinspires\\.ftc\\.vision"
                    + "|org\\.opencv|org\\.firstinspires\\.ftc\\.teamcode\\.Prism)\\."
                    + "|\\b(HardwareMap|HardwareDevice|DcMotor\\w*|Servo\\w*|CRServo\\w*|DigitalChannel\\w*|AnalogInput"
                    + "|ColorSensor|DistanceSensor|NormalizedColorSensor|RevColorSensorV3|TouchSensor|I2cDevice\\w*"
                    + "|VoltageSensor|IMU|Limelight3A|GoBildaPinpointDriver|GoBildaPrismDriver|PrismAnimations"
                    + "|WebcamName|VisionPortal|ColorBlobLocatorProcessor|OpMode|LinearOpMode|Gamepad|Telemetry)\\b");

    /** Source with comments and string / char literals blanked (newlines kept, so line numbers stay). */
    static String codeOnly(String src) {
        StringBuilder out = new StringBuilder(src.length());
        int i = 0, n = src.length();
        while (i < n) {
            char c = src.charAt(i);
            char next = i + 1 < n ? src.charAt(i + 1) : '\0';
            if (c == '/' && next == '/') {
                while (i < n && src.charAt(i) != '\n') i++;
            } else if (c == '/' && next == '*') {
                int end = src.indexOf("*/", i + 2);
                end = end < 0 ? n : end + 2;
                for (int k = i; k < end; k++) if (src.charAt(k) == '\n') out.append('\n');
                i = end;
            } else if (c == '"' || c == '\'') {
                int k = i + 1;
                while (k < n && src.charAt(k) != c) k += src.charAt(k) == '\\' ? 2 : 1;
                out.append(c).append(c);
                i = Math.min(k + 1, n);
            } else {
                out.append(c);
                i++;
            }
        }
        return out.toString();
    }

    /** The raw text of every pure-logic section, in file order (empty list if there is none). */
    static List<String> pureSections(String src) {
        List<String> sections = new ArrayList<>();
        StringBuilder cur = null;
        for (String line : src.split("\n", -1)) {
            if (ANY_MARKER.matcher(line).matches()) {
                if (cur != null) sections.add(cur.toString());
                cur = PURE_MARKER.matcher(line).matches() ? new StringBuilder() : null;
                continue;
            }
            if (cur != null) cur.append(line).append('\n');
        }
        if (cur != null) sections.add(cur.toString());
        return sections;
    }

    /** "File.java pure section K line N: text" for each hardware type used in a pure-logic section. */
    static List<String> pureSectionViolations(String fileName, String src) {
        List<String> out = new ArrayList<>();
        List<String> sections = pureSections(src);
        for (int s = 0; s < sections.size(); s++) {
            String[] lines = codeOnly(sections.get(s)).split("\n", -1);
            for (int i = 0; i < lines.length; i++) {
                Matcher m = HARDWARE_TYPES.matcher(lines[i]);
                if (m.find()) out.add(fileName + " pure section " + (s + 1) + " line " + (i + 1) + ": "
                        + m.group() + " in \"" + lines[i].trim() + "\"");
            }
        }
        return out;
    }

    private static String read(String rel) throws IOException {
        File f = new File(PKG + rel);                 // Gradle runs unit tests from the TeamCode folder
        if (!f.isFile()) f = new File("TeamCode/" + PKG + rel);
        if (!f.isFile()) fail("Cannot find " + rel + " (working dir " + new File(".").getAbsolutePath() + ")");
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    @Test
    public void pureLogicSectionsHaveNoHardwareTypes() throws IOException {
        List<String> bad = new ArrayList<>();
        for (String rel : MECHANISM_FILES) bad.addAll(pureSectionViolations(rel, read(rel)));
        // The turret pit tools are pure logic too (whole file), although they live in tuning/.
        bad.addAll(pureSectionViolations("tuning/TurretTools.java", PURE_BANNER + read("tuning/TurretTools.java")));
        if (!bad.isEmpty()) fail("A PURE LOGIC section uses an SDK hardware type (keep it unit-testable):\n"
                + String.join("\n", bad));
    }

    /** So the check above can't pass because a marker was renamed or a section emptied. */
    @Test
    public void everyMechanismFileHasPureAndHardwareSections() throws IOException {
        for (String rel : MECHANISM_FILES) {
            String src = read(rel);
            List<String> pure = pureSections(src);
            assertEquals(rel + ": expected exactly one PURE LOGIC section", 1, pure.size());
            assertTrue(rel + ": the PURE LOGIC section holds no class",
                    Pattern.compile("\\bclass\\s+\\w+").matcher(codeOnly(pure.get(0))).find());
            assertTrue(rel + ": no \"// SECTION: HARDWARE\" marker line",
                    Pattern.compile("(?m)^\\s*// SECTION: HARDWARE\\s*$").matcher(src).find());
        }
    }

    // The section checker itself can fail, and only for code inside a PURE LOGIC section.
    @Test
    public void sectionCheckerCatchesHardwareOnlyInPureSections() {
        String pureBad = "class X {\n    // SECTION: PURE LOGIC, NO HARDWARE\n    static class A { DcMotor m; }\n"
                + "    // SECTION: HARDWARE\n    static class B { DcMotor m; HardwareMap h; }\n}\n";
        assertEquals(1, pureSectionViolations("X.java", pureBad).size());

        String fqn = "// SECTION: PURE LOGIC, NO HARDWARE\nclass A { com.qualcomm.robotcore.hardware.Servo s; }\n";
        assertEquals(1, pureSectionViolations("X.java", fqn).size());
        for (String type : new String[]{"HardwareMap", "Servo", "CRServo", "DigitalChannel", "AnalogInput",
                "DcMotorEx", "WebcamName", "VisionPortal", "GoBildaPrismDriver", "Telemetry"}) {
            assertEquals(type, 1, pureSectionViolations("X.java",
                    "// SECTION: PURE LOGIC, NO HARDWARE\nclass A { " + type + " x; }\n").size());
        }

        String clean = "// SECTION: PURE LOGIC, NO HARDWARE\nclass A {\n"
                + "    // a HardwareMap in a comment\n    /* DcMotor m; */\n    String s = \"Servo DigitalChannel\";\n"
                + "    char c = '\"'; int servoCount; TurretServos t; boolean isHardwareMapped;\n}\n"
                + "// SECTION: HARDWARE\nclass B { DcMotor m; }\n";
        assertEquals(0, pureSectionViolations("X.java", clean).size());

        // The banner text that mentions a marker inside a sentence is not a marker.
        String banner = "// Layout: \"SECTION: PURE LOGIC, NO HARDWARE\" first\nclass A { DcMotor m; }\n";
        assertEquals(0, pureSections(banner).size());
    }
}
