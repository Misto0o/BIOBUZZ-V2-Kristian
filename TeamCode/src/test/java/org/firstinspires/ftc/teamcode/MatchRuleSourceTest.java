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
 * - Utils/ (pure logic): no com.qualcomm or android code, per CLAUDE.md "Pure logic goes in Utils/
 *   with no hardware imports".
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

    @Test
    public void utilsHasNoHardwareOrAndroidCode() throws IOException {
        checkFolder("Utils", HARDWARE,
                "Utils/ is pure logic: no com.qualcomm or android code (CLAUDE.md code layout)");
    }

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
}
