package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.fail;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** Reads the robot code as TEXT for the source guards (an OpMode can't run on a PC). Not a test itself. */
public final class SourceText {

    private static final String ROOT = "src/main/java/org/firstinspires/ftc/teamcode/";

    private SourceText() {}

    /** File or folder under the teamcode folder. */
    public static File file(String rel) {
        File f = new File(ROOT + rel);                // Gradle runs unit tests from the TeamCode folder
        if (!f.exists()) f = new File("TeamCode/" + ROOT + rel);
        if (!f.exists()) fail("Cannot find " + ROOT + rel + " (working dir " + new File(".").getAbsolutePath() + ")");
        return f;
    }

    /** The file without comments. */
    public static String code(String rel) throws IOException {
        return stripComments(new String(Files.readAllBytes(file(rel).toPath()), StandardCharsets.UTF_8));
    }

    public static String stripComments(String src) {
        String noBlock = Pattern.compile("/\\*.*?\\*/", Pattern.DOTALL).matcher(src).replaceAll(" ");
        return noBlock.replaceAll("(?m)//.*$", "");
    }

    /** Body of "void method(...)" by brace matching; fails if not found exactly once. */
    public static String body(String code, String method) {
        Matcher m = Pattern.compile("\\bvoid\\s+" + method + "\\s*\\([^)]*\\)\\s*\\{").matcher(code);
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
}
