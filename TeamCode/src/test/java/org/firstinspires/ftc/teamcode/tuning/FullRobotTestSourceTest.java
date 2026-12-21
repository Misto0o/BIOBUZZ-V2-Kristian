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
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Source-text guards for tuning/V2FullRobotTest ("Tune: V2 Full Robot Test"; OpModes can't run on a
 * PC). Code only, comments stripped:
 * - no Dashboard (R704), Tuning group, OpMode name unique in TeamCode;
 * - init() / init_loop() command nothing (G403) and never call the loop steps;
 * - the gate and the transfer are commanded ONLY through the controller output (apply) or the
 *   zero-power stop(): no setPower / setPosition / setDir / Gate command / GateCommand.OPEN, no raw
 *   hardwareMap.get (wrappers only, so no new config names);
 * - fire = the real controller's fire override, powers from the TransferMotor constants;
 * - drive is guarded and runs before the mechanisms, which are each guarded;
 * - every gamepad control the code reads is in the on-screen LEGEND.
 */
public class FullRobotTestSourceTest {

    private static final String ROOT = "src/main/java/org/firstinspires/ftc/teamcode/";
    private static final String FILE = "tuning/V2FullRobotTest.java";
    private static final String NAME = "Tune: V2 Full Robot Test";

    static final Pattern RAW_WRITE = Pattern.compile("\\.(setPower|setPosition|setDir)\\s*\\(");
    static final Pattern GATE_BYPASS = Pattern.compile(
            "TransferMotor\\.INSTANCE\\.setDir\\s*\\(|Gate\\.INSTANCE\\.command\\s*\\(|GateCommand\\.OPEN|Gate\\.positionFor\\s*\\(");
    static final Pattern INIT_MOTION = Pattern.compile(
            "\\.(setPower|setPosition|drive|apply|on|reverse|command|setPositions)\\s*\\(|\\b(driveStep|intakeStep|wedgeStep)\\s*\\(");
    static final Pattern GAMEPAD_FIELD = Pattern.compile("\\bgamepad1\\.(\\w+)");

    private static File file(String rel) {
        File f = new File(ROOT + rel);                      // Gradle runs unit tests from the TeamCode folder
        if (!f.isFile() && !f.isDirectory()) f = new File("TeamCode/" + ROOT + rel);
        if (!f.exists()) fail("Cannot find " + ROOT + rel + " (working dir " + new File(".").getAbsolutePath() + ")");
        return f;
    }

    private static String code() throws IOException {
        return FieldCentricAndLowerMechSourceTest.stripComments(
                new String(Files.readAllBytes(file(FILE).toPath()), StandardCharsets.UTF_8));
    }

    private static String body(String c, String method) {
        // private helper methods: same brace matching as methodBody, for "private void x(...)".
        Matcher m = Pattern.compile("private\\s+void\\s+" + method + "\\s*\\([^)]*\\)\\s*\\{").matcher(c);
        if (!m.find()) fail("method " + method + " not found");
        int start = m.end(), depth = 1, i = start;
        while (i < c.length() && depth > 0) {
            char ch = c.charAt(i++);
            if (ch == '{') depth++;
            else if (ch == '}') depth--;
        }
        return c.substring(start, i - 1);
    }

    @Test
    public void noDashboard() throws IOException {
        assertFalse(FieldCentricAndLowerMechSourceTest.DASHBOARD.matcher(code()).find());
    }

    @Test
    public void tuningGroupAndUniqueName() throws IOException {
        assertTrue(code().contains("@TeleOp(name = \"" + NAME + "\", group = \"Tuning\")"));
        int count = 0;
        for (File f : javaFiles(file(""))) {
            String src = new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
            Matcher m = Pattern.compile("name\\s*=\\s*\"" + Pattern.quote(NAME) + "\"").matcher(src);
            while (m.find()) count++;
        }
        assertEquals("OpMode name must be unique", 1, count);
    }

    @Test
    public void nothingMovesInInit() throws IOException {
        String c = code();
        for (String method : new String[]{"init", "init_loop"}) {
            Matcher m = INIT_MOTION.matcher(FieldCentricAndLowerMechSourceTest.methodBody(c, method));
            if (m.find()) fail(method + "() commands motion or runs a loop step (G403): " + m.group());
        }
    }

    @Test
    public void gateAndTransferOnlyThroughTheController() throws IOException {
        String c = code();
        Matcher w = RAW_WRITE.matcher(c);
        if (w.find()) fail("direct actuator write in " + FILE + ": " + w.group());
        Matcher b = GATE_BYPASS.matcher(c);
        if (b.find()) fail("interlock bypass in " + FILE + ": " + b.group());
        assertFalse("wrappers only: no raw hardwareMap.get (no new config names)", c.contains("hardwareMap.get("));
        assertTrue(c.contains("TransferMotor.INSTANCE.apply(itcOut)"));
        assertTrue(c.contains("Gate.INSTANCE.apply(itcOut)"));
        assertOnlyCalls(c, "TransferMotor\\.INSTANCE", new HashSet<>(Arrays.asList("init", "apply", "stop", "getLastPower")));
        assertOnlyCalls(c, "Gate\\.INSTANCE", new HashSet<>(Arrays.asList("init", "apply", "isConfigured", "getLastCommand")));
    }

    @Test
    public void fireIsTheRealControllerOverride() throws IOException {
        String c = code();
        assertTrue(c.contains("itcOut = itc.update(in)"));
        assertTrue(c.contains("in.fireOverride = run && lb && gamepad1.cross"));
        assertTrue(c.contains("in.gateConfigured = gateOk && Gate.INSTANCE.isConfigured()"));
        assertTrue(c.contains("c.transferFullPower = TransferMotor.POWER"));
        assertTrue(c.contains("c.transferLowPower = TransferMotor.INTAKE_TRANSFER_POWER"));
        assertTrue(c.contains("c.digitalCounter = BallSensors.counterConfig()"));
        assertTrue("SHOOT only while LB is held", c.contains("in.mode = run && lb ? RobotMode.SHOOT : RobotMode.INTAKE"));
    }

    @Test
    public void driveIsGuardedAndIndependent() throws IOException {
        String c = code();
        String loop = FieldCentricAndLowerMechSourceTest.methodBody(c, "loop");
        int drive = loop.indexOf("driveStep()");
        assertTrue("loop() must call driveStep()", drive >= 0);
        assertTrue("drive before the mechanisms", drive < loop.indexOf("intakeStep()") && drive < loop.indexOf("wedgeStep("));
        assertTrue("intakeStep guarded", Pattern.compile("try\\s*\\{\\s*intakeStep\\(\\);").matcher(loop).find());
        assertTrue("wedgeStep guarded", Pattern.compile("try\\s*\\{\\s*wedgeStep\\(").matcher(loop).find());
        String d = body(c, "driveStep");
        assertTrue(d.contains("if (!driveOk) return;"));
        assertTrue(Pattern.compile("try\\s*\\{\\s*Drivetrain\\.getInstance\\(\\)\\.drive\\(").matcher(d).find());
        assertTrue("robot-centric through the existing helper", d.contains("FieldCentricMath.robotCentricCommand("));
        assertFalse("robot-centric only", c.contains("fieldCentricCommand"));
        assertTrue("safety stop zeroes the drive", d.contains("stopped ? new double[]{0.0, 0.0, 0.0}"));
    }

    @Test
    public void wedgeUsesTheWedgeClassAndItsMeanings() throws IOException {
        String w = body(code(), "wedgeStep");
        assertTrue(w.contains("if (upEdge && !downEdge) wedgeRequested = WedgeState.DOWN;"));
        assertTrue(w.contains("else if (downEdge && !upEdge) wedgeRequested = WedgeState.UP;"));
        assertTrue(w.contains("Wedge.outputFor(wedgeRequested)"));
        assertTrue(w.contains("if (wedgeOk && Wedge.positionsSet()) Wedge.INSTANCE.command(wedgeOut);"));
    }

    @Test
    public void requiredWarningTexts() throws IOException {
        assertEquals("FIRING BLOCKED: set gate open position", V2FullRobotTest.FIRING_BLOCKED);
        assertTrue(V2FullRobotTest.WEDGE_NOT_SET.startsWith("WEDGE POSITIONS NOT SET"));
        assertTrue("points at the real wedge tool", V2FullRobotTest.WEDGE_NOT_SET.contains("Tune: V2 Wedge"));
        String show = body(code(), "show");
        assertTrue(show.contains("telemetry.addLine(FIRING_BLOCKED)"));
        assertTrue(show.contains("telemetry.addLine(WEDGE_NOT_SET)"));
        assertTrue(show.contains("for (String line : LEGEND) telemetry.addLine(line)"));
        assertTrue("default speed cap is a safe small value", V2FullRobotTest.DRIVE_SPEED_CAP > 0 && V2FullRobotTest.DRIVE_SPEED_CAP <= 0.5);
    }

    @Test
    public void everyControlIsInTheLegend() throws IOException {
        Map<String, String> legendFor = new HashMap<>();
        legendFor.put("left_stick_y", "Left stick");
        legendFor.put("left_stick_x", "Left stick");
        legendFor.put("right_stick_x", "Right stick X");
        legendFor.put("right_bumper", "Right bumper");
        legendFor.put("right_trigger", "Right trigger");
        legendFor.put("left_bumper", "Left bumper");
        legendFor.put("cross", "Cross");
        legendFor.put("dpad_up", "Dpad up");
        legendFor.put("dpad_down", "Dpad down");
        legendFor.put("back", "Share (Back)");
        String legend = String.join("\n", V2FullRobotTest.LEGEND);
        Matcher m = GAMEPAD_FIELD.matcher(code());
        Set<String> seen = new HashSet<>();
        while (m.find()) {
            String f = m.group(1);
            if (f.startsWith("rumble")) continue;
            if (!legendFor.containsKey(f)) fail("gamepad1." + f + " is read but has no legend entry in this test's map");
            assertTrue("legend must document gamepad1." + f, legend.contains(legendFor.get(f)));
            seen.add(f);
        }
        assertEquals("every legend control is actually read", legendFor.keySet(), seen);
    }

    // The patterns can fail, so the tests above can't pass by accident.
    @Test
    public void patternsCatchViolations() {
        assertTrue(RAW_WRITE.matcher("gate.setPosition(0.4);").find());
        assertTrue(RAW_WRITE.matcher("transfer.setPower(1);").find());
        assertTrue(GATE_BYPASS.matcher("Gate.INSTANCE.command(GateCommand.CLOSED)").find());
        assertTrue(GATE_BYPASS.matcher("x = GateCommand.OPEN;").find());
        assertTrue(INIT_MOTION.matcher("Drivetrain.getInstance().drive(0,0,0);").find());
        assertTrue(INIT_MOTION.matcher("intakeStep();").find());
        assertTrue(INIT_MOTION.matcher("Gate.INSTANCE.apply(o);").find());
        assertFalse(INIT_MOTION.matcher("Gate.INSTANCE.init(hardwareMap);").find());
        try {
            assertOnlyCalls("Gate.INSTANCE.foo();", "Gate\\.INSTANCE", new HashSet<>(Arrays.asList("init")));
        } catch (AssertionError expected) {
            return;
        }
        fail("assertOnlyCalls must reject an unlisted call");
    }

    private static void assertOnlyCalls(String c, String receiver, Set<String> allowed) {
        Matcher m = Pattern.compile(receiver + "\\.(\\w+)\\s*\\(").matcher(c);
        while (m.find()) {
            if (!allowed.contains(m.group(1))) fail(receiver + "." + m.group(1) + "() is not allowed in " + FILE);
        }
    }

    private static Set<File> javaFiles(File dir) {
        Set<File> out = new HashSet<>();
        File[] list = dir.listFiles();
        if (list == null) return out;
        for (File f : list) {
            if (f.isDirectory()) out.addAll(javaFiles(f));
            else if (f.getName().endsWith(".java")) out.add(f);
        }
        return out;
    }
}
