package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.tuning.V2FullRobotTest.TestState;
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
 * - fire = the real controller rule (fire button AND shooter ready), where "ready" is the FAKE rev
 *   timer; no fire override; powers from the TransferMotor constants;
 * - Circle (IDLE) uses only the existing zero-power calls; the gate stays on the controller output;
 * - drive is guarded, full range (no speed limiter), runs before the mechanisms and does not depend
 *   on the button state;
 * - every gamepad control the code reads is in the on-screen LEGEND, and the removed ones are gone.
 * Plus PURE unit tests of the nested button state machine V2FullRobotTest.ShootTestLogic.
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
            assertFalse(method + "() must not update the button state machine",
                    FieldCentricAndLowerMechSourceTest.methodBody(c, method).contains("logic.update("));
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
    public void fireIsTheRealControllerRule() throws IOException {
        String c = code();
        assertTrue(c.contains("itcOut = itc.update(in)"));
        assertTrue("the real rule needs ready", c.contains("c.requireShooterReady = true;"));
        assertFalse("requireShooterReady must not be turned off", c.contains("requireShooterReady = false"));
        assertTrue("ready = the fake rev finished", c.contains("in.shooterReady = logic.isRevDone();"));
        assertTrue("fire button = Square held once READY", c.contains("in.feed = state == TestState.FIRING;"));
        assertFalse("no fire override: the rule (fire AND ready) opens the gate", c.contains("fireOverride"));
        assertFalse("emptyDebounceSec unset keeps the manual (fire button) path: no automatic firing",
                c.contains("emptyDebounceSec"));
        assertFalse("no gate open delay override", c.contains("gateOpenDelaySec"));
        assertTrue(c.contains("in.gateConfigured = gateOk && Gate.INSTANCE.isConfigured()"));
        assertTrue(c.contains("c.transferFullPower = TransferMotor.POWER"));
        assertTrue(c.contains("c.transferLowPower = TransferMotor.INTAKE_TRANSFER_POWER"));
        assertTrue(c.contains("c.digitalCounter = BallSensors.counterConfig()"));
        assertTrue("SHOOT only in the shoot states", c.contains("in.mode = logic.isShootMode() ? RobotMode.SHOOT : RobotMode.INTAKE"));
        assertTrue("latched intake", c.contains("in.manualIntake = run;"));
    }

    @Test
    public void circleKillUsesTheExistingZeroPowerCalls() throws IOException {
        String i = body(code(), "intakeStep");
        assertTrue(i.contains("boolean run = state != TestState.IDLE;"));
        Matcher m = Pattern.compile("\\}\\s*else\\s*\\{(.*?)\\}\\s*if \\(gateOk\\) Gate\\.INSTANCE\\.apply\\(itcOut\\);",
                Pattern.DOTALL).matcher(i);
        assertTrue("IDLE branch followed by the controller gate command", m.find());
        String idle = m.group(1);
        assertTrue(idle.contains("if (intakeOk) Intake.INSTANCE.idle();"));
        assertTrue(idle.contains("if (transferOk) TransferMotor.INSTANCE.stop();"));
        assertFalse("IDLE sends nothing else", Pattern.compile("\\.(on|reverse|apply)\\s*\\(").matcher(idle).find());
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
        assertTrue("full stick range", d.contains("FULL_STICK_SCALE)"));
        assertFalse("drive independent of the button state", d.contains("state") || d.contains("logic") || d.contains("stopped"));
        assertTrue("drive before the state machine", loop.indexOf("driveStep()") < loop.indexOf("logic.update("));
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
        assertTrue(V2FullRobotTest.TRANSFER_FULL_NOT_SET.contains("TransferMotor.POWER"));
        assertTrue(V2FullRobotTest.TRANSFER_FULL_NOT_SET.contains("0 while firing"));
        assertTrue(show.contains("if (!TransferMotor.isPowerSet()) telemetry.addLine(TRANSFER_FULL_NOT_SET)"));
    }

    @Test
    public void noSpeedLimiter() throws IOException {
        String c = code();
        assertEquals(1.0, V2FullRobotTest.FULL_STICK_SCALE, 0.0);
        assertFalse(c.contains("DRIVE_SPEED_CAP"));
        assertFalse(c.contains("DRIVE_SPEED_FULL"));
        assertFalse(c.contains("driveScale"));
    }

    @Test
    public void fakeRevConstant() throws IOException {
        assertEquals(2.0, V2FullRobotTest.FAKE_REV_SECONDS, 0.0);
        assertTrue(code().contains("new ShootTestLogic(FAKE_REV_SECONDS)"));
        assertTrue("legend shows the rev time", String.join("\n", V2FullRobotTest.LEGEND).contains("fake rev"));
    }

    @Test
    public void removedButtonsAreGone() throws IOException {
        String c = code();
        String legend = String.join("\n", V2FullRobotTest.LEGEND);
        for (String f : new String[]{"right_trigger", "left_trigger", "left_bumper", "right_bumper", "cross", "back",
                "share", "options", "dpad_left", "dpad_right"}) {
            assertFalse("gamepad1." + f + " must not be read", Pattern.compile("\\bgamepad1\\." + f + "\\b").matcher(c).find());
        }
        assertFalse(c.contains("gamepad2"));
        for (String word : new String[]{"Right trigger", "Left bumper", "Right bumper", "Cross", "Share", "Back", "SAFETY STOP"}) {
            assertFalse("legend still mentions " + word, legend.contains(word));
        }
        assertEquals("one legend line per control group", 5, V2FullRobotTest.LEGEND.length);
    }

    @Test
    public void everyControlIsInTheLegend() throws IOException {
        Map<String, String> legendFor = new HashMap<>();
        legendFor.put("left_stick_y", "Left stick");
        legendFor.put("left_stick_x", "Left stick");
        legendFor.put("right_stick_x", "Right stick X");
        legendFor.put("triangle", "Triangle");
        legendFor.put("circle", "Circle");
        legendFor.put("square", "Square");
        legendFor.put("dpad_up", "Dpad up");
        legendFor.put("dpad_down", "Dpad down");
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

    // ── PURE unit tests of the button state machine (V2FullRobotTest.ShootTestLogic) ──

    private static final double REV = V2FullRobotTest.FAKE_REV_SECONDS;

    private static V2FullRobotTest.ShootTestLogic logic() {
        return new V2FullRobotTest.ShootTestLogic(REV);
    }

    // update(now, trianglePress, circlePress, squarePress, squareHeld)
    private static TestState none(V2FullRobotTest.ShootTestLogic l, double t) { return l.update(t, false, false, false, false); }
    private static TestState triangle(V2FullRobotTest.ShootTestLogic l, double t) { return l.update(t, true, false, false, false); }
    private static TestState circle(V2FullRobotTest.ShootTestLogic l, double t) { return l.update(t, false, true, false, false); }
    private static TestState squarePress(V2FullRobotTest.ShootTestLogic l, double t) { return l.update(t, false, false, true, true); }
    private static TestState squareHold(V2FullRobotTest.ShootTestLogic l, double t) { return l.update(t, false, false, false, true); }

    /** A logic in READY: Square at t=0, rev done at t=REV. */
    private static V2FullRobotTest.ShootTestLogic ready() {
        V2FullRobotTest.ShootTestLogic l = logic();
        squarePress(l, 0.0);
        assertEquals(TestState.READY, none(l, REV));
        return l;
    }

    @Test
    public void startsIdleAndNothingChangesWithoutButtons() {
        V2FullRobotTest.ShootTestLogic l = logic();
        assertEquals(TestState.IDLE, l.getState());
        assertEquals(TestState.IDLE, none(l, 10.0));
        assertFalse(l.isShootMode());
        assertFalse(l.isRevDone());
    }

    @Test
    public void idleToIntakeAndIntakeIsLatched() {
        V2FullRobotTest.ShootTestLogic l = logic();
        assertEquals(TestState.INTAKE, triangle(l, 0.0));
        assertEquals("stays on after release", TestState.INTAKE, none(l, 5.0));
        assertEquals(TestState.INTAKE, triangle(l, 6.0));
        assertFalse(l.isShootMode());
    }

    @Test
    public void intakeToRevvingOnSquareThenReadyAfterTheTimer() {
        V2FullRobotTest.ShootTestLogic l = logic();
        triangle(l, 0.0);
        assertEquals(TestState.REVVING, squarePress(l, 1.0));
        assertTrue(l.isShootMode());
        assertFalse("not ready while revving", l.isRevDone());
        assertEquals(REV, l.revRemainingSec(1.0), 1e-9);
        assertEquals(TestState.REVVING, none(l, 1.0 + REV - 0.01));
        assertEquals(0.01, l.revRemainingSec(1.0 + REV - 0.01), 1e-9);
        assertEquals(TestState.READY, none(l, 1.0 + REV));
        assertTrue(l.isRevDone());
        assertTrue(Double.isNaN(l.revRemainingSec(1.0 + REV)));
    }

    @Test
    public void idleToRevvingOnSquare() {
        V2FullRobotTest.ShootTestLogic l = logic();
        assertEquals(TestState.REVVING, squarePress(l, 0.0));
    }

    @Test
    public void squareIgnoredWhileRevving() {
        V2FullRobotTest.ShootTestLogic l = logic();
        squarePress(l, 0.0);
        none(l, 0.5);
        assertEquals("a new press does not restart or skip the timer", TestState.REVVING, squarePress(l, 1.0));
        assertEquals("timer still counts from the first press", TestState.READY, none(l, REV));
    }

    @Test
    public void squareHeldSinceRevvingDoesNotFire() {
        V2FullRobotTest.ShootTestLogic l = logic();
        squarePress(l, 0.0);
        assertEquals(TestState.REVVING, squareHold(l, 1.0));
        assertEquals("held through the timer = READY, not FIRING", TestState.READY, squareHold(l, REV));
        assertEquals(TestState.READY, squareHold(l, REV + 1.0));
        none(l, REV + 1.1);
        assertEquals("a new press fires", TestState.FIRING, squarePress(l, REV + 1.2));
    }

    @Test
    public void readyToFiringWhileHeldAndBackToReadyOnRelease() {
        V2FullRobotTest.ShootTestLogic l = ready();
        assertEquals(TestState.FIRING, squarePress(l, 3.0));
        assertTrue(l.isRevDone());
        assertEquals(TestState.FIRING, squareHold(l, 3.5));
        assertEquals(TestState.FIRING, squareHold(l, 9.0));
        assertEquals("release = READY, shoot mode stays on", TestState.READY, none(l, 9.1));
        assertTrue(l.isShootMode());
        assertEquals("fire again", TestState.FIRING, squarePress(l, 9.5));
    }

    @Test
    public void circleFromEveryStateGoesIdle() {
        V2FullRobotTest.ShootTestLogic l = logic();
        assertEquals("IDLE", TestState.IDLE, circle(l, 0.0));
        triangle(l, 0.0);
        assertEquals("INTAKE", TestState.IDLE, circle(l, 0.1));
        squarePress(l, 1.0);
        assertEquals("REVVING", TestState.IDLE, circle(l, 1.5));
        l = ready();
        assertEquals("READY", TestState.IDLE, circle(l, 5.0));
        l = ready();
        squarePress(l, 5.0);
        assertEquals(TestState.FIRING, l.getState());
        assertEquals("FIRING (Square still held)", TestState.IDLE, l.update(5.1, false, true, false, true));
        assertFalse(l.isShootMode());
        assertFalse(l.isRevDone());
        assertEquals("stays IDLE with Square still held", TestState.IDLE, squareHold(l, 6.0));
    }

    @Test
    public void circleCancelsTheFakeRev() {
        V2FullRobotTest.ShootTestLogic l = logic();
        squarePress(l, 0.0);
        circle(l, 1.0);
        assertEquals("a new Square starts a full new rev", TestState.REVVING, squarePress(l, 1.5));
        assertEquals(TestState.REVVING, none(l, REV + 0.1));
        assertEquals(TestState.READY, none(l, 1.5 + REV));
    }

    @Test
    public void circleWinsOverTriangleAndSquareInTheSameLoop() {
        V2FullRobotTest.ShootTestLogic l = logic();
        triangle(l, 0.0);
        assertEquals(TestState.IDLE, l.update(1.0, true, true, true, true));
    }

    @Test
    public void triangleFromShootStatesGoesToIntake() {
        V2FullRobotTest.ShootTestLogic l = logic();
        squarePress(l, 0.0);
        assertEquals("REVVING", TestState.INTAKE, triangle(l, 0.5));
        assertFalse(l.isShootMode());
        l = ready();
        assertEquals("READY", TestState.INTAKE, triangle(l, 5.0));
        l = ready();
        squarePress(l, 5.0);
        assertEquals("FIRING", TestState.INTAKE, l.update(5.1, true, false, false, true));
        assertFalse(l.isRevDone());
    }

    @Test
    public void invalidRevTimeNeverGetsReady() {
        for (double bad : new double[]{Double.NaN, Double.POSITIVE_INFINITY, -1.0}) {
            V2FullRobotTest.ShootTestLogic l = new V2FullRobotTest.ShootTestLogic(bad);
            assertFalse(l.validRev());
            squarePress(l, 0.0);
            assertEquals("rev " + bad, TestState.REVVING, none(l, 1e6));
            assertTrue(Double.isNaN(l.revRemainingSec(1.0)));
        }
        V2FullRobotTest.ShootTestLogic l = logic();
        squarePress(l, Double.NaN);
        assertEquals("unusable time = never READY", TestState.REVVING, none(l, 100.0));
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
