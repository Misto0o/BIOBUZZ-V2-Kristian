package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.SourceText;
import org.junit.Test;

import java.io.IOException;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Source guards for V2TeleOp (it can't run on a PC). Ported from the deleted FullRobotTestSourceTest, because
 * V2TeleOp now has those controls: nothing moves in init, gate and transfer only through the controller,
 * Circle = power 0, drive first and guarded, and every button is on the screen.
 */
public class V2TeleOpSourceTest {

    static final Pattern RAW_WRITE = Pattern.compile("\\.(setPosition|setDir|setPositions|manual|commandOne)\\s*\\(");
    static final Pattern INIT_MOTION = Pattern.compile(
            "\\.(setPower|setPosition|drive|apply|on|reverse|command|setPositions|manual|periodic)\\s*\\("
                    + "|\\b(driveStep|mechanismStep|turretStep|wedgeStep|stopMechanisms)\\s*\\(");

    private static String code() throws IOException { return SourceText.code("teleop/V2TeleOp.java"); }

    @Test
    public void nothingMovesInInit() throws IOException {
        String c = code();
        for (String m : new String[]{"init", "initDrive", "initIntakePath", "initShooter", "initController", "init_loop", "start"}) {
            String b = SourceText.body(c, m);
            Matcher x = INIT_MOTION.matcher(b);
            if (x.find()) fail(m + "() commands motion or runs a loop step (G403): " + x.group());
            assertFalse(m + "() must not update the sequence", b.contains("sequence."));
        }
        // The Pinpoint read is the one periodic() that init_loop reaches, through updatePose().
        assertEquals(1, count(SourceText.body(c, "updatePose"), "Pinpoint.INSTANCE.periodic()"));
    }

    @Test
    public void onlyTeleOpAndDriveOnlyInTeleopFolder() {
        Set<String> names = new HashSet<>();
        for (String n : SourceText.file("teleop").list()) if (n.endsWith(".java")) names.add(n);
        assertEquals(new HashSet<>(Arrays.asList("V2TeleOp.java", "V2DriveOnly.java")), names);
    }

    @Test
    public void gateAndTransferOnlyThroughTheController() throws IOException {
        String c = code();
        Matcher w = RAW_WRITE.matcher(c);
        if (w.find()) fail("direct actuator write in V2TeleOp: " + w.group());
        assertFalse("wrappers only: no raw hardwareMap.get", c.contains("hardwareMap.get("));
        assertOnlyCalls(c, "Transfer\\.INSTANCE", "init", "apply", "stop", "getLastPower");
        assertOnlyCalls(c, "Gate\\.INSTANCE", "init", "apply", "isConfigured");
    }

    @Test
    public void fireNeedsSquareWhileReady() throws IOException {
        String c = code();
        assertTrue(c.contains("in.feed = sequence.getState() == ShootSequence.State.FIRING;"));
        assertTrue("real flywheel READY when fitted, else the fake timer",
                c.contains("sequence.update(now, e[0], e[1], e[2], gamepad1.square, flywheelFitted ? shooterReady : null);"));
        assertTrue("a number here would fire without Square",
                Pattern.compile("EMPTY_DEBOUNCE_SEC\\s*=\\s*Double\\.NaN;").matcher(c).find());
        assertTrue(Pattern.compile("REQUIRE_SHOOTER_READY\\s*=\\s*true;").matcher(c).find());
        assertEquals(2.0, V2TeleOp.FAKE_REV_SECONDS, 0.0);
        assertTrue(c.contains("new ShootSequence(FAKE_REV_SECONDS)"));
    }

    @Test
    public void circleKillSendsPowerZero() throws IOException {
        String b = SourceText.body(code(), "mechanismStep");
        assertTrue(b.contains("boolean run = sequence.getState() != ShootSequence.State.IDLE;"));
        Matcher m = Pattern.compile("\\}\\s*else\\s*\\{\\s*if \\(intakeOk\\) Intake\\.INSTANCE\\.idle\\(\\);"
                + "\\s*if \\(transferOk\\) Transfer\\.INSTANCE\\.stop\\(\\);\\s*\\}\\s*"
                + "if \\(gateOk\\) Gate\\.INSTANCE\\.apply\\(itcOut\\);").matcher(b);
        assertTrue("IDLE = intake and transfer 0, gate from the controller", m.find());
        assertTrue("killed = the turret gets no target", SourceText.body(code(), "turretStep")
                .contains("sequence.isKilled() ? Double.NaN"));
    }

    @Test
    public void turretTracksInBothModesWhateverTheFlywheelDoes() throws IOException {
        String b = SourceText.body(code(), "turretStep");
        assertTrue(b.contains("TurretTargetSelector.select("));
        assertFalse("no intake / shoot / flywheel branch",
                Pattern.compile("\\b(mode|sequence\\.mode|flywheel\\w*|HOME_ANGLE_DEG)\\b").matcher(b).find());
    }

    @Test
    public void homingOnlyByCrossInInit() throws IOException {
        String c = code();
        assertEquals("one home call", 1, count(c, ".home("));
        assertTrue(SourceText.body(c, "init_loop")
                .contains("if (gamepad1.cross) TurretServos.INSTANCE.home(TurretEncoderTracker.HOME_ANGLE_DEG);"));
        String show = SourceText.body(c, "show");
        assertTrue(show.contains("if (turretOk && !TurretServos.INSTANCE.isHomed())"));
        assertTrue(show.contains("TURRET NOT HOMED — HOLD CROSS"));
    }

    @Test
    public void turretErrorSendsPowerZero() throws IOException {
        String c = code();
        assertTrue(Pattern.compile("loopError = \"turret: \" \\+ ex\\.getMessage\\(\\);\\s*stopTurret\\(\\);")
                .matcher(SourceText.body(c, "loop")).find());
        assertTrue(SourceText.body(c, "stopTurret").contains("TurretServos.INSTANCE.stop()"));
    }

    @Test
    public void unjamGoesThroughTheController() throws IOException {
        String c = code(), b = SourceText.body(c, "mechanismStep");
        assertTrue("Circle stops it", SourceText.body(c, "loop")
                .contains("unjam = unjamHold.update(gamepad1.left_trigger > TRIGGER_PRESSED, e[1]);"));
        assertTrue(b.contains("in.unjam = unjam;"));
        assertTrue("also works in IDLE", b.contains("if (run || unjam) {"));
        assertTrue("the motors only follow the controller", b.contains("else if (itcOut.intakePower < 0) Intake.INSTANCE.reverse();"));
        assertEquals("reverse is called in one place", 1, count(c, "Intake.INSTANCE.reverse()"));
        assertEquals("the trigger is read in one place", 1, count(c, "gamepad1.left_trigger"));
        assertTrue("shown on the screen", SourceText.body(c, "showIntakePath").contains("Status.UNJAM"));
    }

    @Test
    public void driveIsFirstGuardedAndFullRange() throws IOException {
        String c = code(), loop = SourceText.body(c, "loop");
        assertTrue("drive is the first thing in loop()", loop.trim().startsWith("driveStep();"));
        for (String s : new String[]{"mechanismStep\\(", "turretStep\\(", "wedgeStep\\("}) {
            assertTrue(s + " guarded", Pattern.compile("try\\s*\\{\\s*" + s).matcher(loop).find());
        }
        String d = SourceText.body(c, "driveStep");
        assertTrue(d.contains("if (!driveOk) return;"));
        assertTrue(Pattern.compile("try\\s*\\{\\s*Drivetrain\\.getInstance\\(\\)\\.drive\\("
                + "-gamepad1\\.left_stick_y, gamepad1\\.left_stick_x, gamepad1\\.right_stick_x\\);").matcher(d).find());
        assertFalse("drive does not depend on the buttons", d.contains("sequence"));
    }

    @Test
    public void wedgeDirections() throws IOException {
        String w = SourceText.body(code(), "wedgeStep");
        assertTrue(w.contains("if (upEdge && !downEdge) wedgeState = WedgeState.DOWN;"));
        assertTrue(w.contains("else if (downEdge && !upEdge) wedgeState = WedgeState.UP;"));
        assertTrue(w.contains("if (wedgeOk) FlowerWedge.INSTANCE.command(wedgeOut);"));
    }

    @Test
    public void everyButtonIsOnTheScreen() throws IOException {
        Map<String, String> label = new HashMap<>();
        label.put("left_stick_y", "Left stick");
        label.put("left_stick_x", "Left stick");
        label.put("right_stick_x", "Right stick X");
        label.put("triangle", "Triangle");
        label.put("circle", "Circle");
        label.put("square", "Square");
        label.put("cross", "Cross");
        label.put("dpad_up", "Dpad up");
        label.put("dpad_down", "Dpad down");
        label.put("right_bumper", "Right bumper");
        label.put("left_bumper", "Left bumper");
        label.put("options", "Options");
        label.put("share", "Share");
        label.put("left_trigger", "Left trigger");
        String c = code(), screen = String.join("\n", V2TeleOp.BUTTONS);
        Set<String> seen = new HashSet<>();
        Matcher m = Pattern.compile("\\bgamepad1\\.(\\w+)").matcher(c);
        while (m.find()) {
            String f = m.group(1);
            if (f.startsWith("rumble")) continue;
            assertTrue("gamepad1." + f + " is read but not in this test's map", label.containsKey(f));
            assertTrue("screen must show gamepad1." + f, screen.contains(label.get(f)));
            seen.add(f);
        }
        assertEquals("every listed button is read", label.keySet(), seen);
        assertFalse(c.contains("gamepad2"));
        assertTrue(SourceText.body(c, "show").contains("for (String b : started ? BUTTONS : INIT_BUTTONS) telemetry.addLine(b);"));
    }

    // The patterns can fail, so the tests above can't pass by accident.
    @Test
    public void patternsCatchViolations() {
        assertTrue(RAW_WRITE.matcher("gate.setPosition(0.4);").find());
        assertTrue(RAW_WRITE.matcher("Transfer.INSTANCE.manual(1, g);").find());
        assertTrue(INIT_MOTION.matcher("Drivetrain.getInstance().drive(0,0,0);").find());
        assertTrue(INIT_MOTION.matcher("mechanismStep(now);").find());
        assertFalse(INIT_MOTION.matcher("Gate.INSTANCE.init(hardwareMap);").find());
        try {
            assertOnlyCalls("Gate.INSTANCE.foo();", "Gate\\.INSTANCE", "init");
        } catch (AssertionError expected) {
            return;
        }
        fail("assertOnlyCalls must reject an unlisted call");
    }

    private static int count(String s, String what) {
        int n = 0;
        for (int i = s.indexOf(what); i >= 0; i = s.indexOf(what, i + 1)) n++;
        return n;
    }

    private static void assertOnlyCalls(String c, String receiver, String... allowed) {
        Matcher m = Pattern.compile(receiver + "\\.(\\w+)\\s*\\(").matcher(c);
        while (m.find()) {
            if (!Arrays.asList(allowed).contains(m.group(1))) fail(receiver + "." + m.group(1) + "() is not allowed in V2TeleOp");
        }
    }
}
