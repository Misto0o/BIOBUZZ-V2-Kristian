package org.firstinspires.ftc.teamcode.tuning.throwaway;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.tuning.V2ConfigCheck;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriveTest.DriveCheck;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriveTest.DriveCheck.Composite;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriveTest.DriveCheck.CompositeResult;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriveTest.DriveCheck.Verdict;
import org.junit.Test;

/** Pure logic of Tune: V2 Drive Test (moved from BringUpLogicTest with the code). */
public class DriveCheckTest {

    // ── buttons ─────────────────────────────────────────────────────────────

    @Test
    public void singlePressed() {
        assertEquals(-1, V2DriveTest.singlePressed(false, false, false));
        assertEquals(1, V2DriveTest.singlePressed(false, true, false));
        assertEquals(-1, V2DriveTest.singlePressed(true, true, false));   // two held = none
        assertTrue(V2DriveTest.anyPressed(false, true));
        assertFalse(V2DriveTest.anyPressed(false, false));
    }

    // ── DriveCheck ──────────────────────────────────────────────────────────

    /**
     * CHANGED on purpose (12/2026 cleanup): the old expected signs were 1, -1, -1, 1, from an older drive
     * formula. Drivetrain.drive() now adds +y to every wheel, so stick forward is + on all four. The formula
     * is read from Drivetrain.java itself, so the two cannot drift apart again.
     */
    @Test
    public void forwardSignsMatchDriveFormula() throws java.io.IOException {
        String rel = "src/main/java/org/firstinspires/ftc/teamcode/robot/Drivetrain.java";
        java.io.File f = new java.io.File(rel);
        if (!f.exists()) f = new java.io.File("TeamCode/" + rel);
        String src = new String(java.nio.file.Files.readAllBytes(f.toPath()), java.nio.charset.StandardCharsets.UTF_8);
        for (int i = 0; i < 4; i++) {
            java.util.regex.Matcher m = java.util.regex.Pattern.compile(
                    DriveCheck.FIELD_NAMES[i] + "\\.setPower\\(\\((-?)y ").matcher(src);
            assertTrue(DriveCheck.FIELD_NAMES[i] + " power line not found", m.find());
            assertEquals(DriveCheck.FIELD_NAMES[i], m.group(1).isEmpty() ? 1 : -1, DriveCheck.FORWARD_SIGNS[i]);
        }
    }

    // The flip advice is built only by tuning/V2DriveTest and is checked by
    // HardwareNamesSyncTest.driveTestAdvicePrintsConstantLine. indexOf is still used by V2DriveTest.
    @Test
    public void indexOfDriveMotor() {
        assertEquals(0, DriveCheck.indexOf("fl"));
        assertEquals(3, DriveCheck.indexOf("br"));
        assertEquals(-1, DriveCheck.indexOf("xx"));
    }

    @Test
    public void resultsByName() {
        DriveCheck.Results r = new DriveCheck.Results();
        assertEquals(Verdict.NOT_RUN, r.getMotor("fl"));
        r.recordMotor("fr", Verdict.BACKWARD);
        assertEquals(Verdict.BACKWARD, r.getMotor("fr"));
        assertEquals("BACKWARD", r.motorAdvice("fr", "FORWARD"));  // flip text lives in V2DriveTest only
        assertEquals("not run", r.motorAdvice("fl", "FORWARD"));
        r.recordMotor("fl", Verdict.FORWARD);
        assertEquals("OK (rolls the robot forward)", r.motorAdvice("fl", "FORWARD"));
    }

    @Test(expected = IllegalArgumentException.class)
    public void unknownMotorRejected() {
        new DriveCheck.Results().recordMotor("xx", Verdict.FORWARD);
    }

    @Test
    public void compositeAdvice() {
        DriveCheck.Results r = new DriveCheck.Results();
        assertEquals("not run", r.compositeAdvice(Composite.FORWARD));
        r.recordComposite(Composite.FORWARD, CompositeResult.FAIL);
        assertTrue(r.compositeAdvice(Composite.FORWARD).contains("SINGLE"));     // singles not all OK yet
        for (String n : V2ConfigCheck.DRIVE_NAMES) r.recordMotor(n, Verdict.FORWARD);
        assertTrue(r.allMotorsForward());
        assertTrue(r.compositeAdvice(Composite.FORWARD).contains("signs inside Drivetrain.drive()"));
        r.recordComposite(Composite.TURN_CW, CompositeResult.PASS);
        assertEquals("PASS", r.compositeAdvice(Composite.TURN_CW));
    }
}
