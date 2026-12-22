package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.SourceText;
import org.firstinspires.ftc.teamcode.tuning.V2ConfigCheck.Entry;
import org.firstinspires.ftc.teamcode.tuning.V2ConfigCheck.Kind;
import org.firstinspires.ftc.teamcode.tuning.V2ConfigCheck.Lookup;
import org.firstinspires.ftc.teamcode.tuning.V2ConfigCheck.Need;
import org.firstinspires.ftc.teamcode.tuning.V2ConfigCheck.Tally;
import org.junit.Test;

import java.io.IOException;
import java.util.Arrays;
import java.util.List;

/** The rules of Tune: V2 Config Check: what counts as a problem, and what it may claim. */
public class ConfigCheckLogicTest {

    @Test
    public void missingIsAProblemOnlyForWiredParts() {
        assertTrue(V2ConfigCheck.isProblem(Lookup.NOT_IN_CONFIG, Need.WIRED, true));
        assertFalse("not wired yet", V2ConfigCheck.isProblem(Lookup.NOT_IN_CONFIG, Need.LATER, true));
        assertFalse("spare exit sensor", V2ConfigCheck.isProblem(Lookup.NOT_IN_CONFIG, Need.ONE_OF, true));
        assertTrue("no exit sensor at all", V2ConfigCheck.isProblem(Lookup.NOT_IN_CONFIG, Need.ONE_OF, false));
    }

    @Test
    public void wrongTypeAndFailedInitAreAlwaysProblems() {
        for (Need n : Need.values()) {
            assertTrue(V2ConfigCheck.isProblem(Lookup.WRONG_TYPE, n, true));
            assertTrue(V2ConfigCheck.isProblem(Lookup.INIT_FAILED, n, true));
            assertFalse(V2ConfigCheck.isProblem(Lookup.FOUND, n, false));
        }
        assertFalse("a failed start is not 'missing'",
                V2ConfigCheck.lookupText(Lookup.INIT_FAILED, Need.WIRED, "x").contains("MISSING"));
        assertTrue(V2ConfigCheck.lookupText(Lookup.WRONG_TYPE, Need.WIRED, "CRServoImpl").contains("CRServoImpl"));
    }

    @Test
    public void i2cDeviceMustAnswerWithItsOwnId() {
        assertTrue(V2ConfigCheck.idText(1, 1).startsWith("RESPONDING"));
        assertTrue("an unplugged I2C device reads 0", V2ConfigCheck.idText(0, 1).startsWith("NOT RESPONDING"));
        assertTrue(V2ConfigCheck.idText(-1, 3).startsWith("NOT RESPONDING"));
    }

    @Test
    public void lowerHalfIsRequiredAndTheRestIsNot() {
        List<String> wired = Arrays.asList("fl", "bl", "fr", "br", "intake", "transfer", "gate", "wedgeLeft", "wedgeRight", "entryBeam");
        for (Entry e : V2ConfigCheck.ENTRIES) {
            Need want = wired.contains(e.name) ? Need.WIRED : e.name.startsWith("exitSensor") ? Need.ONE_OF : Need.LATER;
            assertEquals(e.name, want, e.need);
        }
    }

    @Test
    public void neverSaysOkAndLooksUpByType() throws IOException {
        String c = SourceText.code("tuning/V2ConfigCheck.java");
        assertEquals("found in config, cannot verify", V2ConfigCheck.CANNOT_VERIFY);
        assertFalse("must not print OK", c.contains("OK\""));
        assertTrue(c.contains("hardwareMap.tryGet(e.type, e.name)"));
        assertFalse("untyped lookup was the false alarm", c.contains("hardwareMap.get("));
    }

    // Moved from BringUpLogicTest.tally (without the kinds that no longer exist).
    @Test
    public void tally() {
        Tally t = new Tally();
        for (int i = 0; i < 8; i++) t.add(Kind.MOTOR);
        for (int i = 0; i < 3; i++) t.add(Kind.CRSERVO);
        for (int i = 0; i < 4; i++) t.add(Kind.SERVO);
        assertEquals(8, t.motors());
        assertEquals(7, t.servos());
        assertTrue(t.r503Ok());
        t.add(Kind.MOTOR);
        assertFalse(t.r503Ok());
    }
}
