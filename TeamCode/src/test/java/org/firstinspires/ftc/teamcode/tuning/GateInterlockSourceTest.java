package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.SourceText;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.regex.Pattern;

/**
 * Source-text guards for the 12/2026 gate / transfer interlock (OpModes can't run on a PC).
 * Code only, comments stripped:
 * - V2TeleOp and Tune: V2 Shooter Data command the transfer and the gate ONLY through the wrappers'
 *   apply(controller output), never setDir / manual / a raw gate command.
 * The limited manual path of Tune: V2 Lower Body is checked in TuningOpModesSourceTest and TransferTest.
 */
public class GateInterlockSourceTest {

    private static final String ROOT = "src/main/java/org/firstinspires/ftc/teamcode/";

    private static String code(String rel) throws IOException {
        File f = new File(ROOT + rel);
        if (!f.isFile()) f = new File("TeamCode/" + ROOT + rel);
        if (!f.isFile()) fail("Cannot find " + ROOT + rel);
        return SourceText.stripComments(
                new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8));
    }

    private static final Pattern BYPASS = Pattern.compile(
            "(Transfer|Gate)\\.INSTANCE\\.manual|Transfer\\.INSTANCE\\.setDir\\s*\\(|Gate\\.INSTANCE\\.command\\s*\\(|GateCommand\\.OPEN");

    @Test
    public void teleOpUsesOnlyTheInterlockedOutput() throws IOException {
        String c = code("teleop/V2TeleOp.java");
        assertTrue(c.contains("Transfer.INSTANCE.apply(itcOut)"));
        assertTrue(c.contains("Gate.INSTANCE.apply(itcOut)"));
        assertFalse("bypass of the interlock in V2TeleOp", BYPASS.matcher(c).find());
        assertTrue(c.contains("c.transferFullPower = Transfer.POWER"));
        assertTrue(c.contains("c.transferLowPower = Transfer.INTAKE_TRANSFER_POWER"));
    }

    @Test
    public void shooterDataUsesOnlyTheInterlockedOutput() throws IOException {
        String c = code("tuning/V2ShooterDataCollection.java");
        assertTrue(c.contains("Gate.INSTANCE.apply(fo)"));
        assertTrue(c.contains("Transfer.INSTANCE.apply(fo)"));
        assertFalse("bypass of the interlock in V2ShooterDataCollection", BYPASS.matcher(c).find());
    }

}
