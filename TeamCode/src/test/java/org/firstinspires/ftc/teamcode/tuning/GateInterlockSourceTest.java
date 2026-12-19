package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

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
 *   apply(controller output), never setDir / a raw gate command;
 * - Tune: V2 Mechanism Test's SEQUENCE drives the real IntakeTransferController and sends the
 *   transfer power and gate command from its output; init() / init_loop() send nothing (G403).
 */
public class GateInterlockSourceTest {

    private static final String ROOT = "src/main/java/org/firstinspires/ftc/teamcode/";

    private static String code(String rel) throws IOException {
        File f = new File(ROOT + rel);
        if (!f.isFile()) f = new File("TeamCode/" + ROOT + rel);
        if (!f.isFile()) fail("Cannot find " + ROOT + rel);
        return FieldCentricAndLowerMechSourceTest.stripComments(
                new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8));
    }

    private static final Pattern BYPASS = Pattern.compile(
            "TransferMotor\\.INSTANCE\\.setDir\\s*\\(|Gate\\.INSTANCE\\.command\\s*\\(|GateCommand\\.OPEN");

    @Test
    public void teleOpUsesOnlyTheInterlockedOutput() throws IOException {
        String c = code("teleop/V2TeleOp.java");
        assertTrue(c.contains("TransferMotor.INSTANCE.apply(itcOut)"));
        assertTrue(c.contains("Gate.INSTANCE.apply(itcOut)"));
        assertFalse("bypass of the interlock in V2TeleOp", BYPASS.matcher(c).find());
        assertTrue(c.contains("c.transferFullPower = TransferMotor.POWER"));
        assertTrue(c.contains("c.transferLowPower = TransferMotor.INTAKE_TRANSFER_POWER"));
    }

    @Test
    public void shooterDataUsesOnlyTheInterlockedOutput() throws IOException {
        String c = code("tuning/V2ShooterDataCollection.java");
        assertTrue(c.contains("Gate.INSTANCE.apply(fo)"));
        assertTrue(c.contains("TransferMotor.INSTANCE.apply(fo)"));
        assertFalse("bypass of the interlock in V2ShooterDataCollection", BYPASS.matcher(c).find());
    }

    @Test
    public void mechanismTestSequenceGoesThroughTheController() throws IOException {
        String c = code("tuning/V2MechanismTest.java");
        String seq = c.substring(c.indexOf("private void sequenceMode("), c.indexOf("private void sendSeqGate("));
        assertTrue(seq.contains("seqCtl.update(in)"));
        assertTrue(seq.contains("transfer.setPower(seqTransferPower)"));
        assertTrue(seq.contains("seqTransferPower = transfer == null ? 0.0 : seqOut.transferPower"));
        assertTrue(seq.contains("sendSeqGate(seqOut.gate)"));
        assertFalse("SEQUENCE must not open the gate itself",
                Pattern.compile("sendSeqGate\\(\\s*GateCommand\\.OPEN|positionFor\\(\\s*GateCommand\\.OPEN|setPosition\\(\\s*seqOpen").matcher(seq).find());
        for (String m : new String[]{"init", "init_loop"}) {
            String body = FieldCentricAndLowerMechSourceTest.methodBody(c, m);
            assertFalse(m + " must not call sequenceMode (G403)", body.contains("sequenceMode"));
            assertFalse(m + " must not send a gate position (G403)", body.contains("sendSeqGate"));
        }
    }
}
