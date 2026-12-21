package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.List;

/**
 * Review fix B1 (REVIEW_REPORT.md). The hand-spin flywheel encoder check in "Tune: V2 Mechanism
 * Test" decides PASS / *_NEGATIVE from the SIGN of each encoder speed. Flywheel.getVelocity1Tps() /
 * getVelocity2Tps() are absolute values (Flywheel.update() takes Math.abs), so feeding them to
 * BringUpLogic.encoderPair() could never report a wrong direction. The check must use the signed
 * getters. Reads the OpMode's SOURCE TEXT, like HardwareNamesSyncTest (an OpMode can't run on a PC).
 */
public class FlywheelEncoderCheckSignTest {

    private static final String REL = "src/main/java/org/firstinspires/ftc/teamcode/tuning/V2MechanismTest.java";

    private static List<String> lines() throws IOException {
        File f = new File(REL);                       // Gradle runs unit tests from the TeamCode folder
        if (!f.exists()) f = new File("TeamCode/" + REL);
        if (!f.exists()) fail("Cannot find " + REL + " (working dir " + new File(".").getAbsolutePath() + ")");
        return Files.readAllLines(f.toPath(), StandardCharsets.UTF_8);
    }

    @Test
    public void encoderPairIsFedSignedVelocities() throws IOException {
        List<String> l = lines();
        int calls = 0;
        for (int i = 0; i < l.size(); i++) {
            String s = l.get(i);
            if (!s.contains("BringUpLogic.encoderPair(")) continue;
            calls++;
            if (!s.contains("getSignedVelocity1Tps()") || !s.contains("getSignedVelocity2Tps()")) {
                fail("V2MechanismTest.java line " + (i + 1) + ": encoderPair() must get "
                        + "getSignedVelocity1Tps() / getSignedVelocity2Tps(); the unsigned getters are "
                        + "absolute values, so a wrong direction could never be reported: " + s.trim());
            }
        }
        assertTrue("expected at least one BringUpLogic.encoderPair( call in V2MechanismTest.java", calls >= 1);
    }

    @Test
    public void signedReadingsAreNaNBeforeInit() {
        // No hardware on a PC: the wrapper was never initialized here, so there is no reading.
        assertTrue(Double.isNaN(Flywheel.INSTANCE.getSignedVelocity1Tps()));
        assertTrue(Double.isNaN(Flywheel.INSTANCE.getSignedVelocity2Tps()));
    }
}
