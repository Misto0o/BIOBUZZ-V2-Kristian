package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.tuning.TurretTools;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.tuning.TurretTools.HoldButton;
import org.firstinspires.ftc.teamcode.tuning.TurretTools.StepResponse;
import org.junit.Test;

import java.util.List;

// Values below are arbitrary TEST values, not measured or tuned robot values.
public class TurretTuningMiscTest {

    private static final double EPS = 1e-9;
    private static final double NAN = Double.NaN;

    // ── StepResponse ────────────────────────────────────────────────────────

    @Test
    public void overshootPositiveStep() {
        StepResponse s = new StepResponse();
        s.begin(0, 50);
        s.update(40);
        assertEquals(10, s.getErrorDeg(), EPS);
        assertEquals(0, s.getOvershootDeg(), EPS);
        s.update(53);
        s.update(51);
        assertEquals(-1, s.getErrorDeg(), EPS);
        assertEquals(3, s.getOvershootDeg(), EPS);   // peak kept
    }

    @Test
    public void overshootNegativeStep() {
        StepResponse s = new StepResponse();
        s.begin(50, 0);
        s.update(-4);
        assertEquals(4, s.getOvershootDeg(), EPS);
    }

    @Test
    public void overshootNaNWhenNoStep() {
        StepResponse s = new StepResponse();
        s.begin(10, 10);
        s.update(12);
        assertTrue(Double.isNaN(s.getOvershootDeg()));
        assertEquals(-2, s.getErrorDeg(), EPS);
        s.begin(NAN, 10);
        assertTrue(Double.isNaN(s.getOvershootDeg()));
        s.begin(0, NAN);
        s.update(1);
        assertTrue(Double.isNaN(s.getErrorDeg()));
    }

    // ── measuredRatio ───────────────────────────────────────────────────────

    @Test
    public void measuredRatio() {
        assertEquals(6.25, TurretTools.measuredRatio(562.5, 90, 0), EPS);
        assertEquals(6.25, TurretTools.measuredRatio(-562.5, -90, 0), EPS);
        assertEquals(6.25, TurretTools.measuredRatio(562.5, 100, 10), EPS);
        assertTrue(Double.isNaN(TurretTools.measuredRatio(5, 0.5, 0)));   // < 1 deg moved
        assertTrue(Double.isNaN(TurretTools.measuredRatio(NAN, 90, 0)));
        assertTrue(Double.isNaN(TurretTools.measuredRatio(562.5, NAN, 0)));
    }

    // ── adjust ──────────────────────────────────────────────────────────────

    @Test
    public void adjustStepsAndClamps() {
        assertEquals(0.03, TurretTools.adjust(0.02, 0.01, 1, 0, 1), EPS);
        assertEquals(0.0, TurretTools.adjust(0.005, 0.01, -1, 0, 1), EPS);
        assertEquals(1.0, TurretTools.adjust(0.95, 0.1, 1, 0, 1), EPS);
        assertEquals(0.02, TurretTools.adjust(0.02, NAN, 1, 0, 1), EPS);   // no step = unchanged
        assertEquals(0.02, TurretTools.adjust(0.02, 0.01, 0, 0, 1), EPS);
        assertTrue(Double.isNaN(TurretTools.adjust(NAN, 0.01, 1, 0, 1)));
        double v = 0;
        for (int i = 0; i < 10; i++) v = TurretTools.adjust(v, 0.1, 1, 0, 10);
        assertEquals("1.0", TurretTools.javaNumber(v));                    // no float noise
    }

    // ── HoldButton ──────────────────────────────────────────────────────────

    @Test
    public void holdFiresOnceAfterHoldTime() {
        HoldButton h = new HoldButton();
        assertFalse(h.update(true, 0.4, 1.0));
        assertFalse(h.update(true, 0.4, 1.0));
        assertTrue(h.update(true, 0.4, 1.0));
        assertFalse(h.update(true, 0.4, 1.0));   // still held: no repeat
        assertFalse(h.update(false, 0.4, 1.0));
        assertFalse(h.update(true, 0.4, 1.0));   // new hold starts from 0
    }

    @Test
    public void tapDoesNotFire() {
        HoldButton h = new HoldButton();
        assertFalse(h.update(true, 0.5, 1.0));
        assertFalse(h.update(false, 0.02, 1.0));
        assertFalse(h.update(true, 0.5, 1.0));
        assertEquals(0.5, h.getHeldSec(), EPS);
    }

    @Test
    public void invalidHoldTimeNeverFires() {
        HoldButton h = new HoldButton();
        for (int i = 0; i < 100; i++) assertFalse(h.update(true, 1.0, NAN));
        HoldButton z = new HoldButton();
        assertFalse(z.update(true, 1.0, 0.0));
    }

    // ── javaNumber / pasteLines ─────────────────────────────────────────────

    @Test
    public void javaNumberFormatting() {
        assertEquals("Double.NaN", TurretTools.javaNumber(NAN));
        assertEquals("Double.NaN", TurretTools.javaNumber(Double.POSITIVE_INFINITY));
        assertEquals("0.0", TurretTools.javaNumber(0));
        assertEquals("0.0", TurretTools.javaNumber(-0.0));
        assertEquals("0.0", TurretTools.javaNumber(-0.0000001));
        assertEquals("5.0", TurretTools.javaNumber(5));
        assertEquals("0.0123", TurretTools.javaNumber(0.0123));
        assertEquals("-75.5", TurretTools.javaNumber(-75.5));
    }

    @Test
    public void shooterDataParksForwardWhenFlywheelOff() {
        assertEquals(270.0, TurretTools.shooterDataTarget(false, 123), EPS);
        assertEquals(270.0, TurretTools.shooterDataTarget(false, NAN), EPS);
        assertEquals(123.0, TurretTools.shooterDataTarget(true, 123), EPS);
        assertTrue(Double.isNaN(TurretTools.shooterDataTarget(true, NAN)));
    }

    @Test
    public void pasteLinesContent() {
        List<String> l = TurretTools.pasteLines(-75, 95.25, 0, -1,
                new boolean[] { true, false, true }, 0.02, NAN, 0.3);
        assertTrue(l.contains("public static final double MIN_DEG = -75.0;"));
        assertTrue(l.contains("public static final double MAX_DEG = 95.25;"));
        assertTrue(l.contains("public static final int ENCODER_SIGN = -1;"));
        assertTrue(l.contains("public static final DcMotorSimple.Direction[] SERVO_DIRECTIONS = { "
                + "DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD };"));
        assertTrue(l.contains("public static final double KP = 0.02;"));
        // Review Run 4 item 5: was assertTrue(l.contains("public static final double KD = Double.NaN;")).
        // A NaN gain makes TurretController throw (TurretControllerTest.nanGainThrows), so that pasted
        // line would disable the turret; an untuned gain now prints a comment instead.
        assertTrue(l.contains("// KD: not tuned, leave the current value"));
        assertFalse(l.toString().contains("KD = Double.NaN"));
        assertTrue(l.contains("public static final double MAX_POWER = 0.3;"));
        assertTrue(l.contains("public static final double HOME_ANGLE_DEG = 0.0;"));
    }

    // ── Review Run 4 item 5: gains never print NaN; limits and thresholds still do ──

    @Test
    public void untunedGainsPrintACommentNeverNaN() {
        List<String> l = TurretTools.pasteLines(-75, 95.25, 0, 1,
                new boolean[] { true, true, true }, NAN, Double.POSITIVE_INFINITY, NAN);
        assertTrue(l.contains("// KP: not tuned, leave the current value"));
        assertTrue(l.contains("// KD: not tuned, leave the current value"));
        assertTrue(l.contains("// MAX_POWER: not tuned, leave the current value"));
        for (String line : l) {
            boolean gainLine = line.contains("KP") || line.contains("KD") || line.contains("MAX_POWER");
            assertFalse(line, gainLine && line.contains("NaN"));
            assertFalse(line, gainLine && line.startsWith("public static final"));
        }
    }

    @Test
    public void tunedGainsStillPrintPasteLines() {
        List<String> l = TurretTools.pasteLines(-75, 95.25, 0, 1,
                new boolean[] { true, true, true }, 0.02, 0.001, 0.3);
        assertTrue(l.contains("public static final double KP = 0.02;"));
        assertTrue(l.contains("public static final double KD = 0.001;"));
        assertTrue(l.contains("public static final double MAX_POWER = 0.3;"));
        assertFalse(l.toString().contains("not tuned"));
    }

    @Test
    public void unsetLimitsAndHomeStillPrintNaN() {
        List<String> l = TurretTools.pasteLines(NAN, NAN, NAN, 1,
                new boolean[] { true, true, true }, 0.02, 0, 0.3);
        assertTrue(l.contains("public static final double MIN_DEG = Double.NaN;"));
        assertTrue(l.contains("public static final double MAX_DEG = Double.NaN;"));
        assertTrue(l.contains("public static final double HOME_ANGLE_DEG = Double.NaN;"));
        assertTrue(l.contains("public static final double KD = 0.0;")); // 0 is a real (tuned) value
    }
}
