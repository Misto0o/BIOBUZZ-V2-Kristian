package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.SensorPairCombiner;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.SensorPairCombiner.Mode;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.SensorPairCombiner.Result;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.SensorPairCombiner.Status;
import org.junit.Test;

// Distances, thresholds and times below are arbitrary TEST values, not robot values.
public class SensorPairCombinerTest {

    private static final double NaN = Double.NaN;
    private static final double[] INVALID = { Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, -0.5 };

    private static void assertResult(Result r, double dist, Status s) {
        assertEquals(r.toString(), s, r.status);
        if (Double.isNaN(dist)) assertTrue(r.toString(), Double.isNaN(r.distIn));
        else assertEquals(r.toString(), dist, r.distIn, 0.0);
    }

    // ── Both valid ──

    @Test
    public void anyTakesSmaller() {
        assertResult(SensorPairCombiner.combine(1.0, 5.0, Mode.ANY, true), 1.0, Status.BOTH_OK);
        assertResult(SensorPairCombiner.combine(5.0, 1.0, Mode.ANY, false), 1.0, Status.BOTH_OK);
    }

    @Test
    public void allTakesLarger() {
        assertResult(SensorPairCombiner.combine(1.0, 5.0, Mode.ALL, true), 5.0, Status.BOTH_OK);
        assertResult(SensorPairCombiner.combine(5.0, 1.0, Mode.ALL, false), 5.0, Status.BOTH_OK);
    }

    @Test
    public void zeroIsValid() {
        assertResult(SensorPairCombiner.combine(0.0, 3.0, Mode.ANY, false), 0.0, Status.BOTH_OK);
    }

    @Test
    public void anyPresentIfEitherSeesBall() {
        double th = 2.0;
        assertTrue(SensorPairCombiner.combine(1.0, 6.0, Mode.ANY, true).present(th));
        assertTrue(SensorPairCombiner.combine(6.0, 1.0, Mode.ANY, true).present(th));
        assertFalse(SensorPairCombiner.combine(6.0, 6.0, Mode.ANY, true).present(th));
    }

    @Test
    public void allPresentOnlyIfBothSeeBall() {
        double th = 2.0;
        assertTrue(SensorPairCombiner.combine(1.0, 1.5, Mode.ALL, true).present(th));
        assertFalse(SensorPairCombiner.combine(1.0, 6.0, Mode.ALL, true).present(th));
        assertFalse(SensorPairCombiner.combine(6.0, 1.0, Mode.ALL, true).present(th));
    }

    @Test
    public void presentAtThresholdIsInclusive() {
        assertTrue(SensorPairCombiner.combine(2.0, 6.0, Mode.ANY, true).present(2.0));
    }

    // ── One invalid ──

    @Test
    public void invalidBFallsBackToAWhenIgnoring() {
        for (Mode m : Mode.values()) {
            for (double bad : INVALID) {
                assertResult(SensorPairCombiner.combine(3.0, bad, m, true), 3.0, Status.ONLY_A);
            }
        }
    }

    @Test
    public void invalidAFallsBackToBWhenIgnoring() {
        for (Mode m : Mode.values()) {
            for (double bad : INVALID) {
                assertResult(SensorPairCombiner.combine(bad, 4.0, m, true), 4.0, Status.ONLY_B);
            }
        }
    }

    @Test
    public void oneInvalidGivesNaNWhenNotIgnoring() {
        for (Mode m : Mode.values()) {
            for (double bad : INVALID) {
                assertResult(SensorPairCombiner.combine(3.0, bad, m, false), NaN, Status.ONLY_A);
                assertResult(SensorPairCombiner.combine(bad, 4.0, m, false), NaN, Status.ONLY_B);
            }
        }
    }

    // ── Both invalid ──

    @Test
    public void bothInvalidGivesNaN() {
        for (Mode m : Mode.values()) {
            for (boolean ignore : new boolean[] { true, false }) {
                for (double a : INVALID) {
                    for (double b : INVALID) {
                        Result r = SensorPairCombiner.combine(a, b, m, ignore);
                        assertResult(r, NaN, Status.BOTH_INVALID);
                        assertFalse(r.present(2.0));
                    }
                }
            }
        }
    }

    @Test
    public void nanThresholdIsNeverPresent() {
        assertFalse(SensorPairCombiner.combine(1.0, 1.0, Mode.ANY, true).present(NaN));
    }

    @Test
    public void isValid() {
        assertTrue(SensorPairCombiner.isValid(0.0));
        assertTrue(SensorPairCombiner.isValid(6.0));
        for (double bad : INVALID) assertFalse(SensorPairCombiner.isValid(bad));
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullModeThrows() {
        SensorPairCombiner.combine(1.0, 1.0, null, true);
    }

    // ── Single-sensor case: no behavior change ──

    /**
     * Two controllers run side by side through intake, full, shoot and empty: one gets the raw
     * sensor readings (as before Stage E1), the other gets combine(raw, NaN, ANY, true).
     * Every output must be identical.
     */
    @Test
    public void singleSensorBehavesExactlyAsBefore() {
        for (Mode m : Mode.values()) {
            IntakeTransferController.Config c = new IntakeTransferController.Config();
            c.sensor1ThresholdIn = 2.0;
            c.sensor2ThresholdIn = 2.0;
            c.presentDebounceSec = 0.05;
            c.absentDebounceSec = 0.05;
            c.emptyDebounceSec = 0.3;
            IntakeTransferController raw = new IntakeTransferController(c);
            IntakeTransferController comb = new IntakeTransferController(c);

            RobotMode mode = RobotMode.INTAKE;
            double t = 0;
            int steps = 0;
            for (int i = 0; i < 400; i++, t += 0.01) {
                // Script: 4 balls pass sensor 1 (14 loops each), then SHOOT with sensor 2 seeing
                // balls, then sensor 2 empty until the controller switches back to INTAKE.
                double s1 = (i < 56 && (i % 14) < 7) ? 1.0 : 6.0;
                double s2 = i < 120 ? 1.0 : 6.0;
                if (i == 70) mode = RobotMode.SHOOT;
                if (i == 300) s1 = NaN; // a missing reading must also match

                IntakeTransferController.Inputs a = inputs(mode, t, s1, s2);
                IntakeTransferController.Inputs b = inputs(mode, t,
                        SensorPairCombiner.combine(s1, NaN, m, true).distIn,
                        SensorPairCombiner.combine(s2, NaN, m, true).distIn);
                IntakeTransferController.Output oa = raw.update(a);
                IntakeTransferController.Output ob = comb.update(b);
                assertEquals("loop " + i, oa.toString(), ob.toString());
                mode = oa.requestedMode;
                steps++;
            }
            assertEquals(400, steps);
        }
    }

    private static IntakeTransferController.Inputs inputs(RobotMode mode, double t, double s1, double s2) {
        IntakeTransferController.Inputs x = new IntakeTransferController.Inputs();
        x.mode = mode;
        x.nowSec = t;
        x.sensor1DistIn = s1;
        x.sensor2DistIn = s2;
        x.gateConfigured = true;
        return x;
    }
}
