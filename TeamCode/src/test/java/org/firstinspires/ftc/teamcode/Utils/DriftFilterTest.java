package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.DriveLogic.DriftFilter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Utils.DriveLogic.DriftFilter.AxisFilter;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.DriftFilter.Config;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.DriftFilter.PoseFilter;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.DriftFilter.RunningStats;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.DriftFilter.UpdateResult;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.DriftFilter.WindowAverager;
import org.junit.Test;

import java.util.List;
import java.util.Random;

// All numbers (sigma, R, P0, gate, limits, noise, seeds) are arbitrary TEST values, not robot values.
public class DriftFilterTest {

    private static final double NaN = Double.NaN;
    private static final double SIGMA = 0.2;   // drift random walk, in / sqrt(s)
    private static final double R = 1.0;       // vision variance, in^2 (std 1 in)
    private static final double P0 = 4.0;
    private static final double GATE = 5.0;
    private static final double DT = 0.02;

    private static AxisFilter axis() {
        return new AxisFilter(SIGMA, R, P0, GATE);
    }

    private static Config cfg() {
        Config c = new Config();
        c.sigmaXInPerSqrtSec = SIGMA;
        c.sigmaYInPerSqrtSec = SIGMA;
        c.rXIn2 = R;
        c.rYIn2 = R;
        c.initialVarianceIn2 = P0;
        c.gate = GATE;
        c.maxAgeSec = 0.1;
        c.maxSpeedInPerSec = 5;
        c.maxOmegaDps = 20;
        return c;
    }

    // ── Equations ──

    @Test
    public void oneUpdateFollowsTheEquations() {
        AxisFilter f = axis();
        assertEquals(0.0, f.getDrift(), 0.0);
        assertEquals(P0, f.getVariance(), 0.0);
        f.predict(0.5);
        double p = P0 + SIGMA * SIGMA * 0.5;
        assertEquals(p, f.getVariance(), 1e-12);
        // Pinpoint says 12, vision says 10: innovation = 12 - 10 - 0 = 2.
        assertEquals(UpdateResult.APPLIED, f.update(12, 10));
        double k = p / (p + R);
        assertEquals(k, f.getLastGain(), 1e-12);
        assertEquals(2.0, f.getLastInnovation(), 1e-12);
        assertEquals(k * 2.0, f.getDrift(), 1e-12);
        assertEquals((1 - k) * p, f.getVariance(), 1e-12);
        assertEquals(12 - k * 2.0, f.getCorrected(12), 1e-12);
        assertEquals(1, f.getAppliedCount());
    }

    @Test
    public void perUpdateVarianceOverridesTheDefault() {
        AxisFilter a = axis(), b = axis();
        a.update(12, 10, 0.25);
        b.update(12, 10);
        assertTrue("a more trusted reading pulls harder", a.getDrift() > b.getDrift());
        assertEquals(P0 / (P0 + 0.25), a.getLastGain(), 1e-12);
    }

    // ── Seeded simulation ──

    /** Result of one simulated run of a stationary robot whose Pinpoint drifts. */
    private static final class Sim {
        double rmsErr, maxErr, maxAbsDrift, finalP, maxPAfterWarmup;
        int outliersInjected, outliersRejected, applied;
    }

    private static Sim simulate(long seed, double seconds, double outlierProbability) {
        Random rng = new Random(seed);
        AxisFilter f = axis();
        Sim s = new Sim();
        final double truth = 50.0;
        double drift = 0, t = 0, nextVision = 0.3, sumSq = 0;
        int n = 0;
        while (t < seconds) {
            t += DT;
            drift += SIGMA * Math.sqrt(DT) * rng.nextGaussian();
            s.maxAbsDrift = Math.max(s.maxAbsDrift, Math.abs(drift));
            double pinpoint = truth + drift;
            f.predict(DT);
            if (t >= nextVision) {                                  // irregular vision times
                nextVision = t + 0.1 + 0.5 * rng.nextDouble();
                double vision = truth + Math.sqrt(R) * rng.nextGaussian();
                boolean outlier = rng.nextDouble() < outlierProbability;
                if (outlier) {
                    vision += (rng.nextBoolean() ? 1 : -1) * 30.0;  // e.g. a wrong tag
                    s.outliersInjected++;
                }
                UpdateResult u = f.update(pinpoint, vision);
                if (u == UpdateResult.OUTLIER) s.outliersRejected++;
            }
            if (t > 30) {                                           // after warm-up
                double err = f.getCorrected(pinpoint) - truth;
                sumSq += err * err;
                n++;
                s.maxErr = Math.max(s.maxErr, Math.abs(err));
                s.maxPAfterWarmup = Math.max(s.maxPAfterWarmup, f.getVariance());
            }
        }
        s.rmsErr = Math.sqrt(sumSq / n);
        s.finalP = f.getVariance();
        s.applied = f.getAppliedCount();
        return s;
    }

    @Test
    public void simulationErrorStaysBoundedAndConverges() {
        for (long seed : new long[] { 1, 2, 3, 6183 }) {
            Sim s = simulate(seed, 600, 0.0);
            // The raw Pinpoint wandered inches away; the corrected value stays within a fraction.
            assertTrue("seed " + seed + " drift " + s.maxAbsDrift, s.maxAbsDrift > 1.5);
            // Theory: vision about every 0.35 s, so steady-state P is about sqrt(Q*0.35*R) = 0.12 in^2
            // (std 0.35 in). Bounds are a few times that.
            assertTrue("seed " + seed + " rms " + s.rmsErr, s.rmsErr < 0.6);
            assertTrue("seed " + seed + " max " + s.maxErr, s.maxErr < 2.0);
            assertTrue("seed " + seed + " P " + s.maxPAfterWarmup, s.maxPAfterWarmup < 0.5);
            assertTrue("P converged far below P0", s.finalP < P0 / 8);
            assertTrue(s.finalP > 0);
        }
    }

    @Test
    public void simulationRejectsOutliers() {
        Sim clean = simulate(42, 600, 0.0);
        Sim dirty = simulate(42, 600, 0.05);
        assertTrue(dirty.outliersInjected > 20);
        assertEquals("every 30 in outlier is rejected", dirty.outliersInjected, dirty.outliersRejected);
        assertTrue("rms " + dirty.rmsErr, dirty.rmsErr < 0.6);
        assertTrue("max " + dirty.maxErr, dirty.maxErr < 2.0);
        assertEquals(0, clean.outliersInjected);
    }

    @Test
    public void outlierChangesNothing() {
        AxisFilter f = axis();
        f.update(12, 10);
        double drift = f.getDrift(), p = f.getVariance();
        // P + R is about 1.8, so the gate is about 5 * 1.34 = 6.7 in. An 80 in innovation is out.
        assertEquals(UpdateResult.OUTLIER, f.update(100, 20));
        assertEquals(drift, f.getDrift(), 0.0);
        assertEquals(p, f.getVariance(), 0.0);
        assertEquals(1, f.getRejectedCount());
        assertEquals(UpdateResult.OUTLIER, f.check(100, 20, R));
    }

    // ── No vision ──

    @Test
    public void withoutVisionTheEstimateHoldsAndPGrows() {
        AxisFilter f = axis();
        f.update(12, 10);
        double drift = f.getDrift(), p = f.getVariance(), last = p;
        for (int i = 0; i < 5000; i++) {
            f.predict(DT);
            assertTrue(f.getVariance() > last);
            last = f.getVariance();
        }
        assertEquals(drift, f.getDrift(), 0.0);
        assertEquals(p + SIGMA * SIGMA * 100.0, f.getVariance(), 1e-6); // linear in time
        assertEquals(40 - drift, f.getCorrected(40), 0.0);
    }

    // ── Reset ──

    @Test
    public void resetClearsDriftAndRestoresInitialP() {
        AxisFilter f = axis();
        f.predict(1);
        f.update(12, 10);
        f.reset();
        assertEquals(0.0, f.getDrift(), 0.0);
        assertEquals(P0, f.getVariance(), 0.0);
        assertEquals(33.0, f.getCorrected(33.0), 0.0);
        assertTrue(Double.isNaN(f.getLastInnovation()));
    }

    // ── Not configured ──

    @Test
    public void notConfiguredPassesThePinpointValueThrough() {
        AxisFilter[] unset = {
                new AxisFilter(NaN, NaN, NaN, NaN),
                new AxisFilter(NaN, R, P0, GATE),
                new AxisFilter(SIGMA, NaN, P0, GATE),
                new AxisFilter(SIGMA, R, NaN, GATE) };
        for (AxisFilter f : unset) {
            assertFalse(f.isConfigured());
            f.predict(1);
            assertEquals(UpdateResult.NOT_CONFIGURED, f.update(12, 10));
            assertEquals(12.345, f.getCorrected(12.345), 0.0);
            assertTrue("NaN in, NaN out: nothing is invented", Double.isNaN(f.getCorrected(NaN)));
            assertEquals(0.0, f.getDrift(), 0.0);
            assertEquals(0, f.getAppliedCount());
        }
    }

    @Test
    public void productionConfigIsAPassThrough() {
        PoseFilter f = new PoseFilter(DriftFilter.V2Config.create());
        assertFalse(f.isConfigured());
        f.predict(1);
        assertEquals(UpdateResult.NOT_CONFIGURED, f.update(12, 34, 10, 30, 0.01, 0, 0));
        assertEquals(12.0, f.getCorrectedX(12.0), 0.0);
        assertEquals(34.0, f.getCorrectedY(34.0), 0.0);
        assertFalse(new PoseFilter(new Config()).isConfigured());
    }

    @Test
    public void unsetGateRejectsEveryUpdate() {
        AxisFilter f = new AxisFilter(SIGMA, R, P0, NaN);
        assertTrue(f.isConfigured());
        assertEquals(UpdateResult.GATE_UNSET, f.update(12, 10));
        assertEquals(0.0, f.getDrift(), 0.0);
        assertEquals(12.0, f.getCorrected(12.0), 0.0);
    }

    // ── Numeric stability ──

    @Test
    public void zeroNegativeOrNaNDtDoesNothing() {
        AxisFilter f = axis();
        for (double dt : new double[] { 0, -1, NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY }) {
            f.predict(dt);
            assertEquals(P0, f.getVariance(), 0.0);
        }
    }

    @Test
    public void nanInputsAreRejectedAndChangeNothing() {
        AxisFilter f = axis();
        f.update(12, 10);
        double drift = f.getDrift(), p = f.getVariance();
        assertEquals(UpdateResult.BAD_INPUT, f.update(NaN, 10));
        assertEquals(UpdateResult.BAD_INPUT, f.update(12, NaN));
        assertEquals(UpdateResult.BAD_INPUT, f.update(12, Double.POSITIVE_INFINITY));
        assertEquals(UpdateResult.BAD_INPUT, f.update(12, 10, NaN));
        assertEquals(UpdateResult.BAD_INPUT, f.update(12, 10, 0));
        assertEquals(UpdateResult.BAD_INPUT, f.update(12, 10, -1));
        assertEquals(drift, f.getDrift(), 0.0);
        assertEquals(p, f.getVariance(), 0.0);
        assertFalse(Double.isNaN(f.getCorrected(12)));
    }

    @Test
    public void veryLongRunStaysFiniteAndPStaysPositive() {
        Random rng = new Random(7);
        AxisFilter f = axis();
        for (int i = 0; i < 2_000_000; i++) {           // about 11 hours at 50 Hz
            f.predict(DT);
            if (i % 3 == 0) f.update(50 + 0.001 * i, 50 + rng.nextGaussian());
            if (i % 100_000 == 0) {
                assertTrue(f.getVariance() > 0);
                assertFalse(Double.isNaN(f.getDrift()) || Double.isInfinite(f.getDrift()));
            }
        }
        assertTrue(f.getVariance() > 0 && f.getVariance() < P0);
        // Updates on every loop with a tiny R must not drive P to 0 or below.
        AxisFilter g = new AxisFilter(0, 1e-12, 1.0, GATE);  // sigma 0: P only ever shrinks
        for (int i = 0; i < 1_000_000; i++) g.update(5, 5);
        assertTrue("P " + g.getVariance(), g.getVariance() > 0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void zeroInitialPThrows() {
        new AxisFilter(SIGMA, R, 0, GATE);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeSigmaThrows() {
        new AxisFilter(-0.1, R, P0, GATE);
    }

    @Test(expected = IllegalArgumentException.class)
    public void zeroRThrows() {
        new AxisFilter(SIGMA, 0, P0, GATE);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullConfigThrows() {
        new PoseFilter(null);
    }

    // ── PoseFilter gating ──

    @Test
    public void poseFilterAppliesBothAxes() {
        PoseFilter f = new PoseFilter(cfg());
        assertTrue(f.isConfigured());
        assertNull(f.getLastResult());
        assertEquals(UpdateResult.APPLIED, f.update(12, 34, 10, 37, 0.05, 0, 0));
        assertTrue(f.getCorrectedX(12) < 12 && f.getCorrectedX(12) > 10);
        assertTrue(f.getCorrectedY(34) > 34 && f.getCorrectedY(34) < 37);
        assertEquals(UpdateResult.APPLIED, f.getLastResult());
        f.reset();
        assertEquals(12.0, f.getCorrectedX(12.0), 0.0);
        assertEquals(P0, f.getX().getVariance(), 0.0);
        assertEquals(P0, f.getY().getVariance(), 0.0);
    }

    @Test
    public void poseFilterRejectsOldMovingOrRotating() {
        PoseFilter f = new PoseFilter(cfg());
        assertEquals(UpdateResult.TOO_OLD, f.update(12, 34, 10, 37, 0.11, 0, 0));
        assertEquals(UpdateResult.TOO_OLD, f.update(12, 34, 10, 37, -0.01, 0, 0));
        assertEquals(UpdateResult.MOVING, f.update(12, 34, 10, 37, 0.05, 5.1, 0));
        assertEquals(UpdateResult.ROTATING, f.update(12, 34, 10, 37, 0.05, 0, -20.1));
        assertEquals(UpdateResult.BAD_INPUT, f.update(12, 34, 10, 37, NaN, 0, 0));
        assertEquals(UpdateResult.BAD_INPUT, f.update(12, 34, 10, 37, 0.05, NaN, 0));
        assertEquals(UpdateResult.BAD_INPUT, f.update(12, 34, 10, 37, 0.05, 0, NaN));
        assertEquals(UpdateResult.BAD_INPUT, f.update(12, 34, NaN, 37, 0.05, 0, 0));
        assertEquals(0.0, f.getX().getDrift(), 0.0);
        assertEquals(0.0, f.getY().getDrift(), 0.0);
        assertEquals(UpdateResult.APPLIED, f.update(12, 34, 10, 37, 0.1, 5, 20)); // at the limits: allowed
    }

    @Test
    public void poseFilterUnsetLimitsRejectEverything() {
        for (int k = 0; k < 3; k++) {
            Config c = cfg();
            if (k == 0) c.maxAgeSec = NaN;
            if (k == 1) c.maxSpeedInPerSec = NaN;
            if (k == 2) c.maxOmegaDps = NaN;
            PoseFilter f = new PoseFilter(c);
            assertEquals(UpdateResult.LIMITS_UNSET, f.update(12, 34, 10, 37, 0.0, 0, 0));
            assertEquals(12.0, f.getCorrectedX(12.0), 0.0);
        }
        Config c = cfg();
        c.gate = NaN;
        assertEquals(UpdateResult.GATE_UNSET, new PoseFilter(c).update(12, 34, 10, 37, 0.0, 0, 0));
    }

    @Test
    public void poseFilterOutlierOnOneAxisRejectsBoth() {
        PoseFilter f = new PoseFilter(cfg());
        assertEquals(UpdateResult.OUTLIER, f.update(12, 34, 10, 90, 0.05, 0, 0)); // y is 56 in off
        assertEquals(0.0, f.getX().getDrift(), 0.0);
        assertEquals(0.0, f.getY().getDrift(), 0.0);
        assertEquals(0, f.getX().getAppliedCount());
    }

    // ── Drift-logger statistics ──

    @Test
    public void windowAveragerMakesOneMeanPerWindow() {
        WindowAverager w = new WindowAverager(1.0, 100);
        for (int i = 0; i < 250; i++) w.add(i < 100 ? 2.0 : i < 200 ? 4.0 : 9.0, i * 0.01);
        assertEquals(2, w.windowCount());                // the third window is not finished
        assertEquals(2.0, w.means()[0], 1e-12);
        assertEquals(4.0, w.means()[1], 1e-12);
        w.add(NaN, 2.5);                                 // ignored
        w.add(1.0, NaN);                                 // ignored
        w.add(9.0, 3.0);
        assertEquals(3, w.windowCount());
        assertEquals(9.0, w.means()[2], 1e-12);
        w.reset();
        assertEquals(0, w.windowCount());
    }

    @Test
    public void windowAveragerStopsAtMaxWindows() {
        WindowAverager w = new WindowAverager(1.0, 3);
        for (int i = 0; i < 1000; i++) w.add(1.0, i * 0.1);
        assertEquals(3, w.windowCount());
        assertTrue(w.isFull());
    }

    @Test
    public void lagSigmaOfAKnownSequence() {
        // Means 0, 1, 2, ... (a steady creep of 1 per 1 s window): every lag-k difference is k,
        // so RMS / sqrt(k) = sqrt(k).
        double[] m = new double[40];
        for (int i = 0; i < m.length; i++) m[i] = i;
        assertEquals(1.0, DriftFilter.lagSigma(m, 1.0, 1), 1e-12);
        assertEquals(2.0, DriftFilter.lagSigma(m, 1.0, 4), 1e-12);
        // A 4 s window with the same means: the time per lag is 4x, so sigma halves.
        assertEquals(0.5, DriftFilter.lagSigma(m, 4.0, 1), 1e-12);
    }

    @Test
    public void randomWalkSigmaRecoversASimulatedWalk() {
        // Stationary robot, pose sampled at 50 Hz with a random-walk drift, averaged over 1 s windows.
        Random rng = new Random(2026);
        WindowAverager w = new WindowAverager(1.0, 5000);
        double drift = 0, t = 0;
        for (int i = 0; i < 50 * 3000; i++) {
            t += DT;
            drift += SIGMA * Math.sqrt(DT) * rng.nextGaussian();
            w.add(10 + drift, t);
        }
        double est = DriftFilter.randomWalkSigma(w.means(), 1.0);
        // Averaging inside each window makes this method read a little low (about 8% over these
        // lags; see the README). Accept 0.75x to 1.1x of the true value.
        assertTrue("estimate " + est, est > 0.75 * SIGMA && est < 1.1 * SIGMA);
    }

    @Test
    public void randomWalkSigmaNeedsEnoughData() {
        assertTrue(Double.isNaN(DriftFilter.randomWalkSigma(new double[8], 1.0)));  // lag 1 has only 7 diffs
        assertFalse(Double.isNaN(DriftFilter.randomWalkSigma(new double[9], 1.0)));
        assertEquals(0.0, DriftFilter.randomWalkSigma(new double[9], 1.0), 0.0);    // perfectly still
        assertTrue(Double.isNaN(DriftFilter.randomWalkSigma(null, 1.0)));
        assertTrue(Double.isNaN(DriftFilter.randomWalkSigma(new double[50], NaN)));
        double[] bad = new double[50];
        bad[10] = NaN;
        assertTrue(Double.isNaN(DriftFilter.randomWalkSigma(bad, 1.0)));
    }

    @Test
    public void runningStats() {
        RunningStats s = new RunningStats();
        assertTrue(Double.isNaN(s.mean()));
        s.add(2);
        assertTrue("one sample has no variance", Double.isNaN(s.variance()));
        s.add(4);
        s.add(NaN);     // ignored
        s.add(4);
        s.add(4);
        s.add(5);
        s.add(5);
        s.add(7);
        s.add(9);
        assertEquals(8, s.count());
        assertEquals(5.0, s.mean(), 1e-12);
        assertEquals(32.0 / 7.0, s.variance(), 1e-12);
        assertEquals(Math.sqrt(32.0 / 7.0), s.stdDev(), 1e-12);
        s.reset();
        assertEquals(0, s.count());
    }

    @Test
    public void pasteLines() {
        List<String> l = DriftFilter.pasteLines(0.0123456, NaN, 0.5, 2);
        assertEquals(5, l.size());
        assertEquals("public static final double SIGMA_X_IN_PER_SQRT_SEC = 0.012346;  // Q", l.get(1));
        assertEquals("public static final double SIGMA_Y_IN_PER_SQRT_SEC = Double.NaN;  // Q", l.get(2));
        assertEquals("public static final double R_X_IN2 = 0.500000;  // R", l.get(3));
        assertEquals("public static final double R_Y_IN2 = 2.000000;  // R", l.get(4));
    }
}
