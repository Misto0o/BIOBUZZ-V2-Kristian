package org.firstinspires.ftc.teamcode.tuning.throwaway;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriftLogger.DriftStats;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriftLogger.DriftStats.RunningStats;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriftLogger.DriftStats.WindowAverager;
import org.junit.Test;

import java.util.List;
import java.util.Random;

// All numbers are arbitrary TEST values. The statistics part of the old DriftFilterTest, unchanged.
public class DriftStatsTest {

    private static final double NaN = Double.NaN;
    private static final double SIGMA = 0.2;   // drift random walk, in / sqrt(s)
    private static final double DT = 0.02;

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
        assertEquals(1.0, DriftStats.lagSigma(m, 1.0, 1), 1e-12);
        assertEquals(2.0, DriftStats.lagSigma(m, 1.0, 4), 1e-12);
        // A 4 s window with the same means: the time per lag is 4x, so sigma halves.
        assertEquals(0.5, DriftStats.lagSigma(m, 4.0, 1), 1e-12);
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
        double est = DriftStats.randomWalkSigma(w.means(), 1.0);
        // Averaging inside each window makes this method read a little low (about 8% over these
        // lags; see the README). Accept 0.75x to 1.1x of the true value.
        assertTrue("estimate " + est, est > 0.75 * SIGMA && est < 1.1 * SIGMA);
    }

    @Test
    public void randomWalkSigmaNeedsEnoughData() {
        assertTrue(Double.isNaN(DriftStats.randomWalkSigma(new double[8], 1.0)));  // lag 1 has only 7 diffs
        assertFalse(Double.isNaN(DriftStats.randomWalkSigma(new double[9], 1.0)));
        assertEquals(0.0, DriftStats.randomWalkSigma(new double[9], 1.0), 0.0);    // perfectly still
        assertTrue(Double.isNaN(DriftStats.randomWalkSigma(null, 1.0)));
        assertTrue(Double.isNaN(DriftStats.randomWalkSigma(new double[50], NaN)));
        double[] bad = new double[50];
        bad[10] = NaN;
        assertTrue(Double.isNaN(DriftStats.randomWalkSigma(bad, 1.0)));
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
        List<String> l = DriftStats.pasteLines(0.0123456, NaN, 0.5, 2);
        assertEquals(5, l.size());
        assertEquals("public static final double SIGMA_X_IN_PER_SQRT_SEC = 0.012346;  // Q", l.get(1));
        assertEquals("public static final double SIGMA_Y_IN_PER_SQRT_SEC = Double.NaN;  // Q", l.get(2));
        assertEquals("public static final double R_X_IN2 = 0.500000;  // R", l.get(3));
        assertEquals("public static final double R_Y_IN2 = 2.000000;  // R", l.get(4));
    }
}
