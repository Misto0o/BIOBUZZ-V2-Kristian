package org.firstinspires.ftc.teamcode.tuning.throwaway;

import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriftLogger.DriftStats;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriftLogger.DriftStats.WindowAverager;
import org.junit.Test;

import java.util.Locale;
import java.util.Random;

/**
 * Fix run, Fix 1: the drift-logger sigma estimator and the window-averaging bias.
 *
 * Hypothesis under test: for a random walk averaged over equal windows of width w, the difference
 * of two window means L windows apart has variance sigma^2 * w * (L - 1/3), so the raw per-lag
 * estimate (DriftStats.lagSigma) reads low by sqrt(1 - 1/(3L)).
 *
 * All numbers (sigma, rates, seeds, run counts) are arbitrary TEST values, not robot values.
 */
public class DriftSigmaBiasTest {

    private static final double SIGMA = 0.3;      // true random-walk size, units / sqrt(s)
    private static final double WINDOW_SEC = 1.0;

    /** One simulated stationary sensor: a random walk sampled at hz, averaged by the real WindowAverager. */
    private static double[] simulate(long seed, int hz, int seconds) {
        Random rng = new Random(seed);
        WindowAverager w = new WindowAverager(WINDOW_SEC, seconds + 10);
        double step = SIGMA * Math.sqrt(1.0 / hz);
        double x = 0;
        for (int i = 0; i <= hz * seconds; i++) {
            w.add(5.0 + x, i / (double) hz); // exact sample times: windows are exactly WINDOW_SEC wide
            x += step * rng.nextGaussian();
        }
        return w.means();
    }

    /** {rawRms, correctedRms, correctedMean} ratios to the true sigma for one lag, over many runs. */
    private static double[] measure(int lag, int runs, int hz, int seconds) {
        double sumRawSq = 0, sumCorSq = 0, sumCor = 0;
        for (int r = 0; r < runs; r++) {
            double[] m = simulate(1000 + r, hz, seconds);
            double raw = DriftStats.lagSigma(m, WINDOW_SEC, lag);
            double cor = DriftStats.lagSigmaCorrected(m, WINDOW_SEC, lag);
            sumRawSq += raw * raw;
            sumCorSq += cor * cor;
            sumCor += cor;
        }
        return new double[] {
                Math.sqrt(sumRawSq / runs) / SIGMA, Math.sqrt(sumCorSq / runs) / SIGMA, sumCor / runs / SIGMA };
    }

    @Test
    public void biasFactorFormula() {
        assertEquals(Math.sqrt(2.0 / 3.0), DriftStats.windowAverageBias(1), 1e-15);
        assertEquals(Math.sqrt(5.0 / 6.0), DriftStats.windowAverageBias(2), 1e-15);
        assertEquals(Math.sqrt(23.0 / 24.0), DriftStats.windowAverageBias(8), 1e-15);
        assertTrue(Double.isNaN(DriftStats.windowAverageBias(0)));
        assertTrue(Double.isNaN(DriftStats.windowAverageBias(-1)));
    }

    /**
     * The measurement that decides the hypothesis. 400 seeded runs of 300 s at 50 Hz per lag.
     * The RMS over runs is used for the comparison because the hypothesis is about the VARIANCE.
     * The measured numbers are printed (they are copied into REVIEW_REPORT.md).
     */
    @Test
    public void rawEstimateReadsLowByThePredictedFactorAtEveryLag() {
        for (int lag : DriftStats.LAGS) {
            double[] r = measure(lag, 400, 50, 300);
            double predicted = DriftStats.windowAverageBias(lag);
            System.out.println(String.format(Locale.US,
                    "BIAS lag=%d raw/true=%.4f predicted=%.4f corrected/true(rms)=%.4f corrected/true(mean)=%.4f",
                    lag, r[0], predicted, r[1], r[2]));
            assertEquals("raw bias at lag " + lag, predicted, r[0], 0.01);
        }
    }

    /** Stated tolerance: averaged over 400 runs, the corrected estimate is within 2% of the truth at every lag. */
    @Test
    public void correctedEstimateIsWithinTwoPercentAtEveryLag() {
        for (int lag : DriftStats.LAGS) {
            double[] r = measure(lag, 400, 50, 300);
            assertEquals("corrected (rms over runs) at lag " + lag, 1.0, r[1], 0.02);
            assertEquals("corrected (mean over runs) at lag " + lag, 1.0, r[2], 0.02);
        }
    }

    /** The pasted value (average of the corrected lags): within 2% on average, and the raw one about 8% low. */
    @Test
    public void combinedEstimateCorrectedVersusRaw() {
        double sumCor = 0, sumRaw = 0;
        int runs = 400;
        for (int r = 0; r < runs; r++) {
            double[] m = simulate(5000 + r, 50, 300);
            sumCor += DriftStats.randomWalkSigma(m, WINDOW_SEC);
            sumRaw += DriftStats.randomWalkSigmaRaw(m, WINDOW_SEC);
        }
        double cor = sumCor / runs / SIGMA, raw = sumRaw / runs / SIGMA;
        System.out.println(String.format(Locale.US, "BIAS combined corrected/true=%.4f raw/true=%.4f", cor, raw));
        assertEquals(1.0, cor, 0.02);
        double predictedRaw = 0;
        for (int lag : DriftStats.LAGS) predictedRaw += DriftStats.windowAverageBias(lag) / DriftStats.LAGS.length;
        assertEquals(predictedRaw, raw, 0.02); // about 0.916
        assertTrue(raw < cor);
    }

    /** One single run is noisy: 20 separate 10-minute runs each land within 15% of the truth. */
    @Test
    public void singleTenMinuteRunIsWithinFifteenPercent() {
        double worst = 0;
        for (int r = 0; r < 20; r++) {
            double est = DriftStats.randomWalkSigma(simulate(9000 + r, 50, 600), WINDOW_SEC);
            worst = Math.max(worst, Math.abs(est / SIGMA - 1.0));
            assertEquals("seed " + (9000 + r), 1.0, est / SIGMA, 0.15);
        }
        System.out.println(String.format(Locale.US, "BIAS single 600 s run, worst error of 20 = %.1f%%", worst * 100));
    }

    /** The correction assumes many samples per window. With ONE sample per window there is no averaging,
     *  the raw estimate is already right and the corrected one reads HIGH. Documented limitation. */
    @Test
    public void oneSamplePerWindowNeedsNoCorrection() {
        double[] r = measure(1, 400, 1, 300);
        System.out.println(String.format(Locale.US,
                "BIAS 1 sample/window lag=1 raw/true=%.4f corrected/true=%.4f", r[0], r[1]));
        assertEquals(1.0, r[0], 0.02);
        assertEquals(1.0 / DriftStats.windowAverageBias(1), r[1], 0.03);
    }

    @Test
    public void correctedAndRawRelationAndInvalidInputs() {
        double[] m = simulate(1, 50, 60);
        for (int lag : DriftStats.LAGS) {
            assertEquals(DriftStats.lagSigma(m, WINDOW_SEC, lag) / DriftStats.windowAverageBias(lag),
                    DriftStats.lagSigmaCorrected(m, WINDOW_SEC, lag), 1e-15);
        }
        assertTrue(Double.isNaN(DriftStats.lagSigmaCorrected(m, WINDOW_SEC, 0)));
        assertTrue(Double.isNaN(DriftStats.lagSigmaCorrected(null, WINDOW_SEC, 1)));
        assertTrue(Double.isNaN(DriftStats.lagSigmaCorrected(new double[5], WINDOW_SEC, 1)));
        assertTrue(Double.isNaN(DriftStats.randomWalkSigmaRaw(new double[8], WINDOW_SEC)));
        assertTrue(Double.isNaN(DriftStats.randomWalkSigmaRaw(null, WINDOW_SEC)));
        assertEquals(0.0, DriftStats.randomWalkSigma(new double[20], WINDOW_SEC), 0.0);
    }
}
