package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Vision.Vision.FloorVision.Persistence;
import org.firstinspires.ftc.teamcode.Vision.Vision.FloorVision.Selection;
import org.firstinspires.ftc.teamcode.Vision.Vision.FloorVision.SizeByRow;
import org.firstinspires.ftc.teamcode.Vision.Vision.FloorVision.Target;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.Vision.Vision.FloorVision;

/** FloorVision size-by-row model, persistence filter and filter chain. Numbers are test inputs, not robot values. */
public class FloorVisionNoiseFilterTest {

    private static final double NAN = Double.NaN, EPS = 1e-9;

    private static Target at(double x, double y, double r) {
        return new Target(x, y, r, 1000, 0.9, 640);
    }

    private static List<Target> frame(Target... t) {
        return Arrays.asList(t);
    }

    // ── SizeByRow: fit ──

    @Test
    public void fitRecoversExactLine() {
        double[] ys = {100, 200, 300, 400};
        double[] rs = new double[4];
        for (int i = 0; i < 4; i++) rs[i] = 5 + 0.05 * ys[i];
        SizeByRow m = SizeByRow.fit(ys, rs);
        assertTrue(m.isCalibrated());
        assertEquals(5, m.a, 1e-9);
        assertEquals(0.05, m.b, 1e-12);
        assertEquals(0.0, m.largestDeviation(ys, rs), 1e-12);
        assertEquals(20, m.expectedRadius(300), 1e-9);
    }

    @Test
    public void fitIsLeastSquaresWithNoise() {
        // Points (0,1), (1,3), (2,2): least squares gives b = 0.5, a = 1.5.
        SizeByRow m = SizeByRow.fit(new double[]{0, 1, 2}, new double[]{1, 3, 2});
        assertEquals(0.5, m.b, EPS);
        assertEquals(1.5, m.a, EPS);
        // Expected at y=1 is 2.0, sample 3 -> 0.5 deviation; at y=0 expected 1.5, sample 1 -> 1/3.
        assertEquals(0.5, m.largestDeviation(new double[]{0, 1, 2}, new double[]{1, 3, 2}), EPS);
    }

    @Test
    public void fitNeedsMinSamples() {
        assertFalse(SizeByRow.fit(new double[]{}, new double[]{}).isCalibrated());
        assertFalse(SizeByRow.fit(new double[]{100}, new double[]{10}).isCalibrated());
        assertFalse(SizeByRow.fit(new double[]{100, 200}, new double[]{10, 20}).isCalibrated());
        assertTrue(SizeByRow.fit(new double[]{100, 200, 300}, new double[]{10, 20, 30}).isCalibrated());
        assertEquals(3, SizeByRow.MIN_SAMPLES);
    }

    @Test
    public void fitSkipsNaNSamplesAndCountsOnlyValidOnes() {
        // 3 entries but one NaN y and one NaN radius -> only 1 valid -> UNSET
        assertFalse(SizeByRow.fit(new double[]{100, NAN, 300}, new double[]{10, 20, NAN}).isCalibrated());
        // NaN sample ignored, remaining 3 fit exactly
        SizeByRow m = SizeByRow.fit(new double[]{100, NAN, 200, 300}, new double[]{10, 99, 20, 30});
        assertEquals(0.1, m.b, EPS);
        assertEquals(0.0, m.a, EPS);
        // non-positive radius ignored
        assertFalse(SizeByRow.fit(new double[]{100, 200, 300}, new double[]{10, 0, -5}).isCalibrated());
    }

    @Test
    public void fitRejectsBadArrays() {
        assertFalse(SizeByRow.fit(null, new double[]{1, 2, 3}).isCalibrated());
        assertFalse(SizeByRow.fit(new double[]{1, 2, 3}, null).isCalibrated());
        assertFalse(SizeByRow.fit(new double[]{1, 2, 3}, new double[]{1, 2}).isCalibrated());
    }

    @Test
    public void fitDegenerateSameRowIsUnset() {
        assertFalse(SizeByRow.fit(new double[]{240, 240, 240, 240}, new double[]{10, 11, 12, 13}).isCalibrated());
    }

    // ── SizeByRow: accept / reject ──

    @Test
    public void acceptsWithinToleranceRejectsOutside() {
        SizeByRow m = new SizeByRow(0, 0.1); // expected r = 0.1 y -> 20 px at y=200
        assertTrue(m.accepts(200, 20, 0.2));
        assertTrue(m.accepts(200, 24, 0.2));   // +20% exactly
        assertTrue(m.accepts(200, 16, 0.2));   // -20% exactly
        assertFalse(m.accepts(200, 24.5, 0.2));
        assertFalse(m.accepts(200, 15.5, 0.2));
        assertFalse("big highlight far up the image", m.accepts(50, 20, 0.2));
        assertEquals(0.25, m.relativeDeviation(200, 25), EPS);
    }

    @Test
    public void unsetModelOrNaNToleranceDisablesFiltering() {
        assertTrue(SizeByRow.UNSET.isDisabled(0.2));
        assertTrue(SizeByRow.UNSET.accepts(200, 999, 0.2));
        SizeByRow m = new SizeByRow(0, 0.1);
        assertTrue(m.isDisabled(NAN));
        assertTrue(m.accepts(200, 999, NAN));
        assertTrue(m.isDisabled(-0.1));
        assertTrue(new SizeByRow(NAN, 0.1).isDisabled(0.2));
        assertTrue(new SizeByRow(1, NAN).isDisabled(0.2));
        assertFalse(m.isDisabled(0.2));
    }

    @Test
    public void enabledModelRejectsNaNRadiusAndNonPositiveExpected() {
        SizeByRow m = new SizeByRow(-10, 0.1); // expected <= 0 for y <= 100
        assertFalse(m.accepts(200, NAN, 0.5));
        assertFalse(m.accepts(NAN, 10, 0.5));
        assertFalse("outside calibrated range (expected <= 0)", m.accepts(50, 5, 0.5));
        assertTrue(Double.isNaN(m.relativeDeviation(50, 5)));
        assertTrue(Double.isNaN(SizeByRow.UNSET.expectedRadius(100)));
        assertTrue(Double.isNaN(SizeByRow.UNSET.largestDeviation(new double[]{1}, new double[]{1})));
    }

    // ── Persistence ──

    private static Persistence persist(double n, double m, double d) {
        Persistence p = new Persistence();
        p.configure(n, m, d);
        return p;
    }

    @Test
    public void nanSettingsDisablePersistence() {
        double[][] bad = {{NAN, 5, 20}, {3, NAN, 20}, {3, 5, NAN}, {0, 5, 20}, {6, 5, 20}, {3, 5, -1}};
        for (double[] b : bad) {
            Persistence p = persist(b[0], b[1], b[2]);
            assertFalse(Arrays.toString(b), p.isEnabled());
            assertEquals("disabled passes everything", 1, p.update(frame(at(100, 100, 10))).size());
        }
        assertTrue(persist(3, 5, 20).isEnabled());
    }

    @Test
    public void steadyBallCountsAfterNFrames() {
        Persistence p = persist(3, 5, 20);
        assertTrue(p.update(frame(at(100, 100, 10))).isEmpty());
        assertTrue(p.update(frame(at(101, 100, 10))).isEmpty());
        assertEquals(1, p.update(frame(at(102, 101, 10))).size());
        assertEquals(1, p.update(frame(at(102, 101, 10))).size());
    }

    @Test
    public void flickerNeverCounts() {
        // A highlight seen 1 frame in 3 never reaches 3 hits in 5 frames.
        Persistence p = persist(3, 5, 20);
        for (int i = 0; i < 30; i++) {
            List<Target> out = p.update(i % 3 == 0 ? frame(at(300, 200, 8)) : Collections.<Target>emptyList());
            assertTrue("frame " + i, out.isEmpty());
        }
    }

    @Test
    public void randomSpeckleInDifferentPlacesNeverCounts() {
        Persistence p = persist(2, 3, 10);
        double[] xs = {50, 200, 350, 500, 80, 260};
        for (double x : xs) assertTrue(p.update(frame(at(x, 300, 5))).isEmpty());
    }

    @Test
    public void movingBallIsTracked() {
        // Moves 15 px per frame with a 20 px gate: stays one track. Total travel far exceeds the gate.
        Persistence p = persist(3, 5, 20);
        int counted = 0;
        for (int i = 0; i < 10; i++) {
            if (!p.update(frame(at(100 + 15 * i, 200, 10))).isEmpty()) counted++;
        }
        assertEquals("counted from frame 3 on", 8, counted);
    }

    @Test
    public void tooFastBallIsNotTracked() {
        Persistence p = persist(3, 5, 20);
        for (int i = 0; i < 10; i++) assertTrue(p.update(frame(at(100 + 40 * i, 200, 10))).isEmpty());
    }

    @Test
    public void ballDisappearsBrieflyAndReturns() {
        Persistence p = persist(3, 5, 20);
        for (int i = 0; i < 4; i++) p.update(frame(at(200, 200, 10)));     // 4 hits
        assertTrue(p.update(Collections.<Target>emptyList()).isEmpty());     // miss: hits in window = 4
        assertEquals("returns: still >= 3 of last 5", 1, p.update(frame(at(205, 200, 10))).size());
    }

    @Test
    public void ballGoneLongerThanWindowStartsOver() {
        Persistence p = persist(3, 5, 20);
        for (int i = 0; i < 5; i++) p.update(frame(at(200, 200, 10)));
        for (int i = 0; i < 5; i++) assertTrue(p.update(Collections.<Target>emptyList()).isEmpty());
        assertTrue("first frame back", p.update(frame(at(200, 200, 10))).isEmpty());
        assertTrue(p.update(frame(at(200, 200, 10))).isEmpty());
        assertEquals(1, p.update(frame(at(200, 200, 10))).size());
    }

    @Test
    public void ballGoneTooLongInsideWindowDropsBelowN() {
        Persistence p = persist(3, 5, 20);
        for (int i = 0; i < 3; i++) p.update(frame(at(200, 200, 10)));
        p.update(Collections.<Target>emptyList());
        p.update(Collections.<Target>emptyList());
        // window now: hit hit hit miss miss -> on return the oldest hit drops: hit hit miss miss hit = 3
        assertEquals(1, p.update(frame(at(200, 200, 10))).size());
        p.update(Collections.<Target>emptyList());
        p.update(Collections.<Target>emptyList());
        p.update(Collections.<Target>emptyList());
        // window: miss hit miss miss miss -> back: hit miss miss miss hit = 2 < 3
        assertTrue(p.update(frame(at(200, 200, 10))).isEmpty());
    }

    @Test
    public void twoBallsTrackedSeparately() {
        Persistence p = persist(2, 3, 20);
        p.update(frame(at(100, 200, 10), at(400, 200, 12)));
        List<Target> out = p.update(frame(at(102, 200, 10), at(398, 200, 12)));
        assertEquals(2, out.size());
    }

    @Test
    public void changingSettingsClearsHistory() {
        Persistence p = persist(2, 3, 20);
        p.update(frame(at(100, 100, 10)));
        assertEquals(1, p.update(frame(at(100, 100, 10))).size());
        p.configure(2, 3, 20);   // same: history kept
        assertEquals(1, p.update(frame(at(100, 100, 10))).size());
        p.configure(2, 4, 20);   // changed: history cleared
        assertTrue(p.update(frame(at(100, 100, 10))).isEmpty());
    }

    // ── filter chain and reject counts ──

    @Test
    public void filterCountsEachRejectOnce() {
        Target ok = new Target(320, 200, 20, 1000, 0.9, 640);
        Target tiny = new Target(10, 10, 2, 10, 0.9, 640);          // area
        Target flat = new Target(100, 200, 20, 1000, 0.3, 640);     // circularity
        Target wrongSize = new Target(500, 200, 40, 5000, 0.9, 640); // size by row (expected 20)
        Target badR = new Target(1, 1, NAN, 1000, 0.9, 640);
        SizeByRow m = new SizeByRow(0, 0.1);
        Selection s = FloorVision.filter(Arrays.asList(ok, tiny, flat, wrongSize, badR, null),
                120, 30000, 0.6, m, 0.2, null);
        assertEquals(5, s.rawCount);
        assertEquals(1, s.badRadius);
        assertEquals(1, s.areaRejects);
        assertEquals(1, s.circularityRejects);
        assertEquals(1, s.sizeRejects);
        assertEquals(0, s.persistenceRejects);
        assertEquals(1, s.filteredCount());
        assertSame(ok, s.kept.get(0));
        assertSame("bestShape is before the size filter", wrongSize, s.bestShape);
    }

    @Test
    public void filterWithUnsetSizeModelAndPersistenceCounts() {
        Target a = new Target(100, 200, 20, 1000, 0.9, 640);
        Target b = new Target(400, 200, 30, 2000, 0.9, 640);
        Persistence p = persist(2, 3, 20);
        Selection s1 = FloorVision.filter(Arrays.asList(a, b), 120, 30000, 0.6, SizeByRow.UNSET, 0.2, p);
        assertEquals(0, s1.sizeRejects);
        assertEquals(2, s1.persistenceRejects);
        assertEquals(0, s1.filteredCount());
        Selection s2 = FloorVision.filter(Arrays.asList(a, b), 120, 30000, 0.6, null, NAN, p);
        assertEquals(2, s2.filteredCount());
        assertSame("largest radius first", b, s2.kept.get(0));
    }

    @Test
    public void filterEmptyAndNull() {
        Selection s = FloorVision.filter(null, 120, 30000, 0.6, null, NAN, null);
        assertEquals(0, s.rawCount);
        assertEquals(0, s.filteredCount());
        assertNull(s.bestShape);
        assertEquals(0, Selection.EMPTY.filteredCount());
    }
}
