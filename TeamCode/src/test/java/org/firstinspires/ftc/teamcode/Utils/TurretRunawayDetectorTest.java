package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.RunawayDetector;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.RunawayDetector.Reason;
import org.junit.Test;

// Thresholds below are arbitrary TEST values, not measured robot values.
public class TurretRunawayDetectorTest {

    private static final double EPS = 1e-9;
    private static final double NAN = Double.NaN;
    private static final double OPP = 3.0;
    private static final double GROW = 4.0;

    @Test
    public void thresholdsValid() {
        assertTrue(RunawayDetector.thresholdsValid(3, 4));
        assertFalse(RunawayDetector.thresholdsValid(NAN, 4));
        assertFalse(RunawayDetector.thresholdsValid(3, NAN));
        assertFalse(RunawayDetector.thresholdsValid(0, 4));
    }

    @Test
    public void movingWithThePowerNeverTrips() {
        RunawayDetector d = new RunawayDetector();
        for (int i = 0; i < 50; i++) assertFalse(d.update(i, NAN, 0.2, OPP, GROW));
        for (int i = 50; i > 0; i--) assertFalse(d.update(i, NAN, -0.2, OPP, GROW));
    }

    @Test
    public void oppositeMotionTripsAndLatches() {
        RunawayDetector d = new RunawayDetector();
        d.update(0, NAN, 0.2, OPP, GROW);
        assertFalse(d.update(-1, NAN, 0.2, OPP, GROW));
        assertFalse(d.update(-3, NAN, 0.2, OPP, GROW));   // 3 = not > 3
        assertTrue(d.update(-3.5, NAN, 0.2, OPP, GROW));
        assertEquals(Reason.OPPOSITE_MOTION, d.getReason());
        assertTrue(d.update(10, NAN, 0.0, OPP, GROW));    // latched
        d.reset();
        assertFalse(d.isTripped());
        assertEquals(Reason.NONE, d.getReason());
    }

    @Test
    public void oppositeIsNetMotion() {
        RunawayDetector d = new RunawayDetector();
        d.update(0, NAN, 0.2, OPP, GROW);
        d.update(-2, NAN, 0.2, OPP, GROW);
        d.update(0, NAN, 0.2, OPP, GROW);                // came back: net 0
        assertEquals(0.0, d.getOppositeDeg(), EPS);
        assertFalse(d.update(-2.5, NAN, 0.2, OPP, GROW));
    }

    @Test
    public void zeroPowerOrSignChangeRestartsCount() {
        RunawayDetector d = new RunawayDetector();
        d.update(0, NAN, 0.2, OPP, GROW);
        d.update(-2.5, NAN, 0.2, OPP, GROW);
        d.update(-5, NAN, 0.0, OPP, GROW);               // no power: no count
        assertEquals(0.0, d.getOppositeDeg(), EPS);
        assertFalse(d.update(-7, NAN, 0.2, OPP, GROW));  // fresh count: 2
        d.update(-7, NAN, -0.2, OPP, GROW);              // sign change: restart
        assertEquals(0.0, d.getOppositeDeg(), EPS);
    }

    @Test
    public void errorGrowingWhilePushingTowardTargetTrips() {
        RunawayDetector d = new RunawayDetector();
        // Target 50, power + (toward target), but the angle goes the wrong way slowly
        // (OPP huge so only the error check can trip).
        d.update(0, 50, 0.2, 1000, GROW);
        d.update(-2, 50, 0.2, 1000, GROW);
        assertFalse(d.update(-4, 50, 0.2, 1000, GROW));   // grew 4 = not > 4
        assertTrue(d.update(-4.5, 50, 0.2, 1000, GROW));
        assertEquals(Reason.ERROR_GROWING, d.getReason());
    }

    @Test
    public void errorShrinkingDoesNotTrip() {
        RunawayDetector d = new RunawayDetector();
        for (int i = 0; i <= 50; i++) assertFalse(d.update(i, 50, 0.2, OPP, GROW));
    }

    @Test
    public void newTargetRestartsErrorTracking() {
        RunawayDetector d = new RunawayDetector();
        d.update(40, 50, 0.2, 1000, GROW);               // |err| 10, min 10
        // Target jumps to 100: |err| jumps to 60, must NOT count as growth.
        assertFalse(d.update(40, 100, 0.2, 1000, GROW));
        assertFalse(d.update(41, 100, 0.2, 1000, GROW));
    }

    @Test
    public void powerAwayFromTargetIsNotErrorGrowth() {
        RunawayDetector d = new RunawayDetector();
        // Error positive, power negative (braking): error check doesn't track.
        d.update(0, 50, -0.2, 1000, GROW);
        assertFalse(d.update(-10, 50, -0.2, 1000, GROW));
    }

    @Test
    public void nanAngleClearsWithoutTripping() {
        RunawayDetector d = new RunawayDetector();
        d.update(0, NAN, 0.2, OPP, GROW);
        d.update(-2.5, NAN, 0.2, OPP, GROW);
        assertFalse(d.update(NAN, NAN, 0.2, OPP, GROW));
        assertEquals(0.0, d.getOppositeDeg(), EPS);
        assertFalse(d.update(-5, NAN, 0.2, OPP, GROW));  // no previous angle: no jump counted
    }

    @Test
    public void nanThresholdsNeverTrip() {
        RunawayDetector d = new RunawayDetector();
        d.update(0, 50, 0.2, NAN, NAN);
        assertFalse(d.update(-100, 50, 0.2, NAN, NAN));
    }
}
