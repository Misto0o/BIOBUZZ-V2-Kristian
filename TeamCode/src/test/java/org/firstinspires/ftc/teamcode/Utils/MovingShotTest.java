package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.DriveLogic.MovingShot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Utils.DriveLogic.MovingShot.Config;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.MovingShot.Inputs;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.MovingShot.Result;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.MovingShot.Status;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.MovingShot.TurretFeasibility;
import org.firstinspires.ftc.teamcode.Utils.DriveLogic.MovingShot.VelocityEstimator;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.HiveTargets;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretAim;
import org.junit.Test;

// All numbers (poses, speeds, travel times, latency, limits) are arbitrary TEST values, not robot values.
public class MovingShotTest {

    private static final double NaN = Double.NaN;
    private static final double EPS = 1e-9;

    /** Enabled, zero latency, generous speed limit. */
    private static Config cfg() {
        Config c = new Config();
        c.enabled = true;
        c.latencySec = 0.0;
        c.maxSpeedInPerSec = 100;
        return c;
    }

    /** Robot at the origin facing +x, pivot on the tracking point, target 100 in straight ahead, stopped. */
    private static Inputs in() {
        Inputs i = new Inputs();
        i.robotX = 0;
        i.robotY = 0;
        i.headingDeg = 0;
        i.velXInPerSec = 0;
        i.velYInPerSec = 0;
        i.omegaDps = 0;
        i.pivotForwardIn = 0;
        i.pivotLeftIn = 0;
        i.targetX = 100;
        i.targetY = 0;
        return i;
    }

    private static DistanceTable constant(double seconds) {
        DistanceTable t = new DistanceTable();
        t.addPoint(0, seconds);
        return t;
    }

    /** Travel time rising with distance: 0.4 s at 50 in, 1.0 s at 150 in. */
    private static DistanceTable rising() {
        DistanceTable t = new DistanceTable();
        t.addPoint(50, 0.4);
        t.addPoint(150, 1.0);
        return t;
    }

    private static void assertStatic(Result r, Inputs i, Status expected) {
        assertEquals(r.toString(), expected, r.status);
        assertFalse(r.usingLead());
        assertEquals(i.targetX, r.aimX, 0.0);
        assertEquals(i.targetY, r.aimY, 0.0);
        double d = TurretAim.distanceToTargetIn(i.robotX, i.robotY, i.headingDeg,
                i.pivotForwardIn, i.pivotLeftIn, i.targetX, i.targetY);
        assertEquals(d, r.effectiveDistanceIn, 0.0);
        assertEquals(d, r.staticDistanceIn, 0.0);
        assertEquals(TurretAim.aimAngleDeg(i.robotX, i.robotY, i.headingDeg,
                i.pivotForwardIn, i.pivotLeftIn, i.targetX, i.targetY), r.aimAngleDeg, 0.0);
        assertTrue(Double.isNaN(r.travelTimeSec));
    }

    // ── Zero velocity ──

    @Test
    public void zeroVelocityEqualsStaticExactly() {
        Inputs i = in();
        i.robotX = 31.7;
        i.robotY = 12.3;
        i.headingDeg = 137.5;
        i.pivotForwardIn = 3.25;
        i.pivotLeftIn = -1.5;
        i.targetX = 120.4;
        i.targetY = 133.1;
        Config c = cfg();
        c.latencySec = 0.2;
        Result r = MovingShot.compute(i, c, rising());
        assertEquals(Status.OK, r.status);
        // Exactly equal (delta 0.0), not just close.
        assertEquals(i.targetX, r.aimX, 0.0);
        assertEquals(i.targetY, r.aimY, 0.0);
        assertEquals(TurretAim.distanceToTargetIn(i.robotX, i.robotY, i.headingDeg,
                i.pivotForwardIn, i.pivotLeftIn, i.targetX, i.targetY), r.effectiveDistanceIn, 0.0);
        assertEquals(r.staticDistanceIn, r.effectiveDistanceIn, 0.0);
        assertEquals(TurretAim.aimAngleDeg(i.robotX, i.robotY, i.headingDeg,
                i.pivotForwardIn, i.pivotLeftIn, i.targetX, i.targetY), r.aimAngleDeg, 0.0);
        assertEquals(0.0, r.residualIn, 0.0);
        assertEquals(0.0, r.requiredTurretRateDps, 0.0);
    }

    // ── Translation ──

    @Test
    public void perpendicularMotionShiftsAimOppositeToMotionByVTimesT() {
        Inputs i = in();
        i.velYInPerSec = 20; // moving left (+y), target straight ahead
        Result r = MovingShot.compute(i, cfg(), constant(0.5));
        assertEquals(Status.OK, r.status);
        assertTrue(r.usingLead());
        assertEquals(100, r.aimX, EPS);
        assertEquals(-10, r.aimY, EPS);            // -v * T = -20 * 0.5
        assertEquals(0.5, r.travelTimeSec, 0.0);
        assertEquals(Math.hypot(100, 10), r.effectiveDistanceIn, EPS);
        assertEquals(100, r.staticDistanceIn, EPS);
        assertTrue("aim is to the right of the target", r.aimAngleDeg < 0);
    }

    @Test
    public void drivingTowardTheTargetShortensTheEffectiveDistance() {
        Inputs i = in();
        i.velXInPerSec = 30;
        Result r = MovingShot.compute(i, cfg(), constant(0.5));
        assertEquals(85, r.aimX, EPS);
        assertEquals(85, r.effectiveDistanceIn, EPS);
        assertEquals(0, r.aimAngleDeg, EPS);
    }

    @Test
    public void latencyPredictsThePoseForward() {
        Inputs i = in();
        i.velYInPerSec = 20;
        Config c = cfg();
        c.latencySec = 0.25; // pose 5 in further left when the ball leaves
        Result r = MovingShot.compute(i, c, constant(0.5));
        assertEquals(-10, r.aimY, EPS);                               // aim point: still target - v*T
        assertEquals(Math.hypot(100, 15), r.effectiveDistanceIn, EPS); // from the predicted pivot (0, 5)
        assertEquals(Math.toDegrees(Math.atan2(-15, 100)), r.aimAngleDeg, EPS);
    }

    // ── Travel time and iteration ──

    @Test
    public void travelTimeIsContinuousAcrossDistance() {
        // No near / far step: walking the robot back 0.01 in at a time never jumps the aim point.
        Config c = cfg();
        DistanceTable t = rising();
        double lastAimY = NaN, lastT = NaN;
        for (double x = 80; x >= -80; x -= 0.01) {
            Inputs i = in();
            i.robotX = x;
            i.velYInPerSec = 20;
            Result r = MovingShot.compute(i, c, t);
            assertEquals(Status.OK, r.status);
            if (!Double.isNaN(lastAimY)) {
                assertTrue("aim jumped at x=" + x, Math.abs(r.aimY - lastAimY) < 0.01);
                assertTrue("travel time jumped at x=" + x, Math.abs(r.travelTimeSec - lastT) < 0.001);
            }
            lastAimY = r.aimY;
            lastT = r.travelTimeSec;
        }
    }

    @Test
    public void usesTheVirtualTargetsDistanceNotTheRealOne() {
        // Driving away from the target at 40 in/s: the virtual target is further than the real one,
        // so the travel time must be longer than the table value at the real distance.
        Inputs i = in();
        i.velXInPerSec = -40;
        Config c = cfg();
        DistanceTable t = rising();
        Result r = MovingShot.compute(i, c, t);
        assertEquals(Status.OK, r.status);
        assertTrue(r.travelTimeSec > t.get(100) + 0.1);
        // Self-consistent: T is the table value at the distance to the aim point it produced.
        assertEquals(t.get(r.effectiveDistanceIn), r.travelTimeSec, 1e-3);
        assertEquals(100 + 40 * r.travelTimeSec, r.aimX, EPS);
    }

    @Test
    public void iterationConverges() {
        Inputs i = in();
        i.velXInPerSec = -40;
        i.velYInPerSec = 30;
        Result r = MovingShot.compute(i, cfg(), rising());
        assertEquals(Status.OK, r.status);
        // Each pass shrinks the correction by at most slope x speed = 0.006 s/in x 50 in/s = 0.3.
        // The first pass moves the aim about 35 in (50 in/s x 0.7 s), so the 5th moves < 35 x 0.3^4.
        assertTrue("residual " + r.residualIn, r.residualIn < 35 * Math.pow(0.3, 4));
        // Fixed point check: one more pass from the returned aim point moves it by < 0.3 x residual.
        double d = Math.hypot(r.aimX, r.aimY);
        double t = rising().get(d);
        double next = Math.hypot(100 + 40 * t - r.aimX, -30 * t - r.aimY);
        assertTrue("next pass " + next, next <= 0.3 * r.residualIn + 1e-9);
        // At a gentler speed the same 5 passes are far tighter.
        Inputs slow = in();
        slow.velXInPerSec = -8;
        slow.velYInPerSec = 6;
        assertTrue(MovingShot.compute(slow, cfg(), rising()).residualIn < 1e-3);
    }

    // ── Rotation and pivot offset ──

    @Test
    public void rotationMovesAnOffsetPivot() {
        // Not translating, turning CCW at 90 deg/s, pivot 10 in forward: the pivot moves toward +y
        // at omega * r = (pi/2) * 10 in/s, so the aim shifts toward -y by that times T.
        Inputs i = in();
        i.omegaDps = 90;
        i.pivotForwardIn = 10;
        Result r = MovingShot.compute(i, cfg(), constant(0.5));
        assertEquals(Status.OK, r.status);
        assertEquals(100, r.aimX, EPS);
        assertEquals(-(Math.PI / 2) * 10 * 0.5, r.aimY, EPS);
    }

    @Test
    public void rotationWithPivotOnTheTrackingPointDoesNotShiftTheAim() {
        Inputs i = in();
        i.omegaDps = 90;
        Result r = MovingShot.compute(i, cfg(), constant(0.5));
        assertEquals(100, r.aimX, 0.0);
        assertEquals(0, r.aimY, 0.0);
        // But the turret must counter-rotate at the robot's turn rate.
        assertEquals(-90, r.requiredTurretRateDps, EPS);
    }

    @Test
    public void pivotVelocityIsVPlusOmegaCrossR() {
        // Heading 90: forward offset points to +y. CCW omega x r = omega * (-r.y, r.x) = (-omega*10, 0).
        double[] pv = MovingShot.pivotVelocity(3, 4, 90, 90, 10, 0);
        assertEquals(3 - (Math.PI / 2) * 10, pv[0], EPS);
        assertEquals(4, pv[1], EPS);
        double[] p = MovingShot.pivotPoint(1, 2, 90, 10, 0);
        assertEquals(1, p[0], EPS);
        assertEquals(12, p[1], EPS);
    }

    @Test
    public void latencyAlsoPredictsTheHeading() {
        Inputs i = in();
        i.omegaDps = 40;
        Config c = cfg();
        c.latencySec = 0.5; // heading 20 deg further CCW when the ball leaves
        Result r = MovingShot.compute(i, c, constant(0.5));
        assertEquals(-20, r.aimAngleDeg, EPS);
    }

    // ── Heading wrap ──

    @Test
    public void headingWrapGivesTheSameAim() {
        Inputs a = in();
        a.headingDeg = 179;
        a.velYInPerSec = 20;
        a.omegaDps = 30;
        a.pivotForwardIn = 4;
        Inputs b = in();
        b.headingDeg = -181; // same direction
        b.velYInPerSec = 20;
        b.omegaDps = 30;
        b.pivotForwardIn = 4;
        Config c = cfg();
        c.latencySec = 0.1; // predicted heading crosses +/-180
        Result ra = MovingShot.compute(a, c, rising());
        Result rb = MovingShot.compute(b, c, rising());
        assertEquals(Status.OK, ra.status);
        assertEquals(ra.aimX, rb.aimX, 1e-6);
        assertEquals(ra.aimY, rb.aimY, 1e-6);
        assertEquals(ra.effectiveDistanceIn, rb.effectiveDistanceIn, 1e-6);
        assertEquals(ra.aimAngleDeg, rb.aimAngleDeg, 1e-6);
        assertTrue(ra.aimAngleDeg > -180 && ra.aimAngleDeg <= 180);
    }

    // ── Fallback statuses ──

    @Test
    public void disabledIsStatic() {
        Inputs i = in();
        i.velYInPerSec = 20;
        Config c = cfg();
        c.enabled = false;
        assertStatic(MovingShot.compute(i, c, constant(0.5)), i, Status.DISABLED);
    }

    @Test
    public void defaultAndProductionConfigsAreOff() {
        Inputs i = in();
        i.velYInPerSec = 20;
        assertStatic(MovingShot.compute(i, new Config(), constant(0.5)), i, Status.DISABLED);
        assertStatic(MovingShot.compute(i, MovingShot.V2Config.create(), constant(0.5)), i, Status.DISABLED);
        assertFalse(MovingShot.V2Config.ENABLED);
        DistanceTable t = new DistanceTable();
        MovingShot.V2Config.loadTravelTime(t);
        assertTrue("production travel-time table must stay empty until measured", t.isEmpty());
    }

    @Test
    public void enabledButProductionPlaceholdersStillStatic() {
        Inputs i = in();
        i.velYInPerSec = 20;
        Config c = MovingShot.V2Config.create();
        c.enabled = true; // someone flips the switch before measuring anything
        assertStatic(MovingShot.compute(i, c, constant(0.5)), i, Status.CONFIG_UNSET);
    }

    @Test
    public void unsetLatencyOrMaxSpeedIsStatic() {
        Inputs i = in();
        i.velYInPerSec = 20;
        Config c = cfg();
        c.latencySec = NaN;
        assertStatic(MovingShot.compute(i, c, constant(0.5)), i, Status.CONFIG_UNSET);
        c = cfg();
        c.maxSpeedInPerSec = NaN;
        assertStatic(MovingShot.compute(i, c, constant(0.5)), i, Status.CONFIG_UNSET);
        c = cfg();
        c.latencySec = -0.1;
        assertStatic(MovingShot.compute(i, c, constant(0.5)), i, Status.CONFIG_UNSET);
        c = cfg();
        c.latencySec = Double.POSITIVE_INFINITY;
        assertStatic(MovingShot.compute(i, c, constant(0.5)), i, Status.CONFIG_UNSET);
    }

    @Test
    public void nanVelocityIsStatic() {
        for (int k = 0; k < 3; k++) {
            Inputs i = in();
            i.velYInPerSec = 20;
            if (k == 0) i.velXInPerSec = NaN;
            if (k == 1) i.velYInPerSec = Double.NEGATIVE_INFINITY;
            if (k == 2) i.omegaDps = NaN;
            Result r = MovingShot.compute(i, cfg(), constant(0.5));
            assertStatic(r, i, Status.NO_VELOCITY);
            assertTrue(Double.isNaN(r.requiredTurretRateDps));
        }
    }

    @Test
    public void tooFastIsStatic() {
        Inputs i = in();
        i.velXInPerSec = 30;
        i.velYInPerSec = 40; // speed 50
        Config c = cfg();
        c.maxSpeedInPerSec = 49.9;
        assertStatic(MovingShot.compute(i, c, constant(0.5)), i, Status.TOO_FAST);
        c.maxSpeedInPerSec = 50; // at the limit is allowed
        assertEquals(Status.OK, MovingShot.compute(i, c, constant(0.5)).status);
    }

    @Test
    public void emptyOrNullTableIsStatic() {
        Inputs i = in();
        i.velYInPerSec = 20;
        assertStatic(MovingShot.compute(i, cfg(), new DistanceTable()), i, Status.TABLE_EMPTY);
        assertStatic(MovingShot.compute(i, cfg(), null), i, Status.TABLE_EMPTY);
    }

    @Test
    public void negativeTravelTimeIsStatic() {
        Inputs i = in();
        i.velYInPerSec = 20;
        assertStatic(MovingShot.compute(i, cfg(), constant(-0.5)), i, Status.BAD_TRAVEL_TIME);
    }

    @Test
    public void nanPosePivotOrTargetGivesNoAimAtAll() {
        for (int k = 0; k < 7; k++) {
            Inputs i = in();
            if (k == 0) i.robotX = NaN;
            if (k == 1) i.robotY = NaN;
            if (k == 2) i.headingDeg = NaN;
            if (k == 3) i.pivotForwardIn = NaN;
            if (k == 4) i.pivotLeftIn = NaN;
            if (k == 5) i.targetX = NaN;
            if (k == 6) i.targetY = Double.POSITIVE_INFINITY;
            Result r = MovingShot.compute(i, cfg(), constant(0.5));
            assertEquals(Status.NO_STATIC_AIM, r.status);
            assertTrue(Double.isNaN(r.aimX));
            assertTrue(Double.isNaN(r.aimY));
            assertTrue(Double.isNaN(r.effectiveDistanceIn));
            assertTrue(Double.isNaN(r.staticDistanceIn));
            assertTrue(Double.isNaN(r.aimAngleDeg));
        }
        // Default Inputs (everything NaN) never throws.
        assertEquals(Status.NO_STATIC_AIM, MovingShot.compute(new Inputs(), new Config(), null).status);
    }

    @Test
    public void targetComesFromTheUpCell() {
        HiveTargets hive = new HiveTargets(0, 1);
        Inputs i = in();
        i.setTarget(hive, Aliance.BLUE);
        assertTrue(Double.isNaN(i.targetX)); // unset CELL = no target, never (0, 0)
        assertEquals(Status.NO_STATIC_AIM, MovingShot.compute(i, cfg(), constant(0.5)).status);
        hive.setTarget(Aliance.BLUE, 0, 70, 20);
        hive.setTarget(Aliance.BLUE, 1, 10, 90);
        i.setTarget(hive, Aliance.BLUE);
        assertEquals(70, i.targetX, 0.0);
        assertEquals(20, i.targetY, 0.0);
        hive.toggle(Aliance.BLUE);
        i.setTarget(hive, Aliance.BLUE);
        assertEquals(10, i.targetX, 0.0);
        assertEquals(90, i.targetY, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullInputsThrow() {
        MovingShot.compute(null, cfg(), constant(0.5));
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullConfigThrows() {
        MovingShot.compute(in(), null, constant(0.5));
    }

    // ── Turret feasibility ──

    @Test
    public void requiredTurretRateForSidewaysMotion() {
        // Pivot at the origin moving +y at 20 in/s, aim point 100 in ahead: bearing falls at v/d rad/s.
        double rate = MovingShot.requiredTurretRateDps(0, 0, 0, 20, 0, 100, 0);
        assertEquals(-Math.toDegrees(20.0 / 100.0), rate, EPS);
        // Driving straight at the aim point needs no turret motion.
        assertEquals(0, MovingShot.requiredTurretRateDps(0, 0, 20, 0, 0, 100, 0), EPS);
        // Aim point on the pivot, or a NaN input: unknown.
        assertTrue(Double.isNaN(MovingShot.requiredTurretRateDps(0, 0, 0, 20, 0, 0, 0)));
        assertTrue(Double.isNaN(MovingShot.requiredTurretRateDps(0, 0, NaN, 20, 0, 100, 0)));
    }

    @Test
    public void feasibilityStatuses() {
        assertEquals(TurretFeasibility.RATE_UNSET, MovingShot.feasibility(10, NaN));
        assertEquals(TurretFeasibility.RATE_UNSET, MovingShot.feasibility(10, 0));
        assertEquals(TurretFeasibility.NO_DATA, MovingShot.feasibility(NaN, 50));
        assertEquals(TurretFeasibility.OK, MovingShot.feasibility(-50, 50));
        assertEquals(TurretFeasibility.TOO_FAST, MovingShot.feasibility(-50.1, 50));
    }

    @Test
    public void feasibilityIsReportedInTheResult() {
        Inputs i = in();
        i.velYInPerSec = 20; // needs about 11.3 deg/s
        Config c = cfg();
        assertEquals(TurretFeasibility.RATE_UNSET, MovingShot.compute(i, c, constant(0.5)).feasibility);
        c.maxTurretRateDps = 30;
        assertEquals(TurretFeasibility.OK, MovingShot.compute(i, c, constant(0.5)).feasibility);
        c.maxTurretRateDps = 5;
        Result r = MovingShot.compute(i, c, constant(0.5));
        assertEquals(TurretFeasibility.TOO_FAST, r.feasibility);
        assertEquals("a status only: the aim is still the virtual target", Status.OK, r.status);
        // Also reported for the static fallback, when the velocity is known.
        c.enabled = false;
        assertEquals(TurretFeasibility.TOO_FAST, MovingShot.compute(i, c, constant(0.5)).feasibility);
        i.velYInPerSec = NaN;
        assertEquals(TurretFeasibility.NO_DATA, MovingShot.compute(i, c, constant(0.5)).feasibility);
    }

    // ── VelocityEstimator ──

    @Test
    public void estimatorUnconfiguredGivesNaN() {
        VelocityEstimator e = new VelocityEstimator(NaN);
        assertFalse(e.isConfigured());
        e.update(0, 0, 0, 0);
        e.update(1, 1, 1, 0.02);
        assertTrue(Double.isNaN(e.getVelX()));
        assertTrue(Double.isNaN(e.getSpeed()));
        assertTrue(Double.isNaN(MovingShot.V2Config.VELOCITY_FILTER_TAU_SEC));
    }

    @Test
    public void estimatorFiniteDifference() {
        VelocityEstimator e = new VelocityEstimator(0); // no filtering
        e.update(0, 0, 0, 1.0);
        assertTrue("one sample is not a velocity", Double.isNaN(e.getVelX()));
        e.update(0.6, -0.8, 2, 1.02);
        assertEquals(30, e.getVelX(), 1e-6);
        assertEquals(-40, e.getVelY(), 1e-6);
        assertEquals(100, e.getOmegaDps(), 1e-6);
        assertEquals(50, e.getSpeed(), 1e-6);
    }

    @Test
    public void estimatorLowPassConvergesAndSmooths() {
        VelocityEstimator e = new VelocityEstimator(0.1);
        double t = 0, x = 0;
        e.update(x, 0, 0, t);
        for (int k = 0; k < 10; k++) { t += 0.02; e.update(x, 0, 0, t); }      // standing still
        assertEquals(0, e.getVelX(), 1e-9);
        t += 0.02; x += 0.4; e.update(x, 0, 0, t);                             // step to 20 in/s
        assertEquals(20 * (0.02 / 0.12), e.getVelX(), 1e-9);                   // first step: alpha = dt/(tau+dt)
        for (int k = 0; k < 200; k++) { t += 0.02; x += 0.4; e.update(x, 0, 0, t); }
        assertEquals(20, e.getVelX(), 1e-6);
    }

    @Test
    public void estimatorHeadingWrap() {
        VelocityEstimator e = new VelocityEstimator(0);
        e.update(0, 0, 179, 0);
        e.update(0, 0, -179, 0.02); // +2 degrees through the wrap, not -358
        assertEquals(100, e.getOmegaDps(), 1e-6);
    }

    @Test
    public void estimatorNaNSampleResetsAndNeverLeaks() {
        VelocityEstimator e = new VelocityEstimator(0);
        e.update(0, 0, 0, 0);
        e.update(1, 0, 0, 0.02);
        assertEquals(50, e.getVelX(), 1e-6);
        e.update(NaN, 0, 0, 0.04);
        assertTrue(Double.isNaN(e.getVelX()));
        e.update(5, 0, 0, 0.06);    // first good sample after the gap: still unknown
        assertTrue(Double.isNaN(e.getVelX()));
        e.update(5.2, 0, 0, 0.08);
        assertEquals(10, e.getVelX(), 1e-6);
    }

    @Test
    public void estimatorIgnoresZeroOrNegativeDt() {
        VelocityEstimator e = new VelocityEstimator(0);
        e.update(0, 0, 0, 1.0);
        e.update(1, 0, 0, 1.02);
        e.update(9, 0, 0, 1.02);   // same time: no division by zero, output unchanged
        e.update(9, 0, 0, 1.00);   // time went backwards
        assertEquals(50, e.getVelX(), 1e-6);
        assertFalse(Double.isInfinite(e.getVelX()));
    }

    @Test
    public void estimatorResetForgets() {
        VelocityEstimator e = new VelocityEstimator(0);
        e.update(0, 0, 0, 0);
        e.update(1, 0, 0, 0.02);
        e.reset();                  // e.g. Dpad Up corner reset: the pose jumps
        assertTrue(Double.isNaN(e.getVelX()));
        e.update(135.5, 9, 0, 0.04);
        assertTrue("the jump must not become a velocity", Double.isNaN(e.getVelX()));
    }

    @Test(expected = IllegalArgumentException.class)
    public void estimatorNegativeTauThrows() {
        new VelocityEstimator(-0.1);
    }

    @Test
    public void estimatorFeedsCompute() {
        VelocityEstimator e = new VelocityEstimator(0);
        e.update(0, 0, 0, 0);
        e.update(0, 0.4, 0, 0.02);  // 20 in/s toward +y
        Inputs i = in();
        i.velXInPerSec = e.getVelX();
        i.velYInPerSec = e.getVelY();
        i.omegaDps = e.getOmegaDps();
        Result r = MovingShot.compute(i, cfg(), constant(0.5));
        assertEquals(Status.OK, r.status);
        assertEquals(-10, r.aimY, 1e-6);
    }
}
