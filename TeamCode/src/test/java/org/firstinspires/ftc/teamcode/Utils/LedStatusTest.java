package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.LedStatus;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.LedStatus.Inputs;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.LedStatus.Look;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.LedStatus.Pattern;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.LedStatus.Selector;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.LedStatus.State;
import org.firstinspires.ftc.teamcode.Utils.ShooterLogic.FlywheelController;
import org.firstinspires.ftc.teamcode.Utils.TurretLogic.TurretControl.GuardStatus;
import org.junit.Test;

import java.util.EnumSet;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/** LedStatus: priorities, fault mapping, anti-flicker, rate limit, no-change. Times are test inputs. */
public class LedStatusTest {

    private static Inputs in() {
        return new Inputs();
    }

    // ── priorities ──

    @Test
    public void idleIsAllianceColourSteady() {
        Inputs i = in();
        assertEquals(Look.ALLIANCE_BLUE, LedStatus.desired(i).look);
        assertEquals(Pattern.STEADY, LedStatus.desired(i).pattern);
        i.alliance = Aliance.RED;
        assertEquals(Look.ALLIANCE_RED, LedStatus.desired(i).look);
        assertEquals(1.0, LedStatus.desired(i).fill, 0);
    }

    @Test
    public void notConfiguredBlinksAllianceColourOnlyWhenIdle() {
        Inputs i = in();
        i.hardwareNotConfigured = true;
        State s = LedStatus.desired(i);
        assertEquals(Look.ALLIANCE_BLUE, s.look);
        assertEquals(Pattern.SLOW_BLINK, s.pattern);
        i.ballCount = 2;
        assertEquals("game state beats not-configured", Look.INTAKE, LedStatus.desired(i).look);
    }

    @Test
    public void intakeFillIsCountOverFour() {
        for (int n = 1; n <= 3; n++) {
            Inputs i = in();
            i.ballCount = n;
            State s = LedStatus.desired(i);
            assertEquals(Look.INTAKE, s.look);
            assertEquals(n / 4.0, s.fill, 1e-12);
            assertEquals(6 * n, s.litCount(24));
        }
    }

    @Test
    public void fullBeatsIntake() {
        Inputs i = in();
        i.ballCount = 4;
        assertEquals(Look.FULL, LedStatus.desired(i).look);
        i.ballCount = 9; // clamped
        assertEquals(Look.FULL, LedStatus.desired(i).look);
        i.ballCount = -3;
        assertEquals(Look.ALLIANCE_BLUE, LedStatus.desired(i).look);
    }

    @Test
    public void shootBeatsFull() {
        Inputs i = in();
        i.ballCount = 4;
        i.mode = RobotMode.SHOOT;
        assertEquals(Look.SHOOT, LedStatus.desired(i).look);
    }

    @Test
    public void readyBeatsShoot() {
        Inputs i = in();
        i.mode = RobotMode.SHOOT;
        i.shooterReady = true;
        assertEquals(Look.READY, LedStatus.desired(i).look);
    }

    @Test
    public void overrideBeatsReady() {
        Inputs i = in();
        i.mode = RobotMode.SHOOT;
        i.shooterReady = true;
        i.fireOverride = true;
        assertEquals(Look.OVERRIDE, LedStatus.desired(i).look);
    }

    @Test
    public void faultBeatsEverythingAndBlinks() {
        Inputs i = in();
        i.mode = RobotMode.SHOOT;
        i.shooterReady = true;
        i.fireOverride = true;
        i.ballCount = 4;
        i.hardwareNotConfigured = true;
        i.fault = true;
        State s = LedStatus.desired(i);
        assertEquals(Look.FAULT, s.look);
        assertEquals(Pattern.SLOW_BLINK, s.pattern);
    }

    @Test
    public void nullInputsIsOff() {
        assertEquals(LedStatus.OFF, LedStatus.desired(null));
        assertEquals(0, LedStatus.OFF.litCount(24));
    }

    // ── fault mapping ──

    @Test
    public void faultMapping() {
        assertFalse(LedStatus.isFault(null, null));
        assertFalse(LedStatus.isFault(GuardStatus.OK, FlywheelController.Status.READY));
        assertFalse("unset thresholds are not a trip", LedStatus.isFault(GuardStatus.THRESHOLDS_UNSET, null));
        for (GuardStatus g : EnumSet.of(GuardStatus.RUNAWAY_OPPOSITE_MOTION, GuardStatus.RUNAWAY_ERROR_GROWING,
                GuardStatus.STALE_NO_MOTION, GuardStatus.STALE_ENCODER_INVALID)) {
            assertTrue(g.toString(), LedStatus.isFault(g, null));
        }
        for (FlywheelController.Status f : FlywheelController.Status.values()) {
            boolean expected = f == FlywheelController.Status.OVERSPEED || f == FlywheelController.Status.ENCODER_MISMATCH
                    || f == FlywheelController.Status.ENCODER_DEAD;
            assertEquals(f.toString(), expected, LedStatus.isFault(null, f));
        }
    }

    // ── match-rule limits ──

    @Test
    public void blinkAndChangeRatesAreSlow() {
        assertTrue("slow blink <= 2 Hz", LedStatus.SLOW_BLINK_HZ > 0 && LedStatus.SLOW_BLINK_HZ <= 2.0);
        // Fastest on/off pattern the rate limit allows: 1 / (2 * MIN_UPDATE_SEC) Hz. Must be < 5 Hz (R202.J).
        assertTrue(1.0 / (2.0 * LedStatus.MIN_UPDATE_SEC) <= 2.0);
    }

    // ── selector: no change, anti-flicker, rate limit ──

    @Test
    public void firstUpdateShowsAtOnce() {
        Selector sel = new Selector();
        Inputs i = in();
        i.ballCount = 2;
        assertEquals(Look.INTAKE, sel.update(i, 0.0).look);
    }

    @Test
    public void noChangeReturnsSameInstance() {
        Selector sel = new Selector();
        Inputs i = in();
        State a = sel.update(i, 0.0);
        for (double t = 0.02; t < 5; t += 0.02) assertSame(a, sel.update(i, t));
    }

    @Test
    public void stableChangeIsShownAfterStableTime() {
        Selector sel = new Selector();
        Inputs i = in();
        sel.update(i, 0.0);
        i.ballCount = 1;
        assertEquals(Look.ALLIANCE_BLUE, sel.update(i, 1.00).look);
        assertEquals(Look.ALLIANCE_BLUE, sel.update(i, 1.10).look);
        // + 1 ms: 1.00 + 0.15 - 1.00 is slightly below 0.15 in floating point
        assertEquals(Look.INTAKE, sel.update(i, 1.00 + LedStatus.STABLE_SEC + 0.001).look);
    }

    @Test
    public void flickeringInputNeverChangesOutput() {
        // shooterReady toggling every loop (20 ms) must not flash READY/SHOOT.
        Selector sel = new Selector();
        Inputs i = in();
        i.mode = RobotMode.SHOOT;
        State first = sel.update(i, 0.0);
        for (int k = 1; k < 500; k++) {
            i.shooterReady = (k % 2 == 0);
            assertSame("loop " + k, first, sel.update(i, k * 0.02));
        }
    }

    @Test
    public void changesAreRateLimited() {
        // Each new state stays stable long enough, but changes come every 0.16 s: outputs are >= MIN_UPDATE_SEC apart.
        Selector sel = new Selector();
        State a = new State(Look.SHOOT, 1, Pattern.STEADY, "a");
        State b = new State(Look.READY, 1, Pattern.STEADY, "b");
        State prev = sel.update(a, 0.0);
        double lastChange = 0.0;
        int changes = 0;
        for (int k = 1; k <= 2000; k++) {
            double t = k * 0.01;
            State want = ((int) (t / 0.16)) % 2 == 0 ? a : b;
            State out = sel.update(want, t);
            if (out != prev) {
                assertTrue("changes at least MIN_UPDATE_SEC apart", t - lastChange >= LedStatus.MIN_UPDATE_SEC - 1e-9);
                lastChange = t;
                prev = out;
                changes++;
            }
        }
        assertTrue(changes > 0);
    }

    @Test
    public void faultSkipsStableTimeButRespectsRateLimit() {
        Selector sel = new Selector();
        Inputs i = in();
        sel.update(i, 0.0);
        i.fault = true;
        assertEquals("rate limit still applies", Look.ALLIANCE_BLUE, sel.update(i, 0.10).look);
        assertEquals("no stable wait for a fault", Look.FAULT, sel.update(i, LedStatus.MIN_UPDATE_SEC).look);
    }

    @Test
    public void nanTimeKeepsOutput() {
        Selector sel = new Selector();
        Inputs i = in();
        State a = sel.update(i, 0.0);
        i.fault = true;
        assertSame(a, sel.update(i, Double.NaN));
    }

    @Test
    public void reasonDoesNotAffectEquality() {
        State a = new State(Look.SHOOT, 1, Pattern.STEADY, "x");
        State b = new State(Look.SHOOT, 1, Pattern.STEADY, "y");
        assertEquals(a, b);
        assertEquals(a.hashCode(), b.hashCode());
        assertNotEquals(a, new State(Look.SHOOT, 1, Pattern.SLOW_BLINK, "x"));
        assertNotEquals(a, new State(Look.SHOOT, 0.5, Pattern.STEADY, "x"));
    }

    @Test
    public void fillIsClamped() {
        assertEquals(1.0, new State(Look.INTAKE, 7, Pattern.STEADY, "").fill, 0);
        assertEquals(0.0, new State(Look.INTAKE, -1, Pattern.STEADY, "").fill, 0);
        assertEquals(0.0, new State(Look.INTAKE, Double.NaN, Pattern.STEADY, "").fill, 0);
        assertEquals(0, new State(Look.INTAKE, 1, Pattern.STEADY, "").litCount(0));
    }

    // ── examples (for the tuning OpMode) ──

    @Test
    public void examplesCoverEveryLookAndAreDistinct() {
        List<State> ex = LedStatus.examples();
        Set<Look> looks = EnumSet.noneOf(Look.class);
        Set<State> unique = new HashSet<>(ex);
        for (State s : ex) looks.add(s.look);
        assertEquals(EnumSet.allOf(Look.class), looks);
        assertEquals("no duplicate states", ex.size(), unique.size());
        assertEquals(13, ex.size());
    }
}
