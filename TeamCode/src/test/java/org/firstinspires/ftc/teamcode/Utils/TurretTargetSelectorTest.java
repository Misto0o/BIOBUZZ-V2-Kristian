package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretTargetSelector.Result;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretTargetSelector.Status;
import org.junit.Before;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.HiveTargets;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretTargetSelector;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.TurretEncoderTracker;

// Coordinates, offsets and limits below are arbitrary TEST values, not robot or field values.
public class TurretTargetSelectorTest {

    private static final double EPS = 1e-9;
    private static final double NAN = Double.NaN;

    private HiveTargets hive;

    @Before
    public void setUp() {
        hive = new HiveTargets(0, 0);
        hive.setTarget(Aliance.BLUE, 0, 72, 100); // straight left of (72,72) at heading 0
        hive.setTarget(Aliance.BLUE, 1, 100, 72); // straight ahead of (72,72) at heading 0
    }

    /** SHOOT, robot (72,72) heading 0, BLUE, homed at 0 (or unhomed with NaN angle). */
    private Result shoot(double minDeg, double maxDeg, double fwd, double left, boolean homed) {
        return TurretTargetSelector.select(RobotMode.SHOOT, 72, 72, 0, Aliance.BLUE, hive,
                fwd, left, minDeg, maxDeg, homed ? 0 : NAN, homed);
    }

    private Result shoot() {
        return shoot(-180, 180, 0, 0, true);
    }

    // One test per status

    @Test
    public void ok() {
        Result r = shoot();
        assertEquals(Status.OK, r.status);
        assertEquals(90.0, r.targetDeg, EPS);
    }

    @Test
    public void notHomed() {
        Result r = shoot(-180, 180, 0, 0, false);
        assertEquals(Status.NOT_HOMED, r.status);
        assertTrue(Double.isNaN(r.targetDeg));
    }

    @Test
    public void notHomedWhenAngleNaNEvenIfFlagTrue() {
        Result r = TurretTargetSelector.select(RobotMode.SHOOT, 72, 72, 0, Aliance.BLUE, hive,
                0, 0, -180, 180, NAN, true);
        assertEquals(Status.NOT_HOMED, r.status);
        assertTrue(Double.isNaN(r.targetDeg));
    }

    @Test
    public void noTargetWhenUpCellUnset() {
        Result r = TurretTargetSelector.select(RobotMode.SHOOT, 72, 72, 0, Aliance.RED, hive,
                0, 0, -180, 180, 0, true);
        assertEquals(Status.NO_TARGET, r.status);
        assertTrue(Double.isNaN(r.targetDeg));
    }

    @Test
    public void noTargetWhenOnlyDownCellSet() {
        HiveTargets h = new HiveTargets(0, 0);
        h.setTarget(Aliance.BLUE, 1, 100, 72); // cell 0 is up, only cell 1 is set
        Result r = TurretTargetSelector.select(RobotMode.SHOOT, 72, 72, 0, Aliance.BLUE, h,
                0, 0, -180, 180, 0, true);
        assertEquals(Status.NO_TARGET, r.status);
        assertTrue(Double.isNaN(r.targetDeg));
    }

    @Test
    public void noTargetWhenPoseNotFinite() {
        Result r = TurretTargetSelector.select(RobotMode.SHOOT, NAN, 72, 0, Aliance.BLUE, hive,
                0, 0, -180, 180, 0, true);
        assertEquals(Status.NO_TARGET, r.status);
        assertTrue(Double.isNaN(r.targetDeg));
    }

    @Test
    public void limitsUnsetWhenNaN() {
        assertEquals(Status.LIMITS_UNSET, shoot(NAN, 180, 0, 0, true).status);
        assertEquals(Status.LIMITS_UNSET, shoot(-180, NAN, 0, 0, true).status);
        assertTrue(Double.isNaN(shoot(NAN, NAN, 0, 0, true).targetDeg));
    }

    @Test
    public void limitsUnsetWhenMinAboveMax() {
        Result r = shoot(90, -90, 0, 0, true);
        assertEquals(Status.LIMITS_UNSET, r.status);
        assertTrue(Double.isNaN(r.targetDeg));
    }

    @Test
    public void pivotUnset() {
        assertEquals(Status.PIVOT_UNSET, shoot(-180, 180, NAN, 0, true).status);
        Result r = shoot(-180, 180, 0, NAN, true);
        assertEquals(Status.PIVOT_UNSET, r.status);
        assertTrue(Double.isNaN(r.targetDeg));
    }

    @Test
    public void unreachableReturnsNearestLimit() {
        Result r = shoot(-45, 45, 0, 0, true); // wants 90
        assertEquals(Status.UNREACHABLE, r.status);
        assertEquals(45.0, r.targetDeg, EPS);
    }

    @Test
    public void parkedInIntake() {
        Result r = TurretTargetSelector.select(RobotMode.INTAKE, 72, 72, 0, Aliance.BLUE, hive,
                0, 0, -180, 180, 0, true);
        assertEquals(Status.PARKED, r.status);
        assertEquals(TurretEncoderTracker.HOME_ANGLE_DEG, r.targetDeg, 0.0);
    }

    @Test
    public void parkedInIntakeEvenWithEverythingUnset() {
        Result r = TurretTargetSelector.select(RobotMode.INTAKE, NAN, NAN, NAN, Aliance.RED,
                new HiveTargets(0, 0), NAN, NAN, NAN, NAN, NAN, false);
        assertEquals(Status.PARKED, r.status);
        assertEquals(TurretEncoderTracker.HOME_ANGLE_DEG, r.targetDeg, 0.0);
    }

    // Aiming details

    @Test
    public void toggleSwitchesTargetPoint() {
        hive.toggle(Aliance.BLUE); // cell 1 up: straight ahead
        Result r = shoot();
        assertEquals(Status.OK, r.status);
        assertEquals(0.0, r.targetDeg, EPS);
    }

    @Test
    public void headingIsSubtracted() {
        Result r = TurretTargetSelector.select(RobotMode.SHOOT, 72, 72, 90, Aliance.BLUE, hive,
                0, 0, -180, 180, 0, true);
        assertEquals(Status.OK, r.status);
        assertEquals(0.0, r.targetDeg, EPS); // target at field 90 deg, robot faces 90 deg
    }

    @Test
    public void pivotOffsetIsUsed() {
        HiveTargets h = new HiveTargets(0, 0);
        h.setTarget(Aliance.BLUE, 0, 82, 100);
        // Pivot 10 in forward of (72,72) at heading 0 -> pivot (82,72): target straight left.
        Result r = TurretTargetSelector.select(RobotMode.SHOOT, 72, 72, 0, Aliance.BLUE, h,
                10, 0, -180, 180, 0, true);
        assertEquals(Status.OK, r.status);
        assertEquals(90.0, r.targetDeg, EPS);
    }

    @Test
    public void okUsesWrappedCandidateInsideLimits() {
        HiveTargets h = new HiveTargets(0, 0);
        h.setTarget(Aliance.BLUE, 0, 40, 72); // straight behind: aim 180
        Result r = TurretTargetSelector.select(RobotMode.SHOOT, 72, 72, 0, Aliance.BLUE, h,
                0, 0, -270, 90, -100, true);
        assertEquals(Status.OK, r.status);
        assertEquals(-180.0, r.targetDeg, EPS);
    }

    // Precedence and safety

    @Test
    public void everythingUnsetInShootIsNotHomed() {
        Result r = TurretTargetSelector.select(RobotMode.SHOOT, 0, 0, 0, Aliance.BLUE,
                new HiveTargets(0, 0), NAN, NAN, NAN, NAN, NAN, false);
        assertEquals(Status.NOT_HOMED, r.status);
    }

    @Test
    public void homedButEverythingElseUnsetIsLimitsUnset() {
        Result r = TurretTargetSelector.select(RobotMode.SHOOT, 0, 0, 0, Aliance.BLUE,
                new HiveTargets(0, 0), NAN, NAN, NAN, NAN, 0, true);
        assertEquals(Status.LIMITS_UNSET, r.status);
    }

    @Test
    public void limitsSetPivotAndTargetUnsetIsPivotUnset() {
        Result r = TurretTargetSelector.select(RobotMode.SHOOT, 0, 0, 0, Aliance.BLUE,
                new HiveTargets(0, 0), NAN, NAN, -90, 90, 0, true);
        assertEquals(Status.PIVOT_UNSET, r.status);
    }

    @Test
    public void statusesWithoutTargetAlwaysGiveNaN() {
        Result[] noTarget = {
                shoot(-180, 180, 0, 0, false),
                shoot(NAN, NAN, 0, 0, true),
                shoot(-180, 180, NAN, NAN, true),
                TurretTargetSelector.select(RobotMode.SHOOT, 72, 72, 0, Aliance.RED, hive,
                        0, 0, -180, 180, 0, true),
        };
        for (Result r : noTarget) {
            assertTrue(r.toString(), Double.isNaN(r.targetDeg));
        }
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullModeThrows() {
        TurretTargetSelector.select(null, 0, 0, 0, Aliance.BLUE, hive, 0, 0, 0, 0, 0, true);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullAllianceThrows() {
        TurretTargetSelector.select(RobotMode.SHOOT, 0, 0, 0, null, hive, 0, 0, 0, 0, 0, true);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullHiveThrows() {
        TurretTargetSelector.select(RobotMode.SHOOT, 0, 0, 0, Aliance.BLUE, null, 0, 0, 0, 0, 0, true);
    }
}
