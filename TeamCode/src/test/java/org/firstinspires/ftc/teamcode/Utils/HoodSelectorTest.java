package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.HoodSelector;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.HoodSelector.Result;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.HoodSelector.Status;
import org.junit.Test;

// Positions and distances below are arbitrary TEST values, not robot values.
public class HoodSelectorTest {

    private static final RobotMode S = RobotMode.SHOOT;

    private static DistanceTable table() {
        DistanceTable t = new DistanceTable();
        t.addPoint(20, 0.1);
        t.addPoint(80, 0.9);
        return t;
    }

    private static void assertNaN(Result r, Status s) {
        assertEquals(r.toString(), s, r.status);
        assertTrue(r.toString(), Double.isNaN(r.position));
    }

    @Test
    public void notShootSendsNothing() {
        assertNaN(new HoodSelector(0.2, 0.8).select(RobotMode.INTAKE, 50, table()), Status.NOT_SHOOT_MODE);
    }

    @Test
    public void unsetLimitsSendNothing() {
        assertNaN(new HoodSelector(Double.NaN, 0.8).select(S, 50, table()), Status.LIMITS_UNSET);
        assertNaN(new HoodSelector(0.2, Double.NaN).select(S, 50, table()), Status.LIMITS_UNSET);
        assertNaN(new HoodSelector(Double.NaN, Double.NaN).select(S, 50, table()), Status.LIMITS_UNSET);
    }

    @Test
    public void noDistanceSendsNothing() {
        assertNaN(new HoodSelector(0.2, 0.8).select(S, Double.NaN, table()), Status.NO_TARGET_DISTANCE);
    }

    @Test
    public void emptyTableSendsNothingAndNeverThrows() {
        assertNaN(new HoodSelector(0.2, 0.8).select(S, 50, new DistanceTable()), Status.TABLE_EMPTY);
    }

    @Test
    public void valueInsideLimitsPassesThrough() {
        Result r = new HoodSelector(0.2, 0.8).select(S, 50, table());
        assertEquals(Status.OK, r.status);
        assertEquals(0.5, r.position, 1e-9);
    }

    @Test
    public void clampsToLimits() {
        HoodSelector h = new HoodSelector(0.2, 0.8);
        Result lo = h.select(S, 20, table());
        Result hi = h.select(S, 80, table());
        assertEquals(Status.CLAMPED, lo.status);
        assertEquals(0.2, lo.position, 0.0);
        assertEquals(Status.CLAMPED, hi.status);
        assertEquals(0.8, hi.position, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void minAboveMaxThrows() {
        new HoodSelector(0.8, 0.2);
    }

    @Test(expected = IllegalArgumentException.class)
    public void limitAboveOneThrows() {
        new HoodSelector(0.2, 1.5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeLimitThrows() {
        new HoodSelector(-0.1, 0.5);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullModeThrows() {
        new HoodSelector(0.2, 0.8).select(null, 50, table());
    }
}
