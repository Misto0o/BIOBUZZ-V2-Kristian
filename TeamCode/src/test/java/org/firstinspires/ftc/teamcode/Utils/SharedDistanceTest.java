package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.HiveTargets;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretAim;
import org.junit.Test;

// Stage F5: shared shot distance (V2TeleOp and the tuning OpMode). Coordinates are TEST values.
public class SharedDistanceTest {

    private static final double NaN = Double.NaN;

    @Test
    public void v2TargetsStartUnset() {
        HiveTargets h = HiveTargets.createV2();
        assertFalse(h.getTarget(Aliance.BLUE).isPresent());
        assertFalse(h.getTarget(Aliance.RED).isPresent());
        assertEquals(HiveTargets.V2_INITIAL_UP_CELL_BLUE, h.getUpCell(Aliance.BLUE));
        assertEquals(HiveTargets.V2_INITIAL_UP_CELL_RED, h.getUpCell(Aliance.RED));
    }

    @Test
    public void unsetTargetGivesNaN() {
        assertTrue(Double.isNaN(TurretAim.distanceToUpCellIn(0, 0, 0, 0, 0, HiveTargets.createV2(), Aliance.BLUE)));
    }

    @Test
    public void unsetPivotGivesNaN() {
        HiveTargets h = new HiveTargets(0, 0);
        h.setTarget(Aliance.BLUE, 0, 30, 40);
        assertTrue(Double.isNaN(TurretAim.distanceToUpCellIn(0, 0, 0, NaN, 0, h, Aliance.BLUE)));
        assertTrue(Double.isNaN(TurretAim.distanceToUpCellIn(0, 0, 0, 0, NaN, h, Aliance.BLUE)));
    }

    @Test
    public void matchesDistanceToTargetForTheUpCell() {
        HiveTargets h = new HiveTargets(0, 0);
        h.setTarget(Aliance.BLUE, 0, 30, 40);
        h.setTarget(Aliance.BLUE, 1, 100, 100);
        assertEquals(50, TurretAim.distanceToUpCellIn(0, 0, 0, 0, 0, h, Aliance.BLUE), 1e-9);
        assertEquals(TurretAim.distanceToTargetIn(10, 5, 30, 2, -1, 30, 40),
                TurretAim.distanceToUpCellIn(10, 5, 30, 2, -1, h, Aliance.BLUE), 1e-12);
        h.toggle(Aliance.BLUE); // cell 1 up
        assertEquals(Math.hypot(100, 100), TurretAim.distanceToUpCellIn(0, 0, 0, 0, 0, h, Aliance.BLUE), 1e-9);
        assertTrue(Double.isNaN(TurretAim.distanceToUpCellIn(0, 0, 0, 0, 0, h, Aliance.RED)));
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullHiveThrows() {
        TurretAim.distanceToUpCellIn(0, 0, 0, 0, 0, null, Aliance.BLUE);
    }
}
