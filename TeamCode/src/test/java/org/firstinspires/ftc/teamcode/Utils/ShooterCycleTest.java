package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.IntakeTransferController.Status;
import org.firstinspires.ftc.teamcode.Utils.ShooterLogic.CycleResult;
import org.firstinspires.ftc.teamcode.Utils.ShooterLogic.DistanceTable;
import org.firstinspires.ftc.teamcode.Utils.ShooterLogic.FlywheelController;
import org.firstinspires.ftc.teamcode.Utils.ShooterLogic.HoodSelector;
import org.junit.Test;

/**
 * Stage F5 cycle test: the real pure classes (IntakeTransferController with its BallPassCounter and
 * GateLogic, FlywheelController, HoodSelector) through one full cycle via ShooterLogic.cycleStep,
 * the same method V2TeleOp.loop() calls, so the call order is V2TeleOp's.
 * All numbers (thresholds, delays, speeds, the fake speed ramp, ball timing) are TEST values.
 */
public class ShooterCycleTest {

    private static final double DT = 0.01;
    private static final double DIST = 60;       // inches
    private static final double TARGET = 1000;   // ticks/s at DIST
    private static final double HOOD = 0.5;      // hood position at DIST
    private static final double BALL = 1.0, NO_BALL = 6.0;
    private static final double EMPTY_DEB = 0.3, START_DELAY = 0.2, HOLD = 0.1, READY_TOL = 20;
    private static final double EPS = 1e-9;

    private IntakeTransferController itc;
    private FlywheelController fly;
    private HoodSelector hood;
    private DistanceTable hoodTable;

    private void build() {
        IntakeTransferController.Config c = new IntakeTransferController.Config();
        c.sensor1ThresholdIn = 2.0;
        c.sensor2ThresholdIn = 2.0;
        c.presentDebounceSec = 0.05;
        c.absentDebounceSec = 0.05;
        c.emptyDebounceSec = EMPTY_DEB;
        c.gateOpenDelaySec = 0.0;
        c.transferStartDelaySec = START_DELAY;
        c.requireShooterReady = true; // as V2TeleOp with a configured flywheel
        itc = new IntakeTransferController(c);

        DistanceTable speed = new DistanceTable();
        speed.addPoint(DIST, TARGET);
        FlywheelController.Config f = new FlywheelController.Config();
        f.bangBandTps = 10;
        f.readyTolTps = READY_TOL;
        f.dropTolTps = 50;
        f.readyHoldSec = HOLD;
        f.maxTps = 5000;     // review Fix 2: required, NaN = off (test value, above every speed here)
        f.mismatchTps = 50;  // review Fix 2: required for READY (test value)
        fly = new FlywheelController(f, speed);

        hoodTable = new DistanceTable();
        hoodTable.addPoint(DIST, HOOD);
        hood = new HoodSelector(0.2, 0.8);
    }

    private static IntakeTransferController.Inputs inputs(double s1, double s2) {
        IntakeTransferController.Inputs in = new IntakeTransferController.Inputs();
        in.sensor1DistIn = s1;
        in.sensor2DistIn = s2;
        in.gateConfigured = true;
        return in;
    }

    @Test
    public void fullCycleInV2TeleOpOrder() {
        build();
        RobotMode mode = RobotMode.INTAKE;
        double t = 0, speed = 0;
        CycleResult r = null;

        // ── 1. INTAKE: 4 balls pass sensor 1 (7 loops present, 7 absent each) ──
        for (int i = 0; i < 4 * 14 + 5; i++, t += DT) {
            double s1 = (i < 56 && i % 14 < 7) ? BALL : NO_BALL;
            r = ShooterLogic.cycleStep(mode, t, DIST, speed, inputs(s1, BALL), itc, fly, hood, hoodTable);
            mode = r.mode;
            assertEquals(0, r.flywheelPower, 0.0);
            assertEquals(FlywheelController.Status.NOT_SHOOT_MODE, r.flywheel.status);
            assertEquals(GateCommand.CLOSED, r.intake.gate);
            assertTrue(Double.isNaN(r.hood.position));
        }
        assertEquals(Status.FULL, r.intake.status);
        assertEquals(4, r.intake.count);
        assertEquals(RobotMode.INTAKE, mode);

        // ── 2. Driver switches to SHOOT ──
        mode = RobotMode.SHOOT;
        double firstInBand = Double.NaN, tReady = Double.NaN, tGateOpen = Double.NaN;
        double tTransferStart = Double.NaN, tSensor2Empty = Double.NaN, tEmptied = Double.NaN;
        int transferLoops = 0;
        boolean firstShootLoop = true;

        for (int i = 0; i < 2000 && Double.isNaN(tEmptied); i++, t += DT) {
            // Fake sensor 2: balls leave after the transfer has run 30 loops.
            double s2 = transferLoops >= 30 ? NO_BALL : BALL;
            if (s2 == NO_BALL && Double.isNaN(tSensor2Empty)) tSensor2Empty = t;
            if (Math.abs(speed - TARGET) <= READY_TOL) {
                if (Double.isNaN(firstInBand)) firstInBand = t;
            } else if (Double.isNaN(tReady)) {
                firstInBand = Double.NaN; // left the band before READY: hold restarts
            }

            r = ShooterLogic.cycleStep(mode, t, DIST, speed, inputs(NO_BALL, s2), itc, fly, hood, hoodTable);
            mode = r.mode;

            if (firstShootLoop) {
                assertEquals("flywheel spins on the first SHOOT loop", 1, r.flywheelPower, 0.0);
                firstShootLoop = false;
            }
            if (r.intake.status != Status.EMPTIED) {
                // Hood follows the table in SHOOT.
                assertEquals(HoodSelector.Status.OK, r.hood.status);
                assertEquals(HOOD, r.hood.position, 0.0);
            }
            if (r.shooterReady && Double.isNaN(tReady)) {
                tReady = t;
                assertTrue("ready only after the hold time", t - firstInBand >= HOLD - EPS);
            }
            if (Double.isNaN(tReady)) {
                assertEquals("gate waits for READY", GateCommand.CLOSED, r.intake.gate);
                assertEquals(0, r.intake.transferDir);
            }
            if (r.intake.gate == GateCommand.OPEN && Double.isNaN(tGateOpen)) {
                tGateOpen = t;
                assertEquals("gate opens on the READY loop (delay 0)", tReady, t, EPS);
            }
            if (!Double.isNaN(tGateOpen) && r.intake.status != Status.EMPTIED) {
                if (t - tGateOpen < START_DELAY - EPS) {
                    assertEquals("transfer start delay", 0, r.intake.transferDir);
                    assertEquals(Status.WAITING_FOR_GATE, r.intake.status);
                } else if (r.intake.transferDir == 1 && Double.isNaN(tTransferStart)) {
                    tTransferStart = t;
                }
            }
            if (r.intake.transferDir == 1) transferLoops++;

            if (r.intake.status == Status.EMPTIED) {
                tEmptied = t;
                // Same loop: back to INTAKE, flywheel power 0, gate closed, count reset, hood nothing.
                assertEquals(RobotMode.INTAKE, r.mode);
                assertEquals(FlywheelController.Status.READY, r.flywheel.status); // decided in SHOOT...
                assertEquals(0, r.flywheelPower, 0.0);                             // ...but sent as 0
                assertEquals(GateCommand.CLOSED, r.intake.gate);
                assertEquals(0, r.intake.count);
                assertEquals(0, r.intake.transferDir);
                assertEquals(HoodSelector.Status.NOT_SHOOT_MODE, r.hood.status);
                assertTrue(Double.isNaN(r.hood.position));
            }

            // Fake flywheel ramp: +25 tps per loop with power, -3 without.
            speed = r.flywheelPower > 0 ? speed + 25 : Math.max(0, speed - 3);
        }

        assertFalse("reached READY", Double.isNaN(tReady));
        assertFalse("transfer started", Double.isNaN(tTransferStart));
        assertTrue("transfer start delay respected", tTransferStart - tGateOpen >= START_DELAY - EPS);
        assertFalse("magazine emptied", Double.isNaN(tEmptied));
        assertTrue("empty debounce respected", tEmptied - tSensor2Empty >= EMPTY_DEB - EPS);

        // ── 3. Next loop: INTAKE, flywheel off, gate closed ──
        r = ShooterLogic.cycleStep(mode, t, DIST, speed, inputs(NO_BALL, NO_BALL), itc, fly, hood, hoodTable);
        assertEquals(FlywheelController.Status.NOT_SHOOT_MODE, r.flywheel.status);
        assertEquals(0, r.flywheelPower, 0.0);
        assertEquals(GateCommand.CLOSED, r.intake.gate);
        assertEquals(0, r.intake.count);
        assertEquals(RobotMode.INTAKE, r.mode);
    }

    @Test
    public void overrideFiresBeforeReadyThroughCycleStep() {
        build();
        IntakeTransferController.Inputs in = inputs(NO_BALL, BALL);
        in.fireOverride = true;
        CycleResult r = ShooterLogic.cycleStep(RobotMode.SHOOT, 0, DIST, 0, in, itc, fly, hood, hoodTable);
        assertFalse(r.shooterReady);
        assertEquals(Status.FIRE_OVERRIDE, r.intake.status);
        assertEquals(GateCommand.OPEN, r.intake.gate);
        assertEquals(1, r.intake.transferDir);
        assertEquals("flywheel keeps its own decision", 1, r.flywheelPower, 0.0);
    }

    @Test
    public void noShooterPassesNulls() {
        build();
        CycleResult r = ShooterLogic.cycleStep(RobotMode.SHOOT, 0, Double.NaN, Double.NaN,
                inputs(NO_BALL, BALL), itc, null, null, null);
        assertNull(r.flywheel);
        assertNull(r.hood);
        assertFalse(r.shooterReady);
        assertEquals(0, r.flywheelPower, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void mixedShooterPartsThrow() {
        build();
        ShooterLogic.cycleStep(RobotMode.SHOOT, 0, DIST, 0, inputs(NO_BALL, BALL), itc, fly, null, hoodTable);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullModeThrows() {
        build();
        ShooterLogic.cycleStep(null, 0, DIST, 0, inputs(NO_BALL, BALL), itc, fly, hood, hoodTable);
    }
}
