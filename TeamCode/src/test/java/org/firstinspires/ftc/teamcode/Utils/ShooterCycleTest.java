package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController.Status;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.CycleResult;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.HoodSelector;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2;

/**
 * Stage F5 cycle test: the real pure classes (IntakeTransferController with its BallPassCounter and
 * GateLogic, FlywheelController, HoodSelector) through one full cycle via ShooterLogicV2.cycleStep,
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
        f.mismatchHoldSec = 0;      // review Run 4: 0 = cut on the first mismatch loop (the pre-Run-4 rule)
        f.minSpinupTps = 1;         // review Run 4: required, NaN = off (inert TEST value)
        f.spinupTimeoutSec = 1000;  // review Run 4: required, NaN = off (inert TEST value)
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
            r = ShooterLogicV2.cycleStep(mode, t, DIST, speed, inputs(s1, BALL), itc, fly, hood, hoodTable);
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

            r = ShooterLogicV2.cycleStep(mode, t, DIST, speed, inputs(NO_BALL, s2), itc, fly, hood, hoodTable);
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
        r = ShooterLogicV2.cycleStep(mode, t, DIST, speed, inputs(NO_BALL, NO_BALL), itc, fly, hood, hoodTable);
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
        CycleResult r = ShooterLogicV2.cycleStep(RobotMode.SHOOT, 0, DIST, 0, in, itc, fly, hood, hoodTable);
        assertFalse(r.shooterReady);
        assertEquals(Status.FIRE_OVERRIDE, r.intake.status);
        assertEquals(GateCommand.OPEN, r.intake.gate);
        assertEquals(1, r.intake.transferDir);
        assertEquals("flywheel keeps its own decision", 1, r.flywheelPower, 0.0);
    }

    @Test
    public void noShooterPassesNulls() {
        build();
        CycleResult r = ShooterLogicV2.cycleStep(RobotMode.SHOOT, 0, Double.NaN, Double.NaN,
                inputs(NO_BALL, BALL), itc, null, null, null);
        assertNull(r.flywheel);
        assertNull(r.hood);
        assertFalse(r.shooterReady);
        assertEquals(0, r.flywheelPower, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void mixedShooterPartsThrow() {
        build();
        ShooterLogicV2.cycleStep(RobotMode.SHOOT, 0, DIST, 0, inputs(NO_BALL, BALL), itc, fly, null, hoodTable);
    }

    // ── Run 3 item 8: cycleStep cases listed as missing in REVIEW_REPORT.md Stream 0 ──
    // Current behavior, no code change. The fake speed is set directly (TEST values).

    private double t8 = 0;

    private CycleResult cyc(RobotMode mode, double distanceIn, double tps1, double tps2, double s1, double s2) {
        CycleResult r = ShooterLogicV2.cycleStep(mode, t8, distanceIn, tps1, tps2, inputs(s1, s2),
                itc, fly, hood, hoodTable);
        t8 += DT;
        return r;
    }

    /** SHOOT at exactly TARGET with a ball at the top until the transfer runs. Returns that loop's result. */
    private CycleResult shootUntilFeeding(double distanceIn, double speed) {
        for (int i = 0; i < 200; i++) {
            CycleResult r = cyc(RobotMode.SHOOT, distanceIn, speed, speed, NO_BALL, BALL);
            if (r.intake.transferDir == 1) return r;
        }
        throw new AssertionError("transfer never started");
    }

    @Test
    public void readyDropMidFeedPausesTransferAndGateStaysOpen() {
        build();
        CycleResult r = shootUntilFeeding(DIST, TARGET);
        assertEquals(Status.WAITING_FOR_EMPTY, r.intake.status);
        double low = TARGET - 60;                     // error 60 > dropTol 50: READY drops
        r = cyc(RobotMode.SHOOT, DIST, low, low, NO_BALL, BALL);
        assertFalse(r.shooterReady);
        assertEquals(Status.WAITING_FOR_GATE, r.intake.status);
        // 12/2026 sequence (intentional): READY drop = fire condition ends: the transfer drops
        // from FULL back to LOW (was "pauses" at 0) and the gate CLOSES (was latched open), same loop.
        assertEquals("transfer back to low", IntakeLogic.IntakeTransferController.TransferLevel.LOW,
                r.intake.transferLevel);
        assertEquals("gate closes with the transfer", GateCommand.CLOSED, r.intake.gate);
        assertEquals(RobotMode.SHOOT, r.mode);
        assertEquals("bang-bang pushes back up", 1, r.flywheelPower, 0.0);
        // Back at speed: READY needs the hold time again, then the transfer resumes at once
        // (the start delay is not repeated).
        boolean resumed = false;
        for (int i = 0; i < 50 && !resumed; i++) {
            r = cyc(RobotMode.SHOOT, DIST, TARGET, TARGET, NO_BALL, BALL);
            if (r.shooterReady) {
                assertEquals("resumes on the READY loop", 1, r.intake.transferDir);
                // 12/2026: gate re-opens and the transfer goes FULL in the same loop.
                assertEquals(IntakeLogic.IntakeTransferController.TransferLevel.FULL, r.intake.transferLevel);
                assertEquals(GateCommand.OPEN, r.intake.gate);
                resumed = true;
            } else {
                // 12/2026 sequence (intentional): waiting at LOW with the gate closed (was transfer 0).
                assertEquals(IntakeLogic.IntakeTransferController.TransferLevel.LOW, r.intake.transferLevel);
                assertEquals(GateCommand.CLOSED, r.intake.gate);
            }
        }
        assertTrue(resumed);
    }

    @Test
    public void speedReadingLostMidShootStopsFlywheelAndPausesFeed() {
        build();
        shootUntilFeeding(DIST, TARGET);
        CycleResult r = cyc(RobotMode.SHOOT, DIST, Double.NaN, Double.NaN, NO_BALL, BALL);
        assertEquals(FlywheelController.Status.SPINNING_UP, r.flywheel.status);
        assertEquals(0, r.flywheelPower, 0.0);
        assertFalse(r.shooterReady);
        // 12/2026 sequence (intentional): not READY = fire condition ends: transfer back to LOW
        // (was 0) and the gate CLOSES (was latched OPEN). Never FULL without READY.
        assertEquals(IntakeLogic.IntakeTransferController.TransferLevel.LOW, r.intake.transferLevel);
        assertEquals(GateCommand.CLOSED, r.intake.gate);
        r = cyc(RobotMode.SHOOT, DIST, TARGET, Double.NaN, NO_BALL, BALL);   // one encoder lost
        assertEquals(FlywheelController.Status.ENCODER_MISMATCH, r.flywheel.status);
        assertEquals(0, r.flywheelPower, 0.0);
        assertEquals(IntakeLogic.IntakeTransferController.TransferLevel.LOW, r.intake.transferLevel);
        assertEquals(GateCommand.CLOSED, r.intake.gate);
    }

    @Test
    public void driverSwitchToIntakeMidFeedStopsEverythingAndKeepsCount() {
        build();
        for (int i = 0; i < 28; i++) {                // 2 balls in INTAKE (7 present, 7 absent)
            cyc(RobotMode.INTAKE, DIST, 0, 0, i % 14 < 7 ? BALL : NO_BALL, BALL);
        }
        assertEquals(2, itc.getCount());
        shootUntilFeeding(DIST, TARGET);
        CycleResult r = cyc(RobotMode.INTAKE, DIST, TARGET, TARGET, NO_BALL, BALL);
        assertEquals(RobotMode.INTAKE, r.mode);
        assertEquals(FlywheelController.Status.NOT_SHOOT_MODE, r.flywheel.status);
        assertEquals(0, r.flywheelPower, 0.0);
        assertEquals(GateCommand.CLOSED, r.intake.gate);
        assertEquals(Status.INTAKING, r.intake.status);
        assertEquals(2, r.intake.count);
        assertEquals(HoodSelector.Status.NOT_SHOOT_MODE, r.hood.status);
        assertTrue(Double.isNaN(r.hood.position));
    }

    @Test
    public void fallbackSpeedPathFeedsWithoutADistance() {
        build();
        FlywheelController.Config f = new FlywheelController.Config();
        f.bangBandTps = 10;
        f.readyTolTps = READY_TOL;
        f.dropTolTps = 50;
        f.readyHoldSec = HOLD;
        f.maxTps = 5000;
        f.mismatchTps = 50;
        f.mismatchHoldSec = 0;      // review Run 4: 0 = cut on the first mismatch loop (the pre-Run-4 rule)
        f.minSpinupTps = 1;         // review Run 4: required, NaN = off (inert TEST value)
        f.spinupTimeoutSec = 1000;  // review Run 4: required, NaN = off (inert TEST value)
        f.fallbackTps = 900;                          // TEST value
        DistanceTable speed = new DistanceTable();
        speed.addPoint(DIST, TARGET);
        fly = new FlywheelController(f, speed);

        CycleResult r = cyc(RobotMode.SHOOT, Double.NaN, 0, 0, NO_BALL, BALL);
        assertTrue(r.flywheel.usingFallback);
        assertEquals(900, r.flywheel.targetTps, 0.0);
        assertEquals(1, r.flywheelPower, 0.0);
        assertEquals("no distance: hood sends nothing", HoodSelector.Status.NO_TARGET_DISTANCE, r.hood.status);
        r = shootUntilFeeding(Double.NaN, 900);
        assertTrue(r.shooterReady);
        assertEquals(FlywheelController.Status.READY, r.flywheel.status);
        assertTrue(r.flywheel.usingFallback);
        assertEquals(GateCommand.OPEN, r.intake.gate);
    }

    @Test
    public void secondShootEntryAfterEmptiedStartsFresh() {
        build();
        shootUntilFeeding(DIST, TARGET);
        CycleResult r = null;
        for (int i = 0; i < 100 && (r == null || r.intake.status != Status.EMPTIED); i++) {
            r = cyc(RobotMode.SHOOT, DIST, TARGET, TARGET, NO_BALL, NO_BALL);
        }
        assertEquals(Status.EMPTIED, r.intake.status);
        assertEquals(RobotMode.INTAKE, r.mode);
        cyc(RobotMode.INTAKE, DIST, TARGET, TARGET, NO_BALL, NO_BALL);  // flywheel off resets READY

        // Second SHOOT entry: READY hold, gate and the transfer start delay all start again.
        double tEntry = t8;
        r = cyc(RobotMode.SHOOT, DIST, TARGET, TARGET, NO_BALL, BALL);
        assertFalse("READY needs the hold time again", r.shooterReady);
        assertEquals(GateCommand.CLOSED, r.intake.gate);
        assertEquals(0, r.intake.transferDir);
        r = shootUntilFeeding(DIST, TARGET);
        assertTrue("hold + start delay again", t8 - DT - tEntry >= HOLD + START_DELAY - EPS);

        // R14 (Run 3): a ball was seen this session, so the top going empty ends it after the debounce.
        double tEmpty = t8;
        for (int i = 0; i < 100 && r.intake.status != Status.EMPTIED; i++) {
            r = cyc(RobotMode.SHOOT, DIST, TARGET, TARGET, NO_BALL, NO_BALL);
        }
        assertEquals(Status.EMPTIED, r.intake.status);
        assertTrue(t8 - DT - tEmpty >= EMPTY_DEB - EPS);
    }

    // ── Run 3 item 7: V2TeleOp's requireShooterReady expression, extracted ──

    @Test
    public void requireShooterReadyTruthTable() {
        // REQUIRE_SHOOTER_READY true (V2TeleOp today): the 4 rows.
        assertTrue("configured, feed-without-shooter on", ShooterLogicV2.requireShooterReady(true, true, true));
        assertTrue("configured, feed-without-shooter off", ShooterLogicV2.requireShooterReady(true, true, false));
        assertFalse("not configured, feed without shooter: don't wait", ShooterLogicV2.requireShooterReady(true, false, true));
        assertTrue("not configured, fail-closed: wait (never ready)", ShooterLogicV2.requireShooterReady(true, false, false));
        // REQUIRE_SHOOTER_READY false: never wait.
        assertFalse(ShooterLogicV2.requireShooterReady(false, true, true));
        assertFalse(ShooterLogicV2.requireShooterReady(false, true, false));
        assertFalse(ShooterLogicV2.requireShooterReady(false, false, true));
        assertFalse(ShooterLogicV2.requireShooterReady(false, false, false));
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullModeThrows() {
        build();
        ShooterLogicV2.cycleStep(null, 0, DIST, 0, inputs(NO_BALL, BALL), itc, fly, hood, hoodTable);
    }
}
