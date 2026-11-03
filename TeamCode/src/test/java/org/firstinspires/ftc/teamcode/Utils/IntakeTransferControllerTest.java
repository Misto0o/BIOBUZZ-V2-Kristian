package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.IntakeTransferController.Config;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.IntakeTransferController.Inputs;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.IntakeTransferController.Output;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.IntakeTransferController.Status;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.IntakeTransferController;

// Thresholds, debounces and times below are arbitrary TEST values, not robot values.
public class IntakeTransferControllerTest {

    private static final double BALL = 1.0;     // inches, below the test threshold
    private static final double NO_BALL = 6.0;   // sensor max reading = nothing seen
    private static final double DEB = 0.05;
    private static final double EMPTY_DEB = 0.3;
    private static final RobotMode I = RobotMode.INTAKE;
    private static final RobotMode S = RobotMode.SHOOT;

    private double t = 0;

    private static Config cfg() {
        Config c = new Config();
        c.sensor1ThresholdIn = 2.0;
        c.sensor2ThresholdIn = 2.0;
        c.presentDebounceSec = DEB;
        c.absentDebounceSec = DEB;
        c.emptyDebounceSec = EMPTY_DEB;
        return c; // runOn 0, gate delay 0, shooterReady not required, transfer waits for gate
    }

    private Inputs in(RobotMode m) {
        Inputs x = new Inputs();
        x.mode = m;
        x.nowSec = t;
        x.sensor1DistIn = NO_BALL;
        x.sensor2DistIn = NO_BALL;
        x.gateConfigured = true;
        return x;
    }

    private Output step(IntakeTransferController c, Inputs x) {
        x.nowSec = t;
        Output o = c.update(x);
        t += 0.01;
        return o;
    }

    /** Passes n balls by sensor 1 in INTAKE mode. Returns the last output. */
    private Output passBalls(IntakeTransferController c, int n) {
        Output o = null;
        for (int i = 0; i < n; i++) {
            Inputs x = in(I);
            x.sensor1DistIn = BALL;
            for (int k = 0; k < 7; k++) o = step(c, x);
            x.sensor1DistIn = NO_BALL;
            for (int k = 0; k < 7; k++) o = step(c, x);
        }
        return o;
    }

    private static void assertOut(Output o, Status s, double intake, int transfer, GateCommand gate, RobotMode mode) {
        assertEquals(o.toString(), s, o.status);
        assertEquals(o.toString(), intake, o.intakePower, 0.0);
        assertEquals(o.toString(), transfer, o.transferDir);
        assertEquals(o.toString(), gate, o.gate);
        assertEquals(o.toString(), mode, o.requestedMode);
    }

    // ── INTAKE ──

    @Test
    public void intakingRunsIntakeAndTransferWithGateClosed() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        assertOut(step(c, in(I)), Status.INTAKING, 1, 1, GateCommand.CLOSED, I);
    }

    @Test
    public void countsBallsAndStopsIntakeAtFour() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        assertEquals(3, passBalls(c, 3).count);
        Output o = passBalls(c, 1);
        assertEquals(4, o.count);
        assertOut(o, Status.FULL, 0, 0, GateCommand.CLOSED, I);
    }

    @Test
    public void fullIgnoresManualIntakeAndStaysInIntake() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        Inputs x = in(I);
        x.manualIntake = true;
        for (int k = 0; k < 50; k++) {
            assertOut(step(c, x), Status.FULL, 0, 0, GateCommand.CLOSED, I);
        }
    }

    @Test
    public void fifthBallDoesNotIncreaseCount() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 5);
        assertEquals(4, c.getCount());
    }

    @Test
    public void runOnZeroStopsTransferWithIntake() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Output o = passBalls(c, 4);
        assertEquals(0, o.transferDir);
    }

    @Test
    public void runOnKeepsTransferRunningThenStops() {
        Config cf = cfg();
        cf.runOnSec = 0.5;
        IntakeTransferController c = new IntakeTransferController(cf);
        passBalls(c, 3);
        // 4th ball: counted after DEB of "present".
        Inputs x = in(I);
        x.sensor1DistIn = BALL;
        step(c, x);
        t += 2 * DEB;
        double fullAt = t;
        Output o = step(c, x);
        assertOut(o, Status.FULL, 0, 1, GateCommand.CLOSED, I);
        t = fullAt + 0.49;
        assertOut(step(c, in(I)), Status.FULL, 0, 1, GateCommand.CLOSED, I);
        t = fullAt + 0.51;
        assertOut(step(c, in(I)), Status.FULL, 0, 0, GateCommand.CLOSED, I);
    }

    @Test
    public void sensor1UnsetRunsIntakeOnlyWhileHeld() {
        Config cf = cfg();
        cf.sensor1ThresholdIn = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        assertOut(step(c, in(I)), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.CLOSED, I);
        Inputs x = in(I);
        x.manualIntake = true;
        assertOut(step(c, x), Status.SENSOR_UNCONFIGURED, 1, 1, GateCommand.CLOSED, I);
        assertOut(step(c, in(I)), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.CLOSED, I);
    }

    @Test
    public void sensor1DebounceUnsetOrReadingNaNIsUnconfigured() {
        Config cf = cfg();
        cf.presentDebounceSec = Double.NaN;
        assertEquals(Status.SENSOR_UNCONFIGURED, step(new IntakeTransferController(cf), in(I)).status);

        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(I);
        x.sensor1DistIn = Double.NaN;
        assertEquals(Status.SENSOR_UNCONFIGURED, step(c, x).status);
    }

    @Test
    public void unsetSensorDoesNotCount() {
        Config cf = cfg();
        cf.sensor1ThresholdIn = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        passBalls(c, 4);
        assertEquals(0, c.getCount());
    }

    // ── Manual reverse ──

    @Test
    public void intakeReverseOnlyWhileHeldAndResetsCount() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 2);
        Inputs x = in(I);
        x.intakeReverse = true;
        Output o = step(c, x);
        assertOut(o, Status.MANUAL_REVERSE, -1, 0, GateCommand.CLOSED, I);
        assertEquals(0, o.count);
        assertOut(step(c, in(I)), Status.INTAKING, 1, 1, GateCommand.CLOSED, I);
    }

    @Test
    public void transferReverseOnlyWhileHeldAndResetsCount() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        Inputs x = in(I);
        x.transferReverse = true;
        Output o = step(c, x);
        assertOut(o, Status.MANUAL_REVERSE, 0, -1, GateCommand.CLOSED, I);
        assertEquals(0, o.count);
        assertOut(step(c, in(I)), Status.INTAKING, 1, 1, GateCommand.CLOSED, I);
    }

    @Test
    public void bothReversesTogether() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(I);
        x.intakeReverse = true;
        x.transferReverse = true;
        assertOut(step(c, x), Status.MANUAL_REVERSE, -1, -1, GateCommand.CLOSED, I);
    }

    @Test
    public void reverseOverridesInShootAndKeepsGateFollowingMode() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        x.manualIntake = true;
        x.intakeReverse = true;
        assertOut(step(c, x), Status.MANUAL_REVERSE, -1, 0, GateCommand.OPEN, S);
    }

    @Test
    public void reverseOverridesUnsetSensors() {
        Config cf = cfg();
        cf.sensor1ThresholdIn = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(I);
        x.intakeReverse = true;
        assertEquals(Status.MANUAL_REVERSE, step(c, x).status);
    }

    @Test
    public void manualCountReset() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        c.resetCount();
        assertEquals(0, c.getCount());
        assertOut(step(c, in(I)), Status.INTAKING, 1, 1, GateCommand.CLOSED, I);
    }

    // ── SHOOT ──

    @Test
    public void shootRunsTransferWaitingForEmpty() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 0, 1, GateCommand.OPEN, S);
    }

    @Test
    public void shootManualIntakeRunsIntake() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        x.manualIntake = true;
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 1, 1, GateCommand.OPEN, S);
    }

    @Test
    public void emptyMustHoldForDebounceThenSwitchesToIntakeAndResetsCount() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        Inputs x = in(S); // sensor 2 empty from the start
        double start = t;
        assertEquals(Status.WAITING_FOR_EMPTY, step(c, x).status);
        t = start + EMPTY_DEB - 0.01;
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 0, 1, GateCommand.OPEN, S);
        t = start + EMPTY_DEB + 0.001;
        Output o = step(c, x);
        assertOut(o, Status.EMPTIED, 0, 0, GateCommand.CLOSED, I);
        assertEquals(0, o.count);
        assertOut(step(c, in(I)), Status.INTAKING, 1, 1, GateCommand.CLOSED, I);
    }

    @Test
    public void ballReappearingRestartsEmptyTimer() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs empty = in(S);
        Inputs ball = in(S);
        ball.sensor2DistIn = BALL;
        double start = t;
        step(c, empty);
        t = start + 0.2;
        step(c, ball);               // timer cleared
        t = start + 0.25;
        step(c, empty);              // timer restarts here
        t = start + 0.25 + EMPTY_DEB - 0.01;
        assertEquals(Status.WAITING_FOR_EMPTY, step(c, empty).status);
        t = start + 0.25 + EMPTY_DEB + 0.001;
        assertEquals(Status.EMPTIED, step(c, empty).status);
    }

    @Test
    public void transferWaitsForGateDelay() {
        Config cf = cfg();
        cf.gateOpenDelaySec = 0.5;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        double start = t;
        assertOut(step(c, x), Status.WAITING_FOR_GATE, 0, 0, GateCommand.CLOSED, S);
        t = start + 0.501;
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 0, 1, GateCommand.OPEN, S);
    }

    @Test
    public void emptyTimerDoesNotRunWhileWaitingForGate() {
        Config cf = cfg();
        cf.gateOpenDelaySec = 1.0;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S); // empty the whole time
        double start = t;
        step(c, x);
        t = start + 0.9;
        assertEquals(Status.WAITING_FOR_GATE, step(c, x).status);
        t = start + 1.001;
        assertEquals(Status.WAITING_FOR_EMPTY, step(c, x).status); // timer starts now
        t = start + 1.001 + EMPTY_DEB + 0.001;
        assertEquals(Status.EMPTIED, step(c, x).status);
    }

    @Test
    public void gateUnconfiguredDoesNotHoldTransfer() {
        Config cf = cfg();
        cf.gateOpenDelaySec = 5.0;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        x.gateConfigured = false;
        assertOut(step(c, x), Status.GATE_UNCONFIGURED, 0, 1, GateCommand.CLOSED, S);
    }

    @Test
    public void transferNotWaitingForGateWhenFlagOff() {
        Config cf = cfg();
        cf.gateOpenDelaySec = 5.0;
        cf.transferWaitsForGate = false;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 0, 1, GateCommand.CLOSED, S);
    }

    @Test
    public void shooterReadyRequiredPausesTransferEvenAfterGateOpened() {
        Config cf = cfg();
        cf.requireShooterReady = true;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        assertOut(step(c, x), Status.WAITING_FOR_GATE, 0, 0, GateCommand.CLOSED, S);
        x.shooterReady = true;
        assertOut(step(c, x), Status.WAITING_FOR_EMPTY, 0, 1, GateCommand.OPEN, S);
        x.shooterReady = false; // gate latched open, transfer pauses
        assertOut(step(c, x), Status.WAITING_FOR_GATE, 0, 0, GateCommand.OPEN, S);
    }

    @Test
    public void shooterReadyIgnoredByDefault() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        x.shooterReady = false;
        assertEquals(1, step(c, x).transferDir);
    }

    @Test
    public void sensor2UnsetRunsTransferOnlyWhileFeedHeldAndNeverSwitches() {
        Config cf = cfg();
        cf.sensor2ThresholdIn = Double.NaN;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        assertOut(step(c, x), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.OPEN, S);
        x.feed = true;
        for (int k = 0; k < 200; k++) {
            assertOut(step(c, x), Status.SENSOR_UNCONFIGURED, 0, 1, GateCommand.OPEN, S);
        }
        x.feed = false;
        assertOut(step(c, x), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.OPEN, S);
    }

    @Test
    public void sensor2UnsetFeedStillWaitsForGate() {
        Config cf = cfg();
        cf.sensor2ThresholdIn = Double.NaN;
        cf.gateOpenDelaySec = 1.0;
        IntakeTransferController c = new IntakeTransferController(cf);
        Inputs x = in(S);
        x.feed = true;
        assertOut(step(c, x), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.CLOSED, S);
    }

    @Test
    public void sensor2EmptyDebounceUnsetOrReadingNaNIsUnconfigured() {
        Config cf = cfg();
        cf.emptyDebounceSec = Double.NaN;
        assertEquals(Status.SENSOR_UNCONFIGURED, step(new IntakeTransferController(cf), in(S)).status);

        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S);
        x.sensor2DistIn = Double.NaN;
        assertEquals(Status.SENSOR_UNCONFIGURED, step(c, x).status);
    }

    // ── Mode switching ──

    @Test
    public void gateClosesImmediatelyOnManualSwitchToIntake() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        assertEquals(GateCommand.OPEN, step(c, x).gate);
        assertEquals(GateCommand.CLOSED, step(c, in(I)).gate);
    }

    @Test
    public void manualSwitchToIntakeKeepsCount() {
        IntakeTransferController c = new IntakeTransferController(cfg());
        passBalls(c, 4);
        Inputs x = in(S);
        x.sensor2DistIn = BALL;
        step(c, x);
        Output o = step(c, in(I));
        assertEquals(4, o.count);
        assertEquals(Status.FULL, o.status);
    }

    // ── Config validation ──

    @Test(expected = IllegalArgumentException.class)
    public void nullConfigThrows() {
        new IntakeTransferController(null);
    }

    @Test(expected = IllegalArgumentException.class)
    public void negativeRunOnThrows() {
        Config cf = cfg();
        cf.runOnSec = -1;
        new IntakeTransferController(cf);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanGateDelayThrows() {
        Config cf = cfg();
        cf.gateOpenDelaySec = Double.NaN;
        new IntakeTransferController(cf);
    }

    @Test(expected = IllegalArgumentException.class)
    public void zeroThresholdThrows() {
        Config cf = cfg();
        cf.sensor1ThresholdIn = 0;
        new IntakeTransferController(cf);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nullModeThrows() {
        Inputs x = in(I);
        x.mode = null;
        new IntakeTransferController(cfg()).update(x);
    }

    @Test
    public void defaultConfigIsAllUnsetAndSafe() {
        IntakeTransferController c = new IntakeTransferController(new Config());
        assertOut(step(c, in(I)), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.CLOSED, I);
        assertOut(step(c, in(S)), Status.SENSOR_UNCONFIGURED, 0, 0, GateCommand.OPEN, S);
    }
}
