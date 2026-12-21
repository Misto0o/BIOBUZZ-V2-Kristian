package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.BallCounter;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.BallSensors;

/**
 * TUNING ONLY. V2 ball-sensor tuning, digital sensors (ball-count rework; replaces the four REV
 * Color Sensor V3 version). Compiles; NOT verified on hardware.
 *
 * Live: entry beam pin + state, each exit sensor's pin + state (and its channel vs the Pin 0
 * channel), the count from IntakeLogic.BallCounter, and its events (entries, reverse exits, shots,
 * merged double-sensor exits, drift fixes, stuck fault). Use it to set the BallSensors times and to
 * check EXIT_ACTIVE_LOW / EXIT_PIN0_CHANNEL.
 * Gets ONLY the digital sensors through BallSensors: no motor or servo, so nothing moves (also safe
 * during init). Digital reads only (no I2C). FTC Dashboard is used here only (TUNING ONLY): the
 * times below start from the BallSensors constants and can be changed live on Dashboard; copy the
 * values that work into BallSensors.
 *
 * Controls (gamepad 1):
 *   Triangle       reset the count to 0 (same button as V2TeleOp)
 *   Right bumper   toggle "exit counting on" (stands in for SHOOT with the gate open)
 *   Left trigger   hold: "intake reversing" (a ball out through the entry counts -1)
 *   Options        clear the event counters
 */
@Config
@TeleOp(name = "Tune: V2 Ball Sensors", group = "Tuning")
public class V2BallSensorTuning extends LinearOpMode {

    // Dashboard-editable copies of the BallSensors times (UNVERIFIED; NaN = that rule does nothing).
    public static double ENTRY_DEBOUNCE_SEC    = BallSensors.ENTRY_DEBOUNCE_SEC;
    public static double ENTRY_MIN_CLEAR_SEC   = BallSensors.ENTRY_MIN_CLEAR_SEC;
    public static double ENTRY_STUCK_SEC       = BallSensors.ENTRY_STUCK_SEC;
    public static double EXIT_DEBOUNCE_SEC     = BallSensors.EXIT_DEBOUNCE_SEC;
    public static double EXIT_MERGE_WINDOW_SEC = BallSensors.EXIT_MERGE_WINDOW_SEC;
    public static double DRIFT_FIX_SEC         = BallSensors.DRIFT_FIX_SEC;

    private static final double TRIGGER_PRESSED = 0.3;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        BallSensors b = BallSensors.INSTANCE;
        b.init(hardwareMap); // never throws: a missing device is skipped
        BallCounter counter = newCounter();
        double[] used = currentTimes();
        BallCounter.Readings r = new BallCounter.Readings();
        boolean exitEnabled = false;
        boolean lastTri = false, lastRb = false, lastOptions = false;

        long lastNanos = System.nanoTime();
        while (!isStopRequested()) {
            long now = System.nanoTime();
            double loopMs = (now - lastNanos) / 1e6;
            lastNanos = now;
            double t = now / 1e9;

            // Rebuild the counter when a time is changed on Dashboard (count restarts at 0).
            double[] times = currentTimes();
            if (!java.util.Arrays.equals(times, used)) {
                used = times;
                counter = newCounter();
            }

            if (gamepad1.triangle && !lastTri) counter.resetCount();
            if (gamepad1.right_bumper && !lastRb) exitEnabled = !exitEnabled;
            if (gamepad1.options && !lastOptions) counter.resetEvents();
            lastTri = gamepad1.triangle;
            lastRb = gamepad1.right_bumper;
            lastOptions = gamepad1.options;
            boolean reversing = gamepad1.left_trigger > TRIGGER_PRESSED;

            b.update();
            b.fill(r);
            counter.update(t, r, reversing, false, exitEnabled);

            telemetry.addLine("TUNING ONLY - moves nothing. Tri: reset count  RB: exit counting  LT: reversing  Options: clear events");
            telemetry.addData("Loop (ms)", "%.1f", loopMs);

            telemetry.addLine("-- ENTRY " + BallSensors.ENTRY_NAME + " (Pololu 5 cm, active-low: pin LOW = detected) --");
            if (!b.isEntryPresent()) {
                telemetry.addLine("missing (" + b.getEntryError() + ")");
            } else {
                telemetry.addData("Pin / state", "%s / %s", b.getEntryPinHigh() ? "HIGH" : "LOW",
                        r.entryBlocked ? "BLOCKED" : "clear");
                telemetry.addData("Port", b.getEntryConnectionInfo());
            }

            telemetry.addLine("-- EXIT (Brushland Pin 0, EXIT_ACTIVE_LOW=" + BallSensors.EXIT_ACTIVE_LOW
                    + " UNVERIFIED, Pin 0 channel " + BallSensors.EXIT_PIN0_CHANNEL + ") --");
            for (int i = 0; i < BallSensors.EXIT_COUNT; i++) {
                String name = BallSensors.EXIT_NAMES[i];
                if (!b.isExitPresent(i)) {
                    telemetry.addData(name, "not fitted / missing");
                    continue;
                }
                telemetry.addData(name, "pin %s = %s | %s", b.getExitPinHigh(i) ? "HIGH" : "LOW",
                        r.exitSeen[i] ? "BALL" : "no ball",
                        BallSensors.pin0ChannelCheck(b.getExitConnectionInfo(i), BallSensors.EXIT_PIN0_CHANNEL));
            }
            telemetry.addLine("Pin never changes with a ball at the sensor? That name may be on Pin 1: move it to the other channel of the port.");

            telemetry.addLine("-- COUNT --");
            telemetry.addData("Balls", counter.isCountAvailable() ? counter.getCount() + " / " + BallCounter.MAX_BALLS
                    : "UNAVAILABLE (" + unavailableReason(b, counter) + ")");
            telemetry.addData("Exit counting (RB)", exitEnabled ? "ON (like SHOOT, gate open)" : "off (like INTAKE / gate closed)");
            telemetry.addData("Reversing (LT)", reversing);
            if (counter.isEntryStuck()) telemetry.addLine("ENTRY STUCK: blocked > ENTRY_STUCK_SEC, entry counting stopped");
            telemetry.addData("Entries +1 / reverse -1 / ignored (full)", "%d / %d / %d",
                    counter.getEntryEvents(), counter.getEntryReverseEvents(), counter.getEntryIgnoredFull());
            telemetry.addData("Exits -1 / merged / ignored (closed)", "%d / %d / %d",
                    counter.getExitEvents(), counter.getExitMerged(), counter.getExitIgnoredClosed());
            telemetry.addData("Drift fixes", counter.getDriftFixes());
            telemetry.addData("Times (s) entry deb / clear / stuck", "%s / %s / %s",
                    ENTRY_DEBOUNCE_SEC, ENTRY_MIN_CLEAR_SEC, ENTRY_STUCK_SEC);
            telemetry.addData("Times (s) exit deb / merge / drift", "%s / %s / %s",
                    EXIT_DEBOUNCE_SEC, EXIT_MERGE_WINDOW_SEC, DRIFT_FIX_SEC);
            if (!counter.isEntryConfigured()) telemetry.addLine("ENTRY TIMES UNSET (NaN): entry counting off");
            if (!counter.isExitConfigured()) telemetry.addLine("EXIT TIMES UNSET (NaN): exit counting off");
            telemetry.update();
        }
    }

    private static String unavailableReason(BallSensors b, BallCounter c) {
        if (!b.isEntryPresent()) return "entry beam missing";
        if (!c.isEntryConfigured()) return "entry times unset";
        if (c.isEntryStuck()) return "entry stuck";
        return "?";
    }

    private static double[] currentTimes() {
        return new double[] { ENTRY_DEBOUNCE_SEC, ENTRY_MIN_CLEAR_SEC, ENTRY_STUCK_SEC,
                EXIT_DEBOUNCE_SEC, EXIT_MERGE_WINDOW_SEC, DRIFT_FIX_SEC };
    }

    /** A counter from the Dashboard values; a bad value (negative) falls back to all NaN (does nothing). */
    private BallCounter newCounter() {
        BallCounter.Config c = new BallCounter.Config();
        c.entryDebounceSec = ENTRY_DEBOUNCE_SEC;
        c.entryMinClearSec = ENTRY_MIN_CLEAR_SEC;
        c.entryStuckSec = ENTRY_STUCK_SEC;
        c.exitDebounceSec = EXIT_DEBOUNCE_SEC;
        c.exitMergeWindowSec = EXIT_MERGE_WINDOW_SEC;
        c.driftFixSec = DRIFT_FIX_SEC;
        try {
            return new BallCounter(c);
        } catch (IllegalArgumentException e) {
            telemetry.log().add("Bad time: " + e.getMessage() + " (all times ignored)");
            return new BallCounter(new BallCounter.Config());
        }
    }
}
