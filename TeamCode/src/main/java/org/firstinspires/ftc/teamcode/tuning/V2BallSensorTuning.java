package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Utils.Automation;
import org.firstinspires.ftc.teamcode.Utils.Automation.BallCounter;
import org.firstinspires.ftc.teamcode.Utils.BrushlandColorSensor;
import org.firstinspires.ftc.teamcode.Utils.DistanceSensor;

/**
 * TUNING ONLY. Shows the ball sensors, the count and its events. Reads only; nothing moves.
 * Change the times on Dashboard, then copy the ones that work into Utils/Automation.
 * Triangle = reset count, RB = exit counting on / off, hold left trigger = reversing, Options = clear events.
 */
@Config
@TeleOp(name = "Tune: V2 Ball Sensors", group = "Tuning")
public class V2BallSensorTuning extends LinearOpMode {
    // Start from the Automation values. NaN = that rule does nothing.
    public static double ENTRY_DEBOUNCE_SEC    = Automation.ENTRY_DEBOUNCE_SEC;
    public static double ENTRY_MIN_CLEAR_SEC   = Automation.ENTRY_MIN_CLEAR_SEC;
    public static double ENTRY_STUCK_SEC       = Automation.ENTRY_STUCK_SEC;
    public static double EXIT_DEBOUNCE_SEC     = Automation.EXIT_DEBOUNCE_SEC;
    public static double EXIT_MERGE_WINDOW_SEC = Automation.EXIT_MERGE_WINDOW_SEC;
    public static double DRIFT_FIX_SEC         = Automation.DRIFT_FIX_SEC;

    private static final double TRIGGER_PRESSED = 0.3;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DistanceSensor entry = DistanceSensor.INSTANCE;
        BrushlandColorSensor exits = BrushlandColorSensor.INSTANCE;
        entry.init(hardwareMap);
        exits.init(hardwareMap);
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

            // A changed time rebuilds the counter, and the count restarts at 0.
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

            entry.update();
            exits.update();
            entry.fill(r);
            exits.fill(r);
            counter.update(t, r, reversing, false, exitEnabled);

            telemetry.addLine("TUNING ONLY - moves nothing. Tri: reset count  RB: exit counting  LT: reversing  Options: clear events");
            telemetry.addData("Loop (ms)", "%.1f", loopMs);

            telemetry.addLine("-- ENTRY " + DistanceSensor.NAME + " (Pololu 5 cm, active-low: pin LOW = detected) --");
            if (!entry.isPresent()) {
                telemetry.addLine("missing (" + entry.getError() + ")");
            } else {
                telemetry.addData("Pin / state", "%s / %s", entry.isPinHigh() ? "HIGH" : "LOW",
                        r.entryBlocked ? "BLOCKED" : "clear");
            }

            telemetry.addLine("-- EXIT (Brushland Pin 0, ACTIVE_LOW=" + BrushlandColorSensor.ACTIVE_LOW
                    + " UNVERIFIED, Pin 0 channel " + BrushlandColorSensor.PIN0_CHANNEL + ") --");
            for (int i = 0; i < BrushlandColorSensor.COUNT; i++) {
                String name = BrushlandColorSensor.NAMES[i];
                if (!exits.isPresent(i)) {
                    telemetry.addData(name, "not fitted / missing");
                    continue;
                }
                telemetry.addData(name, "pin %s = %s | %s", exits.isPinHigh(i) ? "HIGH" : "LOW",
                        r.exitSeen[i] ? "BALL" : "no ball",
                        BrushlandColorSensor.pin0ChannelCheck(exits.getConnectionInfo(i), BrushlandColorSensor.PIN0_CHANNEL));
            }
            telemetry.addLine("Pin never changes with a ball at the sensor? That name may be on Pin 1: move it to the other channel of the port.");

            telemetry.addLine("-- COUNT --");
            telemetry.addData("Balls", counter.isCountAvailable() ? counter.getCount() + " / " + BallCounter.MAX_BALLS
                    : "UNAVAILABLE (" + unavailableReason(entry, counter) + ")");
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

    private static String unavailableReason(DistanceSensor entry, BallCounter c) {
        if (!entry.isPresent()) return "entry beam missing";
        if (!c.isEntryConfigured()) return "entry times unset";
        if (c.isEntryStuck()) return "entry stuck";
        return "?";
    }

    private static double[] currentTimes() {
        return new double[] { ENTRY_DEBOUNCE_SEC, ENTRY_MIN_CLEAR_SEC, ENTRY_STUCK_SEC,
                EXIT_DEBOUNCE_SEC, EXIT_MERGE_WINDOW_SEC, DRIFT_FIX_SEC };
    }

    /** A bad value falls back to all NaN. */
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
