// ════════════════════════════════════════════════════════════════════════
// INTAKE (one file per mechanism, Run 2 consolidation: pure refactor, no behavior change)
//
// Replaces these old files (their code is moved here unchanged, as public static nested classes):
//   - robot/Intake.java (old DECODE single-motor intake: its body is the top-level body of this class,
//       unchanged, so Intake.INSTANCE.init/on/idle/reverse work as before)
//   - Utils/IntakeLogic.java  -> Intake.IntakeLogic (BallPassCounter, BallCounter, GateLogic,
//       IntakeTransferController, SensorPairCombiner, WedgeLogic)
//   - robot/IntakeHardware.java -> Intake.IntakeHardware (TransferMotor, Gate, BallSensors)
//   - robot/Wedge.java -> Intake.Wedge
//
// WedgeLogic stays nested in IntakeLogic (Intake.IntakeLogic.WedgeLogic), as before, so its
// qualified name only gained the "Intake." prefix.
//
// Layout: "SECTION: PURE LOGIC, NO HARDWARE" first, then "SECTION: HARDWARE".
// Search a title in capitals (for example "INTAKE") to jump between parts.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.BallCounter;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic.WedgeState;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.WedgeLogic;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Intake Subsystem
 * IMPORTANT: Simple single-motor intake system. 
 * Operates on a singleton pattern to ensure consistent state across all OpModes.
 */
public class Intake {

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: PURE LOGIC, NO HARDWARE
    // No SDK hardware type (com.qualcomm, HardwareMap, DcMotor, Servo, DigitalChannel, ...) may be
    // used from here to the next "SECTION: HARDWARE" line, so this logic stays unit-testable on a PC.
    // Checked by MatchRuleSourceTest.pureLogicSectionsHaveNoHardwareTypes.
    // ════════════════════════════════════════════════════════════════════════

    // ────────────────────────────────────────────────────────────────────────
    // INTAKE LOGIC   (was Utils/IntakeLogic.java)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * V2 intake / transfer / gate logic. Pure logic, no hardware, unit-tested on a PC.
     * NOT verified on the robot.
     *
     * Merged file (no behavior change): BallPassCounter, GateLogic, IntakeTransferController
     * (Stage E Part 1), each a static nested class. SensorPairCombiner added in Stage E1 (4 ball
     * sensors); IntakeTransferController's transferStartDelaySec added in Stage F Part 1.
     * BallCounter (digital entry beam + exit sensors) added in the ball-count rework: the four REV
     * Color Sensor V3 are removed from the robot, and V2TeleOp counts with BallCounter only.
     * BallPassCounter / SensorPairCombiner and the controller's distance inputs are kept because the
     * gate / transfer / shooter unit tests still drive the controller through them.
     *
     * WedgeLogic (Stage H flower wedge) is nested at the end of this file (search "WEDGE LOGIC");
     * it was its own file, Utils/WedgeLogic.java, before the Utils merge.
     */
    public static final class IntakeLogic {

        /** Not instantiable: static members only. */
        private IntakeLogic() {}

        /**
         * Debounced ball-pass counter for the intake entry sensor (Stage E Part 1): pure logic,
         * no hardware, unit-tested on a PC. NOT verified on the robot.
         *
         * One count per pass: "present" must hold for presentDebounceSec to count (+1, capped at
         * MAX_BALLS), then "absent" must hold for absentDebounceSec before the next count can happen.
         * Debounce times are UNVERIFIED placeholders chosen by the caller; NaN = unset, and then
         * update() never counts (isConfigured() is false).
         */
        public static final class BallPassCounter {

            /** Robot may control at most 4 balls (rule G407, as given by the team; not checked here). */
            public static final int MAX_BALLS = 4;

            private final double presentDebounceSec;
            private final double absentDebounceSec;

            private int count = 0;
            private boolean armed = true;
            private double presentSince = Double.NaN;
            private double absentSince = Double.NaN;

            /**
             * @param presentDebounceSec seconds "present" must hold to count; NaN = unset
             * @param absentDebounceSec  seconds "absent" must hold to re-arm; NaN = unset
             * @throws IllegalArgumentException if a value is negative or infinite
             */
            public BallPassCounter(double presentDebounceSec, double absentDebounceSec) {
                this.presentDebounceSec = checkDebounce(presentDebounceSec, "presentDebounceSec");
                this.absentDebounceSec = checkDebounce(absentDebounceSec, "absentDebounceSec");
            }

            /** True if both debounce times are set (not NaN). */
            public boolean isConfigured() {
                return !Double.isNaN(presentDebounceSec) && !Double.isNaN(absentDebounceSec);
            }

            /**
             * Feeds one sensor sample. Does nothing if not configured.
             * @return the count after this sample
             * @throws IllegalArgumentException if nowSec is NaN or infinite
             */
            public int update(boolean present, double nowSec) {
                return step(present, nowSec, +1);
            }

            /**
             * Same as update() with the same debounces and the same armed state, but a counted pass
             * DECREASES the count (floor 0): for the intake running in reverse, a ball pushed back out
             * past the entry sensor (review R5). A ball that was counted in and is still at the sensor
             * when reverse starts is not counted down (the counter is disarmed): the count stays high,
             * never low.
             * @return the count after this sample
             * @throws IllegalArgumentException if nowSec is NaN or infinite
             */
            public int updateReverse(boolean present, double nowSec) {
                return step(present, nowSec, -1);
            }

            /** One counting step: applies the debounce and adds delta (capped) when a pass is confirmed. */
            private int step(boolean present, double nowSec, int delta) {
                checkTime(nowSec);
                if (!isConfigured()) return count;

                if (present) {
                    absentSince = Double.NaN;
                    if (Double.isNaN(presentSince)) presentSince = nowSec;
                    if (armed && nowSec - presentSince >= presentDebounceSec) {
                        if (delta > 0 && count < MAX_BALLS) count++;
                        if (delta < 0 && count > 0) count--;
                        armed = false;
                    }
                } else {
                    presentSince = Double.NaN;
                    if (Double.isNaN(absentSince)) absentSince = nowSec;
                    if (!armed && nowSec - absentSince >= absentDebounceSec) {
                        armed = true;
                    }
                }
                return count;
            }

            /** Current ball count. */
            public int getCount() { return count; }

            /** True when the count is at MAX_BALLS. */
            public boolean isFull() { return count >= MAX_BALLS; }

            /** Count back to 0 and ready to count the next ball. */
            public void reset() {
                count = 0;
                armed = true;
                presentSince = Double.NaN;
                absentSince = Double.NaN;
            }

            /**
             * Forgets when "present" / "absent" started, keeping the count and the armed state (review
             * R4). Call on every loop that does not feed a sample (other mode, unconfigured, invalid
             * reading): otherwise the first sample after the gap is timed from before the gap and can
             * pass the debounce at once.
             */
            public void clearTimers() {
                presentSince = Double.NaN;
                absentSince = Double.NaN;
            }

            /** @throws IllegalArgumentException if n is not 0..MAX_BALLS */
            public void setCount(int n) {
                if (n < 0 || n > MAX_BALLS) {
                    throw new IllegalArgumentException("count must be 0.." + MAX_BALLS + ", got " + n);
                }
                count = n;
            }

            /** Debounce time for "present", seconds. */
            public double getPresentDebounceSec() { return presentDebounceSec; }
            /** Debounce time for "absent", seconds. */
            public double getAbsentDebounceSec() { return absentDebounceSec; }

            /** Checks a debounce time: NaN (unset) or finite >= 0. */
            static double checkDebounce(double v, String name) {
                if (!Double.isNaN(v) && (v < 0 || Double.isInfinite(v))) {
                    throw new IllegalArgumentException(name + " must be NaN (unset) or finite >= 0, got " + v);
                }
                return v;
            }

            /** Checks that a timestamp is finite. */
            static void checkTime(double nowSec) {
                if (Double.isNaN(nowSec) || Double.isInfinite(nowSec)) {
                    throw new IllegalArgumentException("nowSec must be finite, got " + nowSec);
                }
            }
        }

        /**
         * Ball counter from DIGITAL sensors (ball-count rework, Luke's intake): pure logic, no hardware,
         * unit-tested on a PC. NOT verified on the robot.
         *
         * Sensors (read by Intake.IntakeHardware.BallSensors as digital channels, never over I2C):
         * - Entry: one Pololu Digital Distance Sensor v2, 5 cm (item 5460). ACTIVE-LOW: pin low = object
         *   within 5 cm. Readings.entryBlocked is the already-decoded "object there" (see detected()).
         * - Exit: 1 to 4 Brushland Labs Color Rangefinders at the top of the magazine, Pin 0 = "ball
         *   present" (distance below the threshold written by "Tune: V2 Exit Sensor Setup").
         *
         * Rules. Every time is an UNVERIFIED placeholder; NaN = that rule does nothing.
         * - Entry +1: the beam must read clear for entryMinClearSec ("armed"), then blocked for
         *   entryDebounceSec: one count per ball. A beam already blocked at start-up is not counted.
         *   While the intake is REVERSING (reversing = true) a blocked beam does not count up; instead a
         *   ball that blocks and then clears the beam, with the clear starting while reversing, counts -1.
         *   entryHold (transfer reverse alone) tracks the beam but never counts up.
         * - Entry stuck: blocked for longer than entryStuckSec (while fewer than MAX_BALLS are counted:
         *   with a full magazine the last ball may rest at the beam) raises isEntryStuck() and stops
         *   entry counting until the beam reads clear for entryMinClearSec again.
         * - Exit -1: an exit sensor's debounced "seen" (exitDebounceSec) ENDS while exitEnabled is true
         *   (gate open / SHOOT): the ball has left upward. Counted on the falling edge so a ball parked
         *   under the sensor while the gate was closed is still counted when it leaves. A falling edge
         *   while exitEnabled is false is ignored (ball dropped back, or left backwards via the intake).
         * - Several exit sensors: a falling edge on a DIFFERENT sensor within exitMergeWindowSec of the
         *   last counted exit is the same ball (one exit). The same sensor again is always a new ball.
         * - Drift fix: count 0 but an exit sensor reads "seen" continuously for driftFixSec: count = 1.
         * - Count is always clamped to 0..MAX_BALLS (rule G407: at most 4 scoring elements).
         * - Missing entry sensor (or entry times NaN, or stuck): isCountAvailable() is false. The count
         *   is then "unavailable", not zero; callers must not treat getCount() as real.
         */
        public static final class BallCounter {

            /** Rule G407: a robot may control at most 4 scoring elements. */
            public static final int MAX_BALLS = BallPassCounter.MAX_BALLS;
            /** Exit sensors supported (exitSensor1..exitSensor4). How many are fitted is UNVERIFIED. */
            public static final int MAX_EXIT_SENSORS = 4;

            /** All times in seconds, all UNVERIFIED; NaN = unset = that rule does nothing. */
            public static final class Config {
                /** Entry beam must read blocked this long to count a ball. */
                public double entryDebounceSec = Double.NaN;
                /** Entry beam must read clear this long between two balls (re-arm). */
                public double entryMinClearSec = Double.NaN;
                /** Entry beam blocked longer than this = stuck fault (entry counting stops). NaN = no check. */
                public double entryStuckSec = Double.NaN;
                /** Exit pin must hold "seen" / "clear" this long to change state. */
                public double exitDebounceSec = Double.NaN;
                /** Falling edges on different exit sensors within this window = one ball. */
                public double exitMergeWindowSec = Double.NaN;
                /** Count 0 while an exit sensor has seen a ball this long: count = 1. */
                public double driftFixSec = Double.NaN;
            }

            /** One loop's decoded sensor states ("detected", not raw pin levels). */
            public static final class Readings {
                /** False if the entry beam is missing from the configuration. */
                public boolean entryAvailable = false;
                /** Object within the beam's range (pin low on the Pololu sensor). */
                public boolean entryBlocked = false;
                /** Per exit sensor: false if missing from the configuration. */
                public final boolean[] exitAvailable = new boolean[MAX_EXIT_SENSORS];
                /** Per exit sensor: Pin 0 says "ball present". */
                public final boolean[] exitSeen = new boolean[MAX_EXIT_SENSORS];
            }

            /**
             * Pin level to "detected". The Pololu 5460 is active-low (pin low = object); the Brushland
             * Pin 0 polarity is UNVERIFIED (see IntakeHardware.BallSensors.EXIT_ACTIVE_LOW).
             * @param pinHigh DigitalChannel.getState()
             */
            public static boolean detected(boolean pinHigh, boolean activeLow) {
                return activeLow ? !pinHigh : pinHigh;
            }

            /** Debounced state of the entry beam. */
            private enum Beam { UNKNOWN, CLEAR, BLOCKED }

            private final double entryDebounceSec, entryMinClearSec, entryStuckSec;
            private final double exitDebounceSec, exitMergeWindowSec, driftFixSec;

            private int count = 0;

            // Entry beam.
            private boolean entryAvailable = false;
            private Beam entryState = Beam.UNKNOWN;
            private boolean entryRaw = false;
            private double entryRawSince = Double.NaN;
            private boolean clearStartedReversing = false;
            private boolean entryStuck = false;

            // Exit sensors.
            private final boolean[] exitAvailable = new boolean[MAX_EXIT_SENSORS];
            private final boolean[] exitRaw = new boolean[MAX_EXIT_SENSORS];
            private final double[] exitRawSince = { Double.NaN, Double.NaN, Double.NaN, Double.NaN };
            private final boolean[] exitStable = new boolean[MAX_EXIT_SENSORS];
            private double lastExitSec = Double.NaN;
            private int exitClaimed = 0; // bit i = sensor i already reported the last counted exit

            // Events, for tuning telemetry. Never reset except by resetEvents().
            private int entryEvents, entryReverseEvents, entryIgnoredFull, exitEvents, exitMerged,
                    exitIgnoredClosed, driftFixes;

            /** @throws IllegalArgumentException if c is null or a time is negative or infinite */
            public BallCounter(Config c) {
                if (c == null) throw new IllegalArgumentException("config must not be null");
                entryDebounceSec = BallPassCounter.checkDebounce(c.entryDebounceSec, "entryDebounceSec");
                entryMinClearSec = BallPassCounter.checkDebounce(c.entryMinClearSec, "entryMinClearSec");
                entryStuckSec = BallPassCounter.checkDebounce(c.entryStuckSec, "entryStuckSec");
                exitDebounceSec = BallPassCounter.checkDebounce(c.exitDebounceSec, "exitDebounceSec");
                exitMergeWindowSec = BallPassCounter.checkDebounce(c.exitMergeWindowSec, "exitMergeWindowSec");
                driftFixSec = BallPassCounter.checkDebounce(c.driftFixSec, "driftFixSec");
            }

            /** Entry debounce and minimum clear time both set. */
            public boolean isEntryConfigured() {
                return !Double.isNaN(entryDebounceSec) && !Double.isNaN(entryMinClearSec);
            }

            /** Exit debounce and merge window both set. */
            public boolean isExitConfigured() {
                return !Double.isNaN(exitDebounceSec) && !Double.isNaN(exitMergeWindowSec);
            }

            /**
             * True only when the count can be trusted: entry beam present (last update), entry times
             * set, and the beam is not stuck. False = "unavailable", NOT zero.
             */
            public boolean isCountAvailable() {
                return entryAvailable && isEntryConfigured() && !entryStuck;
            }

            /** Entry beam blocked longer than entryStuckSec (feeds the LED fault state). */
            public boolean isEntryStuck() { return entryStuck; }

            /** Any available exit sensor reads "seen" right now (raw, not debounced). */
            public boolean isAnyExitSeen() {
                for (int i = 0; i < MAX_EXIT_SENSORS; i++) if (exitAvailable[i] && exitRaw[i]) return true;
                return false;
            }

            /** At least one exit sensor was available in the last update. */
            public boolean isAnyExitAvailable() {
                for (boolean a : exitAvailable) if (a) return true;
                return false;
            }

            /**
             * Feeds one loop.
             * @param reversing   the intake is running in reverse (balls go out through the entry)
             * @param entryHold   track the entry beam but never count up (transfer reverse alone)
             * @param exitEnabled gate open / SHOOT: a ball leaving past an exit sensor is a shot
             * @return the count after this loop
             * @throws IllegalArgumentException if r is null or nowSec is not finite
             */
            public int update(double nowSec, Readings r, boolean reversing, boolean entryHold, boolean exitEnabled) {
                BallPassCounter.checkTime(nowSec);
                if (r == null) throw new IllegalArgumentException("readings must not be null");
                updateEntry(nowSec, r.entryAvailable, r.entryBlocked, reversing, entryHold);
                for (int i = 0; i < MAX_EXIT_SENSORS; i++) {
                    updateExit(i, nowSec, r.exitAvailable[i], r.exitSeen[i], exitEnabled);
                }
                return count;
            }

            /** Entry beam step: debounces the beam and counts a ball in (or out while reversing). */
            private void updateEntry(double now, boolean available, boolean blocked, boolean reversing, boolean hold) {
                entryAvailable = available;
                if (!available || !isEntryConfigured()) {
                    // Missing / unset: forget the beam, so a reappearing sensor must read clear first.
                    entryState = Beam.UNKNOWN;
                    entryRawSince = Double.NaN;
                    entryStuck = false;
                    return;
                }
                if (Double.isNaN(entryRawSince) || blocked != entryRaw) {
                    entryRaw = blocked;
                    entryRawSince = now;
                    if (!blocked) clearStartedReversing = reversing;
                }
                double held = now - entryRawSince;
                if (blocked) {
                    if (!Double.isNaN(entryStuckSec) && held > entryStuckSec && count < MAX_BALLS) entryStuck = true;
                    if (entryState == Beam.CLEAR && held >= entryDebounceSec && !entryStuck) {
                        entryState = Beam.BLOCKED;
                        if (!reversing && !hold) {
                            if (count < MAX_BALLS) {
                                count++;
                                entryEvents++;
                            } else {
                                entryIgnoredFull++;
                            }
                        }
                    }
                } else if (held >= entryMinClearSec) {
                    if (entryState == Beam.BLOCKED && !entryStuck && clearStartedReversing) {
                        if (count > 0) count--;
                        entryReverseEvents++;
                    }
                    entryState = Beam.CLEAR;
                    entryStuck = false;
                }
            }

            /** Exit sensor step for sensor i: debounces it and counts a ball out. */
            private void updateExit(int i, double now, boolean available, boolean seen, boolean enabled) {
                exitAvailable[i] = available;
                if (!available) {
                    exitRaw[i] = false;
                    exitRawSince[i] = Double.NaN;
                    exitStable[i] = false;
                    return;
                }
                if (Double.isNaN(exitRawSince[i]) || seen != exitRaw[i]) {
                    exitRaw[i] = seen;
                    exitRawSince[i] = now;
                }
                double held = now - exitRawSince[i];
                if (seen && !Double.isNaN(driftFixSec) && held >= driftFixSec && count == 0) {
                    count = 1;
                    driftFixes++;
                }
                if (!isExitConfigured() || held < exitDebounceSec || seen == exitStable[i]) return;
                exitStable[i] = seen;
                if (seen) return; // rising edge: the ball is still in the robot
                if (!enabled) {
                    exitIgnoredClosed++;
                    return;
                }
                int bit = 1 << i;
                if (!Double.isNaN(lastExitSec) && now - lastExitSec <= exitMergeWindowSec && (exitClaimed & bit) == 0) {
                    exitClaimed |= bit; // same ball seen by another sensor
                    exitMerged++;
                    return;
                }
                if (count > 0) count--;
                exitEvents++;
                lastExitSec = now;
                exitClaimed = bit;
            }

            /** Current ball count. */
            public int getCount() { return count; }

            /** True when the count is at MAX_BALLS. */
            public boolean isFull() { return count >= MAX_BALLS; }

            /** Driver reset: count 0. Sensor states are kept, so a blocked beam does not count again. */
            public void resetCount() {
                count = 0;
                lastExitSec = Double.NaN;
                exitClaimed = 0;
            }

            /** @throws IllegalArgumentException if n is not 0..MAX_BALLS */
            public void setCount(int n) {
                if (n < 0 || n > MAX_BALLS) throw new IllegalArgumentException("count must be 0.." + MAX_BALLS + ", got " + n);
                count = n;
            }

            /** Telemetry: entry passes counted in. */
            public int getEntryEvents() { return entryEvents; }
            /** Telemetry: entry passes counted out while reversing. */
            public int getEntryReverseEvents() { return entryReverseEvents; }
            /** Telemetry: entry passes ignored because the count was full. */
            public int getEntryIgnoredFull() { return entryIgnoredFull; }
            /** Telemetry: exit passes counted out. */
            public int getExitEvents() { return exitEvents; }
            /** Telemetry: exit hits merged into one ball. */
            public int getExitMerged() { return exitMerged; }
            /** Telemetry: exit hits ignored while the gate was closed. */
            public int getExitIgnoredClosed() { return exitIgnoredClosed; }
            /** Telemetry: times an exit sensor held with the count at 0 set it to 1 (drift fix). */
            public int getDriftFixes() { return driftFixes; }

            /** Clears the event counters shown in telemetry (the ball count is kept). */
            public void resetEvents() {
                entryEvents = entryReverseEvents = entryIgnoredFull = exitEvents = exitMerged = exitIgnoredClosed = driftFixes = 0;
            }
        }

        /**
         * Ball gate open/closed decision (Stage E Part 1): pure logic, no hardware, unit-tested on a PC.
         * NOT verified on the robot.
         *
         * - INTAKE: CLOSED immediately.
         * - SHOOT: OPEN once openDelaySec has passed since entering SHOOT AND (if required)
         *   shooterReady is true. Once open it stays open (latched) until INTAKE, even if
         *   shooterReady drops, because closing on a ball could jam it.
         *
         * 12/2026 sequence change: IntakeTransferController no longer takes its gate command from
         * here. It uses a GateLogic built with requireShooterReady = false only to time the SHOOT-entry
         * delay; the gate itself now follows the fire condition (opens with the shot, closes when it
         * ends) under the controller's interlock. This class is unchanged and still unit-tested.
         */
        public static final class GateLogic {

            /** Gate command: open or closed. */
            public enum GateCommand { OPEN, CLOSED }

            private final double openDelaySec;
            private final boolean requireShooterReady;

            private RobotMode lastMode = null;
            private double shootStart = Double.NaN;
            private boolean open = false;

            /**
             * @param openDelaySec        seconds after entering SHOOT before opening (UNVERIFIED; may be 0)
             * @param requireShooterReady if true, also wait for shooterReady
             * @throws IllegalArgumentException if openDelaySec is NaN, infinite or negative
             */
            public GateLogic(double openDelaySec, boolean requireShooterReady) {
                if (Double.isNaN(openDelaySec) || Double.isInfinite(openDelaySec) || openDelaySec < 0) {
                    throw new IllegalArgumentException("openDelaySec must be finite >= 0, got " + openDelaySec);
                }
                this.openDelaySec = openDelaySec;
                this.requireShooterReady = requireShooterReady;
            }

            /**
             * @throws IllegalArgumentException if mode is null or nowSec is not finite
             */
            public GateCommand update(RobotMode mode, double nowSec, boolean shooterReady) {
                if (mode == null) throw new IllegalArgumentException("mode must not be null");
                BallPassCounter.checkTime(nowSec);

                if (mode == RobotMode.INTAKE) {
                    open = false;
                    shootStart = Double.NaN;
                    lastMode = RobotMode.INTAKE;
                    return GateCommand.CLOSED;
                }
                if (lastMode != RobotMode.SHOOT) {
                    shootStart = nowSec;
                    open = false;
                }
                lastMode = RobotMode.SHOOT;
                if (!open && nowSec - shootStart >= openDelaySec && (!requireShooterReady || shooterReady)) {
                    open = true;
                }
                return open ? GateCommand.OPEN : GateCommand.CLOSED;
            }

            /**
             * Manual fire override (Stage F5): latch the gate open now, skipping the delay and shooterReady.
             * Only after an update() in SHOOT; it then stays open until INTAKE, like a normal opening.
             * @return true if the gate is open
             */
            public boolean forceOpen() {
                if (lastMode == RobotMode.SHOOT) open = true;
                return open;
            }

            /** True if the gate is commanded open. */
            public boolean isOpen() { return open; }
            /** Delay before the gate opens, seconds. */
            public double getOpenDelaySec() { return openDelaySec; }
            /** True if the gate waits for the shooter to be ready. */
            public boolean isShooterReadyRequired() { return requireShooterReady; }
        }

        /**
         * Intake + transfer + gate decisions for one loop (Stage E Part 1): pure logic, no hardware,
         * unit-tested on a PC. NOT verified on the robot.
         *
         * Sensor 1 (intake entry) counts balls in both modes (in SHOOT since review Run 4; the count is
         * kept across mode switches and reset only by EMPTIED or resetCount()); sensor 2 (top of
         * magazine) detects empty. A ball is
         * "present" when distance <= threshold (the REV Color Sensor V3 reads 6.0 in when it sees
         * nothing). All thresholds and debounces are UNVERIFIED placeholders; NaN = unset.
         *
         * Ball-count rework: with Config.digitalCounter set (V2TeleOp), "sensor 1" is the digital
         * entry beam counted by BallCounter and "sensor 2" is "any exit sensor sees a ball"; the
         * distance fields are then ignored. Everything else below is the same on both paths.
         *
         * Gate / transfer sequence (mechanical team, 12/2026: the gate cannot hold 4 balls against the
         * intake and the transfer both pushing, so the transfer is limited until the shot):
         * - INTAKE: intake full, transfer LOW (Config.transferLowPower; NaN = stopped), gate CLOSED.
         * - SHOOT, fire condition true: gate OPEN and transfer FULL in the SAME loop, intake full.
         *   Fire condition = fire override held, OR (fire request AND shooter ready-or-not-required AND
         *   the SHOOT-entry gate delay passed). Fire request = the feed button on the manual path
         *   (sensor 2 unset), always true on the automatic path (sensor 2 + emptyDebounceSec set).
         * - SHOOT, fire condition false: gate CLOSED; transfer STOP before the first shot of this SHOOT
         *   session (unchanged behavior), LOW after a shot ("back to the low power"); intake = Right
         *   trigger only (unchanged).
         * - Fire condition ends (button released, flywheel drops below READY, mode switch): gate CLOSED
         *   and transfer back to STOP/LOW in the same loop. A held reverse wins for the motors (transfer
         *   REVERSE, never limited) but does not change the fire condition, so not the gate.
         *
         * HARD INTERLOCK, in ONE place: every Output is built by {@link #out}, which applies
         * {@link #interlockedTransferPower}: the transfer is never above transferLowPower (0 when NaN)
         * unless the gate is commanded OPEN in that same output, and the gate is OPEN only while the
         * fire condition is true in SHOOT with the gate configured (both positions set). Reverse
         * (negative power) is never limited. Gate unconfigured (OPEN_POS NaN or servo missing) = the
         * gate never opens = full transfer never happens (firing blocked until the open position is set).
         *
         * Status priority (first match wins): MANUAL_REVERSE, then per mode (see README).
         * The caller must adopt Output.requestedMode as its mode for the next loop.
         */
        public static final class IntakeTransferController {

            /** Controller status: why the outputs are what they are this loop. */
            public enum Status {
                /**
                 * A reverse button is held (review R5: the count is NOT reset). Intake reverse counts
                 * passes at the entry sensor down (floor 0); transfer reverse alone keeps the count.
                 * The gate keeps following the fire condition (reverse is not part of it).
                 */
                MANUAL_REVERSE,
                /** The sensor this mode needs has a NaN threshold/debounce/reading. Manual only. */
                SENSOR_UNCONFIGURED,
                /** INTAKE, fewer than MAX_BALLS counted: intake runs, transfer LOW. */
                INTAKING,
                /** INTAKE, MAX_BALLS counted: intake stopped; transfer LOW for runOnSec, then stopped. */
                FULL,
                /**
                 * SHOOT, automatic path: fire condition false (shooter not READY, or the gate delay), so
                 * gate CLOSED and transfer STOP/LOW; or the transfer start delay after the gate opened.
                 */
                WAITING_FOR_GATE,
                /**
                 * SHOOT: the fire condition is true but the gate is not configured (OPEN_POS unset or the
                 * servo missing): gate stays CLOSED and the interlock caps the transfer at LOW.
                 * Firing blocked until the open position is set.
                 */
                GATE_UNCONFIGURED,
                /**
                 * SHOOT: firing (gate OPEN, transfer FULL) until sensor 2 reads empty for emptyDebounceSec.
                 * The empty timer only runs after sensor 2 has read "present" at least once this SHOOT
                 * session (review R14, see isTopBallSeen()); until then this status stays and only the
                 * driver can leave SHOOT.
                 */
                WAITING_FOR_EMPTY,
                /** SHOOT: empty confirmed this loop. Count reset; gate CLOSED; requestedMode = INTAKE. */
                EMPTIED,
                /** SHOOT, fire override held (Stage F5): gate OPEN, transfer FULL, intake full, no auto-switch. */
                FIRE_OVERRIDE
            }

            /** Requested transfer level before the interlock; Output.transferLevel is the level after it. */
            public enum TransferLevel {
                /** -transferFullPower (unjam). Never limited by the interlock. */
                REVERSE,
                /** 0. */
                STOP,
                /** transferLowPower (0 when NaN): allowed with the gate closed. */
                LOW,
                /** transferFullPower (0 when NaN): only with the gate commanded OPEN in the same loop. */
                FULL
            }

            /** Configuration. Defaults: unknowns NaN (unset); team-given defaults as stated. */
            public static final class Config {
                /** Sensor 1 "ball present" distance, inches. UNVERIFIED; NaN = unset. */
                public double sensor1ThresholdIn = Double.NaN;
                /** Sensor 2 "ball present" distance, inches. UNVERIFIED; NaN = unset. */
                public double sensor2ThresholdIn = Double.NaN;
                /** Counter debounces, seconds. UNVERIFIED; NaN = unset. */
                public double presentDebounceSec = Double.NaN;
                public double absentDebounceSec = Double.NaN;
                /** Sensor 2 must read empty this long before switching to INTAKE. UNVERIFIED; NaN = unset. */
                public double emptyDebounceSec = Double.NaN;
                /** Transfer keeps running (at LOW) this long after the intake auto-stops. Team default 0, UNVERIFIED. */
                public double runOnSec = 0.0;
                /** Delay after entering SHOOT before the fire condition can be true. 0.0, UNVERIFIED. */
                public double gateOpenDelaySec = 0.0;
                /** The fire condition also needs shooterReady (flywheels at speed). Default false. */
                public boolean requireShooterReady = false;
                /**
                 * true (default): the transfer start delay below applies after the gate opens.
                 * false: no start delay. Either way the interlock never lets the transfer go FULL with
                 * the gate closed (the old "transfer runs without the gate" behavior is gone).
                 */
                public boolean transferWaitsForGate = true;
                /**
                 * Delay from the gate opening to the transfer going FULL, once per SHOOT entry (Stage F).
                 * 0.0 = gate and FULL transfer in the same loop (the 12/2026 sequence), UNVERIFIED.
                 */
                public double transferStartDelaySec = 0.0;
                /**
                 * FULL transfer power 0..1 (firing; reverse uses minus this). NaN = unset = 0.
                 * V2TeleOp: TransferMotor.POWER. UNVERIFIED.
                 */
                public double transferFullPower = Double.NaN;
                /**
                 * LOW transfer power 0..1 while the gate is closed (INTAKE, SHOOT after a shot). NaN = unset
                 * = 0 (stopped, the old behavior). Must be <= transferFullPower when both are set.
                 * V2TeleOp: TransferMotor.INTAKE_TRANSFER_POWER. UNVERIFIED.
                 */
                public double transferLowPower = Double.NaN;
                /**
                 * Ball-count rework: non-null = count with BallCounter from the DIGITAL entry beam and
                 * exit sensors (Inputs.digital); the exit sensors also replace "sensor 2" for the
                 * empty check. The distance fields above are then ignored. null = the original distance
                 * sensors (kept for the controller's unit tests; the robot no longer has them).
                 */
                public BallCounter.Config digitalCounter = null;
            }

            /** One loop's inputs. Fill every field each loop. */
            public static final class Inputs {
                public RobotMode mode = RobotMode.INTAKE;
                public double nowSec = 0.0;
                /** Distances in inches; NaN if the sensor is missing or unreadable. */
                public double sensor1DistIn = Double.NaN;
                public double sensor2DistIn = Double.NaN;
                /** True only if the gate servo is present AND both positions are set (it can OPEN). */
                public boolean gateConfigured = false;
                public boolean shooterReady = false;
                /** Held buttons. */
                public boolean manualIntake = false;
                public boolean intakeReverse = false;
                public boolean transferReverse = false;
                /** Fire button (manual path): with READY and the gate delay, opens the gate + FULL transfer. */
                public boolean feed = false;
                /**
                 * Held manual fire override (Stage F5). In SHOOT: fire condition true regardless of
                 * shooterReady, sensor 2, the gate delay and the transfer start delay. Ignored in INTAKE.
                 * Still goes through the interlock (no gate configured = no full transfer).
                 */
                public boolean fireOverride = false;
                /** Digital sensor states, used only when Config.digitalCounter is set. Default: all missing. */
                public final BallCounter.Readings digital = new BallCounter.Readings();
            }

            /** Controller output for one loop: intake power, transfer, gate, mode, status, count. */
            public static final class Output {
                /** -1, 0 or +1 (Intake.reverse / idle / on). */
                public final double intakePower;
                /** Sign of transferLevel: -1 REVERSE, 0 STOP, +1 LOW or FULL. See transferPower for what is sent. */
                public final int transferDir;
                /** Transfer level AFTER the interlock (FULL only with gate OPEN). */
                public final TransferLevel transferLevel;
                /** Transfer motor power to send, AFTER the interlock (-1..1; 0 when the level's power is NaN). */
                public final double transferPower;
                public final GateCommand gate;
                public final RobotMode requestedMode;
                public final Status status;
                public final int count;
                /** False = the count is "unavailable" (sensor missing / unset / stuck), not zero. */
                public final boolean countAvailable;
                /** The fire condition this loop (for telemetry; the gate may still be CLOSED if unconfigured). */
                public final boolean fireCondition;

                /** Builds one loop's output. Only the controller builds outputs (package-private). */
                Output(double intakePower, TransferLevel transferLevel, double transferPower, GateCommand gate,
                       RobotMode requestedMode, Status status, int count, boolean countAvailable,
                       boolean fireCondition) {
                    this.intakePower = intakePower;
                    this.transferLevel = transferLevel;
                    this.transferDir = transferLevel == TransferLevel.REVERSE ? -1
                            : transferLevel == TransferLevel.STOP ? 0 : 1;
                    this.transferPower = transferPower;
                    this.gate = gate;
                    this.requestedMode = requestedMode;
                    this.status = status;
                    this.count = count;
                    this.countAvailable = countAvailable;
                    this.fireCondition = fireCondition;
                }

                /** Short text for telemetry and test messages. */
                @Override
                public String toString() {
                    return "Output{" + status + ", intake=" + intakePower + ", transfer=" + transferLevel
                            + String.format(Locale.US, " %.2f", transferPower)
                            + ", gate=" + gate + ", fire=" + fireCondition + ", mode=" + requestedMode
                            + ", count=" + count + (countAvailable ? "" : " (unavailable)") + "}";
                }
            }

            private final double t1, t2, emptyDebounceSec, runOnSec;
            private final double transferFullPower, transferLowPower;
            private final boolean requireShooterReady, transferWaitsForGate;
            private final BallPassCounter counter;
            /** Non-null = digital counting (Config.digitalCounter). */
            private final BallCounter ballCounter;
            /** Times the SHOOT-entry delay only (built with requireShooterReady = false). */
            private final GateLogic gateDelay;
            // This loop's sensor verdicts, from whichever counting path is active.
            private boolean entryOk = false, topValid = false, topPresent = false;
            /** This loop's Inputs.gateConfigured, read by the interlock in out(). */
            private boolean gateConfiguredNow = false;

            private RobotMode lastMode = null;
            private double fullSince = Double.NaN;
            private double emptySince = Double.NaN;
            private final double transferStartDelaySec;
            private double gateOpenSince = Double.NaN;
            private boolean startDelayDone = false;
            /** The transfer went FULL in this SHOOT session: when firing ends it goes back to LOW, not STOP. */
            private boolean firedThisSession = false;
            /** Review R14: the empty timer only arms once the top pair has seen a ball this SHOOT session. */
            private boolean topBallSeen = false;
            /** Review R5: set by resetCount(), cleared by EMPTIED. */
            private boolean countResetWarning = false;

            /** @throws IllegalArgumentException if a value is out of range (NaN allowed where "unset" is) */
            public IntakeTransferController(Config c) {
                if (c == null) throw new IllegalArgumentException("config must not be null");
                t1 = checkThreshold(c.sensor1ThresholdIn, "sensor1ThresholdIn");
                t2 = checkThreshold(c.sensor2ThresholdIn, "sensor2ThresholdIn");
                emptyDebounceSec = BallPassCounter.checkDebounce(c.emptyDebounceSec, "emptyDebounceSec");
                if (Double.isNaN(c.runOnSec) || Double.isInfinite(c.runOnSec) || c.runOnSec < 0) {
                    throw new IllegalArgumentException("runOnSec must be finite >= 0, got " + c.runOnSec);
                }
                runOnSec = c.runOnSec;
                if (Double.isNaN(c.transferStartDelaySec) || Double.isInfinite(c.transferStartDelaySec)
                        || c.transferStartDelaySec < 0) {
                    throw new IllegalArgumentException(
                            "transferStartDelaySec must be finite >= 0, got " + c.transferStartDelaySec);
                }
                transferStartDelaySec = c.transferStartDelaySec;
                transferFullPower = checkPower(c.transferFullPower, "transferFullPower");
                transferLowPower = checkPower(c.transferLowPower, "transferLowPower");
                if (!Double.isNaN(transferFullPower) && !Double.isNaN(transferLowPower)
                        && transferLowPower > transferFullPower) {
                    throw new IllegalArgumentException("transferLowPower (" + transferLowPower
                            + ") must be <= transferFullPower (" + transferFullPower + ")");
                }
                requireShooterReady = c.requireShooterReady;
                transferWaitsForGate = c.transferWaitsForGate;
                counter = new BallPassCounter(c.presentDebounceSec, c.absentDebounceSec);
                ballCounter = c.digitalCounter == null ? null : new BallCounter(c.digitalCounter);
                gateDelay = new GateLogic(c.gateOpenDelaySec, false);
            }

            /**
             * THE gate / transfer interlock rule (pure). The transfer may be above lowPower (0 when NaN)
             * only when the gate is commanded OPEN in the same loop. Zero and negative (reverse / unjam)
             * requests are never limited. A NaN request is 0.
             */
            public static double interlockedTransferPower(double requested, GateCommand gate, double lowPower) {
                if (Double.isNaN(requested)) return 0.0;
                if (requested <= 0.0) return requested;
                if (gate == GateCommand.OPEN) return requested;
                double cap = (Double.isNaN(lowPower) || lowPower < 0.0) ? 0.0 : lowPower;
                return Math.min(requested, cap);
            }

            /** LOW power actually used (0 when unset). */
            public double getTransferLowPower() { return Double.isNaN(transferLowPower) ? 0.0 : transferLowPower; }
            /** FULL power actually used (0 when unset). */
            public double getTransferFullPower() { return Double.isNaN(transferFullPower) ? 0.0 : transferFullPower; }

            /**
             * Manual count reset (caller detects the button edge). Sets the count-reset warning
             * ({@link #isCountResetWarning()}) until the next EMPTIED.
             */
            public void resetCount() {
                resetCounter();
                fullSince = Double.NaN;
                countResetWarning = true;
            }

            /** Current ball count from whichever counter is in use. */
            public int getCount() { return ballCounter != null ? ballCounter.getCount() : counter.getCount(); }

            /**
             * Digital counting: false while the count is "unavailable" (entry beam missing, its times
             * unset, or stuck). Distance path: always true (unchanged behavior; it reports
             * SENSOR_UNCONFIGURED instead).
             */
            public boolean isCountAvailable() { return ballCounter == null || ballCounter.isCountAvailable(); }

            /** Digital counting: entry beam stuck (feeds the LED fault). Always false on the distance path. */
            public boolean isEntryStuck() { return ballCounter != null && ballCounter.isEntryStuck(); }

            /** The digital counter (events, sensor states for telemetry), or null on the distance path. */
            public BallCounter getBallCounter() { return ballCounter; }

            /** Resets whichever ball counter is in use. */
            private void resetCounter() {
                if (ballCounter != null) ballCounter.resetCount();
                else counter.reset();
            }

            /** True if the ball counter in use reports full. */
            private boolean isFull() {
                return ballCounter != null ? ballCounter.isFull() : counter.isFull();
            }

            /**
             * Sensor 2 usable this loop, from the inputs (same rule stepCounter() uses afterwards):
             * digital = at least one exit sensor available; distance = threshold and reading finite.
             */
            private boolean topValidFromInputs(Inputs in) {
                if (ballCounter != null) {
                    for (boolean a : in.digital.exitAvailable) if (a) return true;
                    return false;
                }
                return isFinite(t2) && isFinite(in.sensor2DistIn);
            }

            /**
             * Runs this loop's counting step (exactly one per update(), before any decision) and sets
             * entryOk / topValid / topPresent.
             * Distance path: same samples as before (reverse branch: updateReverse with intake reverse,
             * else clearTimers; otherwise update), only moved to one place.
             * Digital path: BallCounter.update; exits count only in SHOOT while the gate is commanded
             * OPEN this loop (12/2026: the override no longer counts with the gate closed, and an
             * unconfigured gate never opens).
             */
            private void stepCounter(Inputs in, double now, RobotMode mode, GateCommand gate) {
                boolean reverse = in.intakeReverse || in.transferReverse;
                if (ballCounter != null) {
                    boolean exitEnabled = mode == RobotMode.SHOOT && gate == GateCommand.OPEN;
                    ballCounter.update(now, in.digital, in.intakeReverse, in.transferReverse && !in.intakeReverse,
                            exitEnabled);
                    entryOk = ballCounter.isCountAvailable();
                    topValid = ballCounter.isAnyExitAvailable();
                    topPresent = ballCounter.isAnyExitSeen();
                    return;
                }
                entryOk = counter.isConfigured() && isFinite(t1) && isFinite(in.sensor1DistIn);
                if (reverse ? in.intakeReverse && entryOk : entryOk) {
                    if (reverse) counter.updateReverse(in.sensor1DistIn <= t1, now);
                    else         counter.update(in.sensor1DistIn <= t1, now);
                } else {
                    counter.clearTimers(); // R4: no sample this loop
                }
                topValid = isFinite(t2) && isFinite(in.sensor2DistIn);
                topPresent = topValid && in.sensor2DistIn <= t2;
            }

            /** Telemetry line while {@link #isCountResetWarning()} is true (review R5). */
            public static final String COUNT_RESET_WARNING = "count reset: balls may still be held, G407";

            /**
             * True after a manual {@link #resetCount()} until the next EMPTIED (review R5): the reset
             * count may be lower than the balls really held (G407). Reverse does not set it.
             */
            public boolean isCountResetWarning() { return countResetWarning; }

            /**
             * True once the top pair has read "ball present" (valid reading <= threshold) in the current
             * SHOOT session, including while waiting for the gate or during the fire override (review
             * R14). Only then can the empty timer arm. Cleared on any mode change and on EMPTIED.
             */
            public boolean isTopBallSeen() { return topBallSeen; }

            /** @throws IllegalArgumentException if in or in.mode is null, or nowSec is not finite */
            public Output update(Inputs in) {
                if (in == null) throw new IllegalArgumentException("inputs must not be null");
                if (in.mode == null) throw new IllegalArgumentException("mode must not be null");
                double now = in.nowSec;
                BallPassCounter.checkTime(now);
                RobotMode mode = in.mode;

                if (mode != lastMode) {
                    fullSince = Double.NaN;
                    emptySince = Double.NaN;
                    resetStartDelay();
                    topBallSeen = false;
                    firedThisSession = false;
                }
                lastMode = mode;
                gateConfiguredNow = in.gateConfigured;

                // ── Fire condition, decided before counting so exits count with this loop's gate ──
                boolean delayDone = gateDelay.update(mode, now, true) == GateCommand.OPEN; // SHOOT-entry delay
                boolean reverse = in.intakeReverse || in.transferReverse;
                boolean autoPath = topValidFromInputs(in) && isFinite(emptyDebounceSec);
                boolean readyOk = !requireShooterReady || in.shooterReady;
                boolean override = mode == RobotMode.SHOOT && in.fireOverride;
                // Reverse is not part of the fire condition: it wins for the motors below, while the gate
                // keeps following the fire condition (reverse power is never limited by the interlock).
                boolean fire = mode == RobotMode.SHOOT
                        && (override || ((autoPath || in.feed) && readyOk && delayDone));
                GateCommand gate = (fire && in.gateConfigured) ? GateCommand.OPEN : GateCommand.CLOSED;
                if (gate == GateCommand.OPEN && Double.isNaN(gateOpenSince)) gateOpenSince = now;

                stepCounter(in, now, mode, gate); // the one counting step of this loop
                if (mode == RobotMode.SHOOT && topPresent) topBallSeen = true;

                // Manual reverse overrides everything, only while held (review R5: no count reset).
                // Intake reverse: a ball pushed back out past the entry sensor counts DOWN (floor 0),
                // in either mode. Transfer reverse alone never changes the count. The gate follows the fire
                // condition (open only while firing); the transfer is REVERSE or STOP, never forward.
                if (reverse) {
                    fullSince = Double.NaN;
                    emptySince = Double.NaN;
                    return out(in.intakeReverse ? -1 : 0,
                            in.transferReverse ? TransferLevel.REVERSE : TransferLevel.STOP,
                            gate, mode, Status.MANUAL_REVERSE, fire);
                }

                if (mode == RobotMode.INTAKE) {
                    if (!entryOk) {
                        boolean m = in.manualIntake;
                        return out(m ? 1 : 0, m ? TransferLevel.LOW : TransferLevel.STOP,
                                GateCommand.CLOSED, mode, Status.SENSOR_UNCONFIGURED, false);
                    }
                    if (!isFull()) {
                        fullSince = Double.NaN;
                        return out(1, TransferLevel.LOW, GateCommand.CLOSED, mode, Status.INTAKING, false);
                    }
                    if (Double.isNaN(fullSince)) fullSince = now;
                    TransferLevel t = (now - fullSince < runOnSec) ? TransferLevel.LOW : TransferLevel.STOP;
                    return out(0, t, GateCommand.CLOSED, mode, Status.FULL, false); // manual intake ignored (G407)
                }

                // SHOOT. Review Run 4: entry-sensor passes count here too (same debounces), so balls taken
                // with Right trigger in SHOOT are counted (G407). Reverse returned above, so no count-up
                // while a reverse is held. Only EMPTIED (below) and resetCount() reset the count.
                int manual = in.manualIntake ? 1 : 0;
                TransferLevel idle = firedThisSession ? TransferLevel.LOW : TransferLevel.STOP;

                // Manual fire override (Stage F5): only while held; manual reverse above still wins.
                // Skips every wait and holds off the automatic EMPTIED switch while held.
                if (override) {
                    startDelayDone = true;
                    emptySince = Double.NaN;
                    return out(1, TransferLevel.FULL, gate, mode, Status.FIRE_OVERRIDE, true);
                }

                if (!autoPath) {
                    // Manual path (sensor 2 unset): fire = feed button + READY + gate delay.
                    emptySince = Double.NaN;
                    return fire
                            ? out(1, firingLevel(gate, now, idle), gate, mode, Status.SENSOR_UNCONFIGURED, true)
                            : out(manual, idle, GateCommand.CLOSED, mode, Status.SENSOR_UNCONFIGURED, false);
                }
                if (!fire) {
                    emptySince = Double.NaN;
                    return out(manual, idle, GateCommand.CLOSED, mode, Status.WAITING_FOR_GATE, false);
                }
                if (gate != GateCommand.OPEN) {
                    // Firing wanted, gate cannot open: the interlock caps FULL at LOW. No empty check.
                    emptySince = Double.NaN;
                    return out(1, TransferLevel.FULL, gate, mode, Status.GATE_UNCONFIGURED, true);
                }
                TransferLevel level = firingLevel(gate, now, idle);
                if (level != TransferLevel.FULL) {
                    emptySince = Double.NaN;
                    return out(1, level, gate, mode, Status.WAITING_FOR_GATE, true); // transfer start delay
                }

                if (topPresent || !topBallSeen) {
                    // Ball at the top, or none seen yet this session (R14: balls may still be on the way).
                    emptySince = Double.NaN;
                } else {
                    if (Double.isNaN(emptySince)) emptySince = now;
                    if (now - emptySince >= emptyDebounceSec) {
                        resetCounter();
                        countResetWarning = false; // R5: the magazine was confirmed empty
                        emptySince = Double.NaN;
                        fullSince = Double.NaN;
                        lastMode = RobotMode.INTAKE;
                        resetStartDelay();
                        topBallSeen = false;
                        firedThisSession = false;
                        gateDelay.update(RobotMode.INTAKE, now, true);
                        return out(0, TransferLevel.STOP, GateCommand.CLOSED, RobotMode.INTAKE, Status.EMPTIED, false);
                    }
                }
                return out(1, TransferLevel.FULL, gate, mode, Status.WAITING_FOR_EMPTY, true);
            }

            /**
             * Transfer level while firing: FULL, except during the transfer start delay after the gate
             * opened (once per SHOOT entry, only when transferWaitsForGate), when it stays at idle.
             * With the gate not OPEN this still asks FULL; the interlock in out() caps it at LOW.
             */
            private TransferLevel firingLevel(GateCommand gate, double now, TransferLevel idle) {
                if (gate != GateCommand.OPEN || !transferWaitsForGate) return TransferLevel.FULL;
                if (!startDelayDone && now - gateOpenSince >= transferStartDelaySec) startDelayDone = true;
                return startDelayDone ? TransferLevel.FULL : idle;
            }

            /** Clears the transfer start delay (gate open time and done flag). */
            private void resetStartDelay() {
                gateOpenSince = Double.NaN;
                startDelayDone = false;
            }

            /**
             * THE ONLY place an Output is built, and so the one gate / transfer interlock:
             * - gate OPEN only if asked AND the fire condition is true AND the gate is configured AND the
             *   mode is (and stays) SHOOT; otherwise CLOSED;
             * - transfer FULL only with that gate OPEN, otherwise capped at LOW;
             * - the power sent goes through interlockedTransferPower (reverse never limited).
             */
            private Output out(double intake, TransferLevel requested, GateCommand gate, RobotMode outMode,
                               Status s, boolean fire) {
                GateCommand g = (gate == GateCommand.OPEN && fire && gateConfiguredNow
                        && lastMode == RobotMode.SHOOT && outMode == RobotMode.SHOOT)
                        ? GateCommand.OPEN : GateCommand.CLOSED;
                TransferLevel level = (requested == TransferLevel.FULL && g != GateCommand.OPEN)
                        ? TransferLevel.LOW : requested;
                double power = interlockedTransferPower(levelPower(level), g, transferLowPower);
                if (level == TransferLevel.FULL) firedThisSession = true;
                return new Output(intake, level, power, g, outMode, s, getCount(), isCountAvailable(), fire);
            }

            /** Motor power for a level, before the interlock. NaN powers give 0. */
            private double levelPower(TransferLevel level) {
                switch (level) {
                    case FULL:    return getTransferFullPower();
                    case LOW:     return getTransferLowPower();
                    case REVERSE: return -getTransferFullPower();
                    default:      return 0.0;
                }
            }

            /** Checks a power: NaN (unset) or 0..1. */
            private static double checkPower(double v, String name) {
                if (!Double.isNaN(v) && (v < 0 || v > 1)) {
                    throw new IllegalArgumentException(name + " must be NaN (unset) or 0..1, got " + v);
                }
                return v;
            }

            /** Checks a threshold: NaN (unset) or finite > 0. */
            private static double checkThreshold(double v, String name) {
                if (!Double.isNaN(v) && (v <= 0 || Double.isInfinite(v))) {
                    throw new IllegalArgumentException(name + " must be NaN (unset) or finite > 0, got " + v);
                }
                return v;
            }

            /** True if v is neither NaN nor infinite. */
            private static boolean isFinite(double v) {
                return !Double.isNaN(v) && !Double.isInfinite(v);
            }
        }

        /**
         * Combines the two ball sensors at one position into one distance (Stage E1): pure logic,
         * unit-tested on a PC. NOT verified on the robot.
         *
         * The result goes into IntakeTransferController.Inputs.sensor1DistIn / sensor2DistIn unchanged,
         * so both sensors at a position share that position's threshold ("present" = distance <= threshold):
         * - ANY: smaller valid distance, so present if at least one sensor sees a ball.
         * - ALL: larger valid distance, so present only if both sensors see a ball.
         * A reading is invalid if it is NaN, infinite or negative (a missing sensor reads NaN).
         * With ignoreInvalid, an invalid sensor falls back to the other one; without it, any invalid
         * reading gives NaN (the controller then reports SENSOR_UNCONFIGURED). Both invalid gives NaN.
         * Single sensor: combine(a, NaN, mode, true) returns exactly a.
         */
        public static final class SensorPairCombiner {

            /** How two "ball present" results combine: ANY sensor or ALL sensors. */
            public enum Mode { ANY, ALL }

            /** Which of the two distance readings were valid. */
            public enum Status {
                /** Both readings valid. */
                BOTH_OK,
                /** Only sensor A valid (B ignored, or result NaN if ignoreInvalid is false). */
                ONLY_A,
                /** Only sensor B valid (A ignored, or result NaN if ignoreInvalid is false). */
                ONLY_B,
                /** Neither reading valid: result NaN. */
                BOTH_INVALID
            }

            /** Combined result: distance in inches (or NaN) and a status. */
            public static final class Result {
                /** Combined distance in inches, or NaN. */
                public final double distIn;
                public final Status status;

                /** Builds a combined result. */
                private Result(double distIn, Status status) {
                    this.distIn = distIn;
                    this.status = status;
                }

                /** distIn <= thresholdIn; false if either is NaN. For telemetry. */
                public boolean present(double thresholdIn) {
                    return !Double.isNaN(distIn) && !Double.isNaN(thresholdIn) && distIn <= thresholdIn;
                }

                /** Short text for telemetry and test messages. */
                @Override
                public String toString() {
                    return "Result{" + status + ", distIn=" + distIn + "}";
                }
            }

            /** Not instantiable: static members only. */
            private SensorPairCombiner() {}

            /** @throws IllegalArgumentException if mode is null */
            public static Result combine(double aIn, double bIn, Mode mode, boolean ignoreInvalid) {
                if (mode == null) throw new IllegalArgumentException("mode must not be null");
                boolean aOk = isValid(aIn);
                boolean bOk = isValid(bIn);
                if (aOk && bOk) {
                    return new Result(mode == Mode.ANY ? Math.min(aIn, bIn) : Math.max(aIn, bIn),
                            Status.BOTH_OK);
                }
                if (aOk) return new Result(ignoreInvalid ? aIn : Double.NaN, Status.ONLY_A);
                if (bOk) return new Result(ignoreInvalid ? bIn : Double.NaN, Status.ONLY_B);
                return new Result(Double.NaN, Status.BOTH_INVALID);
            }

            /** Valid = finite and >= 0. */
            public static boolean isValid(double v) {
                return !Double.isNaN(v) && !Double.isInfinite(v) && v >= 0;
            }
        }

        // ════════════════════════════════════════════════════════════════════════
        // WEDGE LOGIC   (was Utils/WedgeLogic.java)
        // ════════════════════════════════════════════════════════════════════════

        /**
         * V2 flower wedge logic (Stage H): a toggled 2-position mechanism driven by 2 servos facing
         * each other. Pure logic, no hardware, unit-tested on a PC. NOT verified on the robot.
         *
         * No feedback: the wedge state is ASSUMED from the last command. It is UNKNOWN at the start of
         * TeleOp, and nothing is sent until the first toggle after Start.
         *
         * Positions are LOGICAL servo positions (0-1) after each servo's direction is applied (the
         * hardware wrapper mirrors one servo with REVERSE), so LEFT and RIGHT move the same way for
         * the same change (measured 12/20: both +0.500 from UP to DOWN; a horn offset can make the
         * values themselves differ).
         */
        public static final class WedgeLogic {

            /** Not instantiable: static members only. */
            private WedgeLogic() {}

            /** Wedge state, assumed from the last command (UNKNOWN until the first toggle). */
            public enum WedgeState { UP, DOWN, UNKNOWN }

            /**
             * Toggle with edge detection. UNKNOWN until the first press after Start; that press goes
             * to firstPressState, later presses flip UP <-> DOWN.
             */
            public static final class WedgeToggle {

                private final WedgeState firstPressState;
                private WedgeState state = WedgeState.UNKNOWN;
                private boolean last = false;

                /** @param firstPressState UP or DOWN (not UNKNOWN, not null) */
                public WedgeToggle(WedgeState firstPressState) {
                    if (firstPressState == null || firstPressState == WedgeState.UNKNOWN) {
                        throw new IllegalArgumentException("firstPressState must be UP or DOWN");
                    }
                    this.firstPressState = firstPressState;
                }

                /**
                 * Call every loop, also in init_loop with started = false: the button is tracked there,
                 * so a press held through Start does not count.
                 * @return the state after this call
                 */
                public WedgeState update(boolean pressed, boolean started) {
                    boolean edge = pressed && !last;
                    last = pressed;
                    if (started && edge) {
                        if (state == WedgeState.UNKNOWN) state = firstPressState;
                        else state = (state == WedgeState.UP) ? WedgeState.DOWN : WedgeState.UP;
                    }
                    return state;
                }

                /** Current (assumed) wedge state. */
                public WedgeState getState() { return state; }
            }

            /** Wedge status: whether positions are sent this loop, and why not. */
            public enum Status {
                /** State UNKNOWN: nothing is sent. */
                NO_COMMAND_YET,
                /** A position for this state is NaN: nothing is sent. */
                POSITIONS_UNSET,
                /** A position for this state is outside 0-1 or infinite: nothing is sent. */
                POSITIONS_INVALID,
                OK
            }

            /** Positions for both servos, or NaN for both (never just one side). */
            public static final class Output {
                public final WedgeState state;
                public final Status status;
                public final double leftPos;
                public final double rightPos;

                /** Builds one loop's wedge output. */
                Output(WedgeState state, Status status, double leftPos, double rightPos) {
                    this.state = state;
                    this.status = status;
                    this.leftPos = leftPos;
                    this.rightPos = rightPos;
                }

                /** True if the positions should be sent this loop. */
                public boolean shouldSend() { return status == Status.OK; }
            }

            /** @throws IllegalArgumentException if state is null */
            public static Output outputFor(WedgeState state, double leftUp, double leftDown,
                                           double rightUp, double rightDown) {
                if (state == null) throw new IllegalArgumentException("state must not be null");
                if (state == WedgeState.UNKNOWN) {
                    return new Output(state, Status.NO_COMMAND_YET, Double.NaN, Double.NaN);
                }
                double l = (state == WedgeState.UP) ? leftUp : leftDown;
                double r = (state == WedgeState.UP) ? rightUp : rightDown;
                if (Double.isNaN(l) || Double.isNaN(r)) {
                    return new Output(state, Status.POSITIONS_UNSET, Double.NaN, Double.NaN);
                }
                if (!validPosition(l) || !validPosition(r)) {
                    return new Output(state, Status.POSITIONS_INVALID, Double.NaN, Double.NaN);
                }
                return new Output(state, Status.OK, l, r);
            }

            /** Finite and within 0-1. */
            public static boolean validPosition(double p) {
                return !Double.isNaN(p) && !Double.isInfinite(p) && p >= 0.0 && p <= 1.0;
            }

            // ── Tuning helpers (tuning/V2WedgeTuning) ────────────────────────────────

            /**
             * pos + dir * step, clamped to 0-1. NaN pos stays NaN; a step that is not finite and > 0
             * leaves pos unchanged.
             */
            public static double step(double pos, double step, int dir) {
                if (Double.isNaN(pos) || Double.isInfinite(pos)) return Double.NaN;
                if (Double.isNaN(step) || Double.isInfinite(step) || step <= 0 || dir == 0) return pos;
                double v = pos + Math.signum(dir) * step;
                v = Math.round(v * 1e9) / 1e9; // drop floating-point noise from repeated steps
                return Math.max(0.0, Math.min(1.0, v));
            }

            /** Trim + dir * step, clamped to +/- maxTrim (maxTrim must be finite and >= 0, else trim unchanged). */
            public static double stepTrim(double trim, double step, int dir, double maxTrim) {
                if (Double.isNaN(maxTrim) || Double.isInfinite(maxTrim) || maxTrim < 0) return trim;
                if (Double.isNaN(step) || Double.isInfinite(step) || step <= 0 || dir == 0) return trim;
                double v = trim + Math.signum(dir) * step;
                v = Math.round(v * 1e9) / 1e9;
                return Math.max(-maxTrim, Math.min(maxTrim, v));
            }

            /** base + trim, clamped to 0-1, or NaN if base or trim is NaN/infinite. */
            public static double trimmed(double base, double trim) {
                if (Double.isNaN(base) || Double.isInfinite(base) || Double.isNaN(trim) || Double.isInfinite(trim)) {
                    return Double.NaN;
                }
                return Math.max(0.0, Math.min(1.0, base + trim));
            }

            /** Lines to paste into Intake.Wedge (robot/Intake.java). NaN prints as Double.NaN. */
            public static List<String> pasteLines(double leftUp, double leftDown, double rightUp, double rightDown) {
                List<String> out = new ArrayList<>();
                out.add("// robot/Wedge.java:");
                out.add("public static final double LEFT_UP = " + num(leftUp) + ";");
                out.add("public static final double LEFT_DOWN = " + num(leftDown) + ";");
                out.add("public static final double RIGHT_UP = " + num(rightUp) + ";");
                out.add("public static final double RIGHT_DOWN = " + num(rightDown) + ";");
                return out;
            }

            /** Java constant text for a paste line: "Double.NaN" for NaN/infinite, else 3 decimals. */
            static String num(double v) {
                if (Double.isNaN(v) || Double.isInfinite(v)) return "Double.NaN";
                return String.format(Locale.US, "%.3f", v);
            }
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: HARDWARE
    // Hardware wrappers: these talk to the SDK. Compiles; NOT verified on the robot.
    // ════════════════════════════════════════════════════════════════════════

    // ────────────────────────────────────────────────────────────────────────
    // INTAKE HARDWARE   (was robot/IntakeHardware.java)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * V2 intake-path hardware: transfer motor, ball gate servo, digital ball sensors (entry beam + exit sensors).
     * Compiles; NOT verified on hardware. (Intake.java is separate: an unchanged copy.)
     *
     * Merged file (no behavior change): TransferMotor, Gate, BallSensors (Stage E Part 2),
     * each a static nested class. BallSensors extended to 4 sensors in Stage E1, then reworked to digital
     * sensors (entry beam + 1-4 exit sensors) in the ball-count rework.
     */
    public static final class IntakeHardware {

        /** Not instantiable: a holder for the nested classes below. */
        private IntakeHardware() {}

        /**
         * V2 transfer: one motor that moves balls from the intake up to the magazine (Stage E Part 2).
         * Compiles; NOT verified on hardware. Used by teleop/V2TeleOp.
         *
         * Safety:
         * - init() sends power 0 only (no motion, G403).
         * - POWER is NaN until chosen, and NaN means every command sends 0: the transfer cannot run yet.
         * - Gate interlock (mechanical team 12/2026: the gate cannot hold 4 balls against two motors):
         *   robot code commands the transfer ONLY through {@link #apply}, which sends the power that
         *   IntakeTransferController already limited (above INTAKE_TRANSFER_POWER only with the gate
         *   commanded open in the same loop). setDir is package-private, kept for the R12 test only.
         */
        public static final class TransferMotor {

            // ── Config (ALL UNVERIFIED placeholders) ──
            public static final String NAME = "transfer";
            public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;
            /** FULL power magnitude (firing, and reverse), 0..1. NaN = unset = transfer sends 0. */
            public static final double POWER = Double.NaN;
            /**
             * LOW transfer power while the gate is closed (INTAKE, and SHOOT after a shot), 0..1, UNVERIFIED.
             * Low enough that the closed gate holds 4 balls against intake + transfer pushing.
             * NaN = unset = the transfer stays stopped while the gate is closed (the old behavior).
             * Tune AFTER the gate open position, with "Tune: V2 Mechanism Test" (SEQUENCE).
             */
            public static final double INTAKE_TRANSFER_POWER = Double.NaN;

            public static final TransferMotor INSTANCE = new TransferMotor();
            /** Singleton constructor: use INSTANCE. */
            private TransferMotor() {}

            private DcMotor motor;
            private double lastPower = 0.0;

            /**
             * Gets the motor and sends power 0. Throws if the motor is missing from the configuration;
             * the previous OpMode's motor is forgotten first, so after a throw nothing is commanded (R12).
             */
            public void init(HardwareMap hardwareMap) {
                motor = null;
                lastPower = 0.0;
                DcMotor m = hardwareMap.get(DcMotor.class, NAME);
                m.setDirection(DIRECTION);
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setPower(0);
                motor = m;
                lastPower = 0.0;
            }

            /**
             * Sends the transfer power the controller decided this loop (already interlocked with the gate,
             * see IntakeTransferController). NaN = 0; clamped to -1..1. Does nothing before init().
             * @throws IllegalArgumentException if o is null
             */
            public void apply(IntakeTransferController.Output o) {
                if (o == null) throw new IllegalArgumentException("output must not be null");
                send(o.transferPower);
            }

            /**
             * Package-private (gate interlock): NOT for robot code, which must use {@link #apply}. Kept for
             * the R12 singleton test. @param dir -1 (reverse), 0 (stop) or +1 (forward). Does nothing before init().
             */
            void setDir(int dir) {
                double p = powerFor(dir, POWER);
                if (motor == null) return;
                motor.setPower(p);
                lastPower = p;
            }

            /** Stop: sends power 0 to the transfer. */
            public void stop() {
                setDir(0);
            }

            /** Sends p (NaN = 0, clamped to -1..1). Does nothing before init(). */
            private void send(double p) {
                double v = Double.isNaN(p) ? 0.0 : Math.max(-1.0, Math.min(1.0, p));
                if (motor == null) return;
                motor.setPower(v);
                lastPower = v;
            }

            /** Last power: the power last sent to the transfer. */
            public double getLastPower() { return lastPower; }

            /** Power set: true once POWER is chosen (not NaN). */
            public static boolean isPowerSet() { return !Double.isNaN(POWER); }

            /**
             * Pure: dir * power, or 0 if power is NaN (unset) or dir is 0.
             * @throws IllegalArgumentException if dir is not -1/0/+1, or power is not NaN and not in [0, 1]
             */
            public static double powerFor(int dir, double power) {
                if (dir < -1 || dir > 1) throw new IllegalArgumentException("dir must be -1, 0 or +1, got " + dir);
                if (Double.isNaN(power)) return 0.0;
                if (power < 0 || power > 1) throw new IllegalArgumentException("power must be 0..1 or NaN, got " + power);
                return dir * power;
            }
        }

        /**
         * V2 ball gate: one Axon servo in POSITIONAL mode that blocks balls (Stage E Part 2). Compiles;
         * NOT verified on hardware. Used by teleop/V2TeleOp.
         *
         * Safety:
         * - init() sends NO position command (G403). The first command is sent by the OpMode after Start.
         * - CLOSED_POS is 0.0 (team, servos zeroed 12/16). OPEN_POS is NaN until measured: while it is
         *   NaN the gate can only be commanded CLOSED, so the controller never opens it and never runs
         *   the transfer at full power (firing blocked until the open position is set).
         * - Robot code commands the gate ONLY through {@link #apply} (the controller's interlocked output).
         * - PWM range is NOT set in code (SDK default for a Servo). See robot/README.md.
         * (AUTO init may pre-position the gate under R103.B; that is a later Autonomous stage.)
         */
        public static final class Gate {

            // ── Config (ALL UNVERIFIED placeholders) ──
            public static final String NAME = "gate";
            /** UNVERIFIED; NaN = unset = the gate never opens (firing blocked). Find with "Tune: V2 Mechanism Test". */
            public static final double OPEN_POS = Double.NaN;
            /** closed = 0 per team, servos zeroed 12/16. */
            public static final double CLOSED_POS = 0.0;

            public static final Gate INSTANCE = new Gate();
            /** Singleton constructor: use INSTANCE. */
            private Gate() {}

            private Servo servo;
            private GateCommand lastSent = null;

            /** Gets the servo. Sends no command. Throws if the servo is missing from the configuration. */
            public void init(HardwareMap hardwareMap) {
                servo = null;
                lastSent = null;
                servo = hardwareMap.get(Servo.class, NAME);
            }

            /** True if the servo was found and both positions are set (not NaN): the gate can OPEN. */
            public boolean isConfigured() {
                return servo != null && !Double.isNaN(OPEN_POS) && !Double.isNaN(CLOSED_POS);
            }

            /** True if the servo was found and CLOSED_POS is set: the gate can be held closed. */
            public boolean canClose() {
                return servo != null && !Double.isNaN(CLOSED_POS);
            }

            /**
             * Sends the gate command the controller decided this loop (already interlocked with the
             * transfer, see IntakeTransferController). Does nothing before init().
             * @throws IllegalArgumentException if o is null
             */
            public void apply(IntakeTransferController.Output o) {
                if (o == null) throw new IllegalArgumentException("output must not be null");
                command(o.gate);
            }

            /** Sends the position only when the command changes. Sends nothing if that position is unset. */
            private void command(GateCommand cmd) {
                if (cmd == null) throw new IllegalArgumentException("cmd must not be null");
                if (servo == null || cmd == lastSent) return;
                double p = positionFor(cmd, OPEN_POS, CLOSED_POS);
                if (Double.isNaN(p)) return;
                servo.setPosition(p);
                lastSent = cmd;
            }

            /** The last command actually sent, or null if none yet. */
            public GateCommand getLastCommand() { return lastSent; }

            /**
             * Pure: the servo position for cmd. CLOSED needs only closedPos (NaN if it is NaN), so the gate
             * can be held closed before the open position is measured. OPEN needs BOTH positions (NaN if
             * either is NaN): never open a gate that could not then be closed again.
             * @throws IllegalArgumentException if cmd is null
             */
            public static double positionFor(GateCommand cmd, double openPos, double closedPos) {
                if (cmd == null) throw new IllegalArgumentException("cmd must not be null");
                if (cmd == GateCommand.CLOSED) return closedPos;
                if (Double.isNaN(openPos) || Double.isNaN(closedPos)) return Double.NaN;
                return openPos;
            }
        }

        /**
         * V2 ball sensors, DIGITAL only (ball-count rework, Luke's intake). Compiles; NOT verified on hardware.
         * The four REV Color Sensor V3 are removed.
         *
         * - Entry: one Pololu Digital Distance Sensor v2, 5 cm (item 5460), configured as a Digital
         *   Device named ENTRY_NAME. ACTIVE-LOW: pin low = object within 5 cm.
         * - Exit: 1 to 4 Brushland Labs Color Rangefinders at the top of the magazine, each configured as
         *   a Digital Device (EXIT_NAMES) on the channel wired to the sensor's Pin 0 ("ball present").
         *   They are set up once over I2C with "Tune: V2 Exit Sensor Setup", then moved to a digital port.
         *
         * Runtime reads are DigitalChannel.getState() only (no I2C in the loop): one digital read per
         * present device, served from the hub's bulk read when bulk caching is on. Each device is fetched
         * in its own try/catch: a missing one is skipped (reported "missing"), never thrown.
         * init() sets each channel to INPUT (a pin direction, not an actuator command).
         * The counting itself is Intake.IntakeLogic.BallCounter.
         */
        public static final class BallSensors {

            // ── Config (ALL UNVERIFIED placeholders) ──
            public static final String ENTRY_NAME = "entryBeam";
            /** Exit sensor names, index 0..3. Fit 1 to 4; how many is UNVERIFIED (missing ones are skipped). */
            public static final String[] EXIT_NAMES = { "exitSensor1", "exitSensor2", "exitSensor3", "exitSensor4" };
            public static final int EXIT_COUNT = EXIT_NAMES.length;
            /** Pololu 5460: pin low = object within 5 cm (product description, as given by the team). */
            public static final boolean ENTRY_ACTIVE_LOW = true;
            /** Brushland Pin 0 polarity. UNVERIFIED: check with "Tune: V2 Ball Sensors" (ball at the sensor = DETECTED). */
            public static final boolean EXIT_ACTIVE_LOW = false;

            /** Which channel of a REV digital port is Pin 0 of a Brushland sensor. */
            public enum Pin0Channel { UNVERIFIED, EVEN, ODD }
            /**
             * The ONE place to record which channel of a digital port carries Pin 0 (the SDK binds a name to
             * a channel in Configure Robot, so code cannot pick the channel). "Tune: V2 Config Check" and
             * "Tune: V2 Ball Sensors" compare each exitSensorN's channel with this and warn on a mismatch.
             * UNVERIFIED: find it by waving a ball in front of a configured sensor (see tuning/README).
             */
            public static final Pin0Channel EXIT_PIN0_CHANNEL = Pin0Channel.UNVERIFIED;

            // Counting times, seconds (ALL UNVERIFIED; NaN = that rule does nothing, see BallCounter).
            public static final double ENTRY_DEBOUNCE_SEC     = Double.NaN;
            public static final double ENTRY_MIN_CLEAR_SEC    = Double.NaN;
            public static final double ENTRY_STUCK_SEC        = Double.NaN;
            public static final double EXIT_DEBOUNCE_SEC      = Double.NaN;
            public static final double EXIT_MERGE_WINDOW_SEC  = Double.NaN;
            public static final double DRIFT_FIX_SEC          = Double.NaN;

            /** A BallCounter config from the constants above (TeleOp and tuning share it). */
            public static BallCounter.Config counterConfig() {
                BallCounter.Config c = new BallCounter.Config();
                c.entryDebounceSec = ENTRY_DEBOUNCE_SEC;
                c.entryMinClearSec = ENTRY_MIN_CLEAR_SEC;
                c.entryStuckSec = ENTRY_STUCK_SEC;
                c.exitDebounceSec = EXIT_DEBOUNCE_SEC;
                c.exitMergeWindowSec = EXIT_MERGE_WINDOW_SEC;
                c.driftFixSec = DRIFT_FIX_SEC;
                return c;
            }

            public static final BallSensors INSTANCE = new BallSensors();
            /** Singleton constructor: use INSTANCE. */
            private BallSensors() {}

            private DigitalChannel entry;
            private String entryError = "";
            private boolean entryPinHigh = true;
            private final DigitalChannel[] exits = new DigitalChannel[EXIT_COUNT];
            private final String[] exitErrors = { "", "", "", "" };
            private final boolean[] exitPinHigh = new boolean[EXIT_COUNT];

            /** Gets each device separately; never throws for a missing one. Sends no actuator command. */
            public void init(HardwareMap hardwareMap) {
                entry = null;
                entryError = "";
                entryPinHigh = true;
                try {
                    entry = input(hardwareMap.get(DigitalChannel.class, ENTRY_NAME));
                } catch (RuntimeException e) {
                    entryError = String.valueOf(e.getMessage());
                }
                for (int i = 0; i < EXIT_COUNT; i++) {
                    exits[i] = null;
                    exitErrors[i] = "";
                    exitPinHigh[i] = false;
                    try {
                        exits[i] = input(hardwareMap.get(DigitalChannel.class, EXIT_NAMES[i]));
                    } catch (RuntimeException e) {
                        exitErrors[i] = String.valueOf(e.getMessage());
                    }
                }
            }

            /** Input mode: sets a digital channel to INPUT and returns it. */
            private static DigitalChannel input(DigitalChannel c) {
                c.setMode(DigitalChannel.Mode.INPUT);
                return c;
            }

            /** Reads every present channel once (getState only; no I2C). A failed read marks that device missing. */
            public void update() {
                if (entry != null) {
                    try {
                        entryPinHigh = entry.getState();
                    } catch (RuntimeException e) {
                        entry = null;
                        entryError = "read failed: " + e.getMessage();
                    }
                }
                for (int i = 0; i < EXIT_COUNT; i++) {
                    if (exits[i] == null) continue;
                    try {
                        exitPinHigh[i] = exits[i].getState();
                    } catch (RuntimeException e) {
                        exits[i] = null;
                        exitErrors[i] = "read failed: " + e.getMessage();
                    }
                }
            }

            /** Copies the last update() into r as decoded "detected" states; missing devices are unavailable. */
            public void fill(BallCounter.Readings r) {
                r.entryAvailable = entry != null;
                r.entryBlocked = entry != null && BallCounter.detected(entryPinHigh, ENTRY_ACTIVE_LOW);
                for (int i = 0; i < BallCounter.MAX_EXIT_SENSORS; i++) {
                    boolean ok = i < EXIT_COUNT && exits[i] != null;
                    r.exitAvailable[i] = ok;
                    r.exitSeen[i] = ok && BallCounter.detected(exitPinHigh[i], EXIT_ACTIVE_LOW);
                }
            }

            /** Entry present: true if the entry beam was found in the config. */
            public boolean isEntryPresent() { return entry != null; }
            /** Entry error: why the entry beam is missing, or empty. */
            public String getEntryError() { return entryError; }
            /** Raw pin level of the entry beam (true = high = clear on the active-low Pololu). */
            public boolean getEntryPinHigh() { return entryPinHigh; }
            /** Entry connection: the entry beam's connection info, or empty. */
            public String getEntryConnectionInfo() { return info(entry); }

            /** Exit present: true if exit sensor i was found in the config. */
            public boolean isExitPresent(int i) { return exits[check(i)] != null; }
            /** Exit error: why exit sensor i is missing, or empty. */
            public String getExitError(int i) { return exitErrors[check(i)]; }
            /** Exit pin: raw pin level of exit sensor i. */
            public boolean getExitPinHigh(int i) { return exitPinHigh[check(i)]; }
            /** Exit connection: exit sensor i's connection info, or empty. */
            public String getExitConnectionInfo(int i) { return info(exits[check(i)]); }

            /** How many exit sensors were found. */
            public int exitsFound() {
                int n = 0;
                for (DigitalChannel c : exits) if (c != null) n++;
                return n;
            }

            /** Connection info: the channel's connection text, or "" if missing or unreadable. */
            private static String info(DigitalChannel c) {
                if (c == null) return "";
                try {
                    return c.getConnectionInfo();
                } catch (RuntimeException e) {
                    return "?";
                }
            }

            /**
             * Pure: compares the channel in a DigitalChannel's connection info ("...; digital port N", SDK
             * 12.0 DigitalChannelImpl) with the expected Pin 0 channel parity. For telemetry.
             */
            public static String pin0ChannelCheck(String connectionInfo, Pin0Channel expected) {
                int ch = BringUpLogic.digitalChannel(connectionInfo);
                if (ch < 0) return "channel unknown";
                if (expected == null || expected == Pin0Channel.UNVERIFIED) {
                    return "channel " + ch + " (EXIT_PIN0_CHANNEL UNVERIFIED)";
                }
                boolean odd = ch % 2 == 1;
                return odd == (expected == Pin0Channel.ODD)
                        ? "channel " + ch + " = Pin 0 (" + expected + ")"
                        : "channel " + ch + " is NOT Pin 0 (expected " + expected + "): move it to the other channel of this port in Configure Robot";
            }

            /** Index check: returns i, or throws if it is not a valid exit sensor index. */
            private static int check(int i) {
                if (i < 0 || i >= EXIT_COUNT) throw new IllegalArgumentException("exit sensor index must be 0-" + (EXIT_COUNT - 1) + ", got " + i);
                return i;
            }
        }
    }

    // ────────────────────────────────────────────────────────────────────────
    // WEDGE   (was robot/Wedge.java)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * V2 flower wedge (Stage H): 2 servos facing each other, driven in opposite directions
     * (mirrored with DIRECTIONS), 2 positions (UP, DOWN). Compiles; NOT verified on hardware.
     *
     * - init() sends NO position (G403). It throws if either servo is missing; callers wrap it in
     *   try/catch. Both servos or neither: one side alone could twist or stall the mechanism.
     * - UP / DOWN positions measured on the robot 12/20 (see the constants). Nothing is sent until
     *   the first command after Start; a NaN position would still mean "send nothing".
     * - No feedback: the state is assumed from the last command (see Intake.IntakeLogic.WedgeLogic).
     * - TREATED AS LINKED (both servos move one part) until the mech team says otherwise.
     */
    public static final class Wedge {

        // ── Hardware config (ALL UNVERIFIED placeholders; must match the V2 robot config) ──
        public static final String LEFT_NAME = "wedgeLeft";
        public static final String RIGHT_NAME = "wedgeRight";
        /** Mirrored: the servos face each other, so one is REVERSE. UNVERIFIED. */
        public static final Servo.Direction LEFT_DIRECTION = Servo.Direction.FORWARD;
        public static final Servo.Direction RIGHT_DIRECTION = Servo.Direction.REVERSE;

        // ── Logical positions 0-1, after DIRECTION (NaN = unset = send nothing) ──
        // MEASURED on the robot 12/20 as RAW servo values (bare test OpMode, both servos FORWARD):
        //   wedgeLeft  UP 0.200, DOWN 0.700      wedgeRight UP 0.600, DOWN 0.100
        // UP = stowed (inside the starting size), DOWN = deployed.
        // LEFT is FORWARD, so logical = raw. RIGHT is REVERSE, and the SDK's ServoImpl sends
        // 1 - logical for a REVERSE servo, so logical = 1 - raw (1 - 0.600 = 0.400, 1 - 0.100 = 0.900).
        // A servo or horn change means these must be re-measured. Checked by WedgeTest.
        public static final double LEFT_UP = 0.200;
        public static final double LEFT_DOWN = 0.700;
        public static final double RIGHT_UP = 0.400;
        public static final double RIGHT_DOWN = 0.900;

        /**
         * State the first toggle after Start goes to: DOWN = deployed. The wedge starts the match
         * UP (stowed, inside the starting size limit, R102; team 12/20).
         */
        public static final WedgeState FIRST_PRESS_STATE = WedgeState.DOWN;

        public static final Wedge INSTANCE = new Wedge();
        /** Singleton constructor: use INSTANCE. */
        private Wedge() {}

        private Servo left, right;
        private double lastLeft = Double.NaN, lastRight = Double.NaN;

        /** Gets both servos and sets their directions (configuration only). Sends NO position. Throws if one is missing. */
        public void init(HardwareMap hardwareMap) {
            left = null;
            right = null;
            lastLeft = Double.NaN;
            lastRight = Double.NaN;
            Servo l = hardwareMap.get(Servo.class, LEFT_NAME);
            Servo r = hardwareMap.get(Servo.class, RIGHT_NAME);
            l.setDirection(LEFT_DIRECTION);
            r.setDirection(RIGHT_DIRECTION);
            left = l;
            right = r;
        }

        /** True if both servos were found. */
        public boolean isPresent() { return left != null && right != null; }

        /** True if both servos were found and all four positions are valid. */
        public boolean isConfigured() {
            return isPresent() && positionsSet();
        }

        /** Pure: all four position constants valid (0-1). */
        public static boolean positionsSet() {
            return WedgeLogic.outputFor(WedgeState.UP, LEFT_UP, LEFT_DOWN, RIGHT_UP, RIGHT_DOWN).shouldSend()
                    && WedgeLogic.outputFor(WedgeState.DOWN, LEFT_UP, LEFT_DOWN, RIGHT_UP, RIGHT_DOWN).shouldSend();
        }

        /** Pure: the output for a state using the constants above. */
        public static WedgeLogic.Output outputFor(WedgeState state) {
            return WedgeLogic.outputFor(state, LEFT_UP, LEFT_DOWN, RIGHT_UP, RIGHT_DOWN);
        }

        /** Sends the output's positions if its status is OK. Sends nothing otherwise. */
        public void command(WedgeLogic.Output out) {
            if (out == null || !out.shouldSend()) return;
            setPositions(out.leftPos, out.rightPos);
        }

        /**
         * Sends both positions (logical, 0-1) only when they change. Sends nothing if a servo is
         * missing or either position is invalid. Also used by tuning/V2WedgeTuning.
         */
        public void setPositions(double leftPos, double rightPos) {
            if (!isPresent() || !WedgeLogic.validPosition(leftPos) || !WedgeLogic.validPosition(rightPos)) return;
            if (leftPos == lastLeft && rightPos == lastRight) return;
            left.setPosition(leftPos);
            right.setPosition(rightPos);
            lastLeft = leftPos;
            lastRight = rightPos;
        }

        /** Last position sent to the left / right servo, NaN if none yet. */
        public double getLastLeft() { return lastLeft; }
        /** Last right: last position sent to the right servo, NaN if none yet. */
        public double getLastRight() { return lastRight; }
    }

    // ────────────────────────────────────────────────────────────────────────
    // OLD DECODE INTAKE MOTOR   (was the body of robot/Intake.java, unchanged)
    // ────────────────────────────────────────────────────────────────────────


    public static final Intake INSTANCE = new Intake();
    /** Singleton constructor: use INSTANCE. */
    private Intake() {}

    private static final double POWER_ON      =  1.0;
    private static final double POWER_OFF     =  0.0;
    private static final double POWER_REVERSE = -1.0;

    private DcMotor intakeMotor;

    /** Init: gets the intake motor, sends power 0 (no motion) and sets RUN_WITHOUT_ENCODER. */
    public void init(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        // IMPORTANT: Ensure motor starts at 0 power to prevent accidental movement on init.
        intakeMotor.setPower(0);
        // Using RUN_WITHOUT_ENCODER as precise positioning isn't needed for intake rollers.
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** On: intake at POWER_ON. Does nothing before init(). */
    public void on() {
        if (intakeMotor != null) intakeMotor.setPower(POWER_ON);
    }

    /** Idle: intake at POWER_OFF (0). Does nothing before init(). */
    public void idle() {
        if (intakeMotor != null) intakeMotor.setPower(POWER_OFF);
    }

    /** Reverse: intake at POWER_REVERSE. Does nothing before init(). */
    public void reverse() {
        if (intakeMotor != null) intakeMotor.setPower(POWER_REVERSE);
    }
}
