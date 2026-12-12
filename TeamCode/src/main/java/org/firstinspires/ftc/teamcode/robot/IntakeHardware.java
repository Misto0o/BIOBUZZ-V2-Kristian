package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.BallCounter;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.GateLogic.GateCommand;

/**
 * V2 intake-path hardware: transfer motor, ball gate servo, digital ball sensors (entry beam + exit sensors).
 * Compiles; NOT verified on hardware. (Intake.java is separate: an unchanged copy.)
 *
 * Merged file (no behavior change): TransferMotor, Gate, BallSensors (Stage E Part 2),
 * each a static nested class. BallSensors extended to 4 sensors in Stage E1, then reworked to digital
 * sensors (entry beam + 1-4 exit sensors) in the ball-count rework.
 */
public final class IntakeHardware {

    private IntakeHardware() {}

    /**
     * V2 transfer: one motor that moves balls from the intake up to the magazine (Stage E Part 2).
     * Compiles; NOT verified on hardware. Used by teleop/V2TeleOp.
     *
     * Safety:
     * - init() sends power 0 only (no motion, G403).
     * - POWER is NaN until chosen, and NaN means every command sends 0: the transfer cannot run yet.
     */
    public static final class TransferMotor {

        // ── Config (ALL UNVERIFIED placeholders) ──
        public static final String NAME = "transfer";
        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;
        /** Power magnitude for dir = +/-1, 0..1. NaN = unset = transfer sends 0. */
        public static final double POWER = Double.NaN;

        public static final TransferMotor INSTANCE = new TransferMotor();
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

        /** @param dir -1 (reverse), 0 (stop) or +1 (forward). Does nothing before init(). */
        public void setDir(int dir) {
            double p = powerFor(dir, POWER);
            if (motor == null) return;
            motor.setPower(p);
            lastPower = p;
        }

        public void stop() {
            setDir(0);
        }

        public double getLastPower() { return lastPower; }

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
     * V2 ball gate: one servo that blocks balls (Stage E Part 2). Compiles; NOT verified on hardware.
     * Used by teleop/V2TeleOp.
     *
     * Safety:
     * - init() sends NO position command (G403). The first command is sent by the OpMode after Start.
     * - OPEN_POS / CLOSED_POS are NaN until measured; if either is NaN, command() sends nothing.
     * (AUTO init may pre-position the gate under R103.B; that is a later Autonomous stage.)
     */
    public static final class Gate {

        // ── Config (ALL UNVERIFIED placeholders) ──
        public static final String NAME = "gate";
        public static final double OPEN_POS = Double.NaN;
        public static final double CLOSED_POS = Double.NaN;

        public static final Gate INSTANCE = new Gate();
        private Gate() {}

        private Servo servo;
        private GateCommand lastSent = null;

        /** Gets the servo. Sends no command. Throws if the servo is missing from the configuration. */
        public void init(HardwareMap hardwareMap) {
            servo = null;
            lastSent = null;
            servo = hardwareMap.get(Servo.class, NAME);
        }

        /** True if the servo was found and both positions are set (not NaN). */
        public boolean isConfigured() {
            return servo != null && !Double.isNaN(OPEN_POS) && !Double.isNaN(CLOSED_POS);
        }

        /** Sends the position only when the command changes. Sends nothing if not configured. */
        public void command(GateCommand cmd) {
            if (cmd == null) throw new IllegalArgumentException("cmd must not be null");
            if (!isConfigured() || cmd == lastSent) return;
            servo.setPosition(positionFor(cmd, OPEN_POS, CLOSED_POS));
            lastSent = cmd;
        }

        /** The last command actually sent, or null if none yet. */
        public GateCommand getLastCommand() { return lastSent; }

        /**
         * Pure: the servo position for cmd, or NaN if either position is NaN.
         * @throws IllegalArgumentException if cmd is null
         */
        public static double positionFor(GateCommand cmd, double openPos, double closedPos) {
            if (cmd == null) throw new IllegalArgumentException("cmd must not be null");
            if (Double.isNaN(openPos) || Double.isNaN(closedPos)) return Double.NaN;
            return cmd == GateCommand.OPEN ? openPos : closedPos;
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
     * The counting itself is Utils/IntakeLogic.BallCounter.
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

        public boolean isEntryPresent() { return entry != null; }
        public String getEntryError() { return entryError; }
        /** Raw pin level of the entry beam (true = high = clear on the active-low Pololu). */
        public boolean getEntryPinHigh() { return entryPinHigh; }
        public String getEntryConnectionInfo() { return info(entry); }

        public boolean isExitPresent(int i) { return exits[check(i)] != null; }
        public String getExitError(int i) { return exitErrors[check(i)]; }
        public boolean getExitPinHigh(int i) { return exitPinHigh[check(i)]; }
        public String getExitConnectionInfo(int i) { return info(exits[check(i)]); }

        /** How many exit sensors were found. */
        public int exitsFound() {
            int n = 0;
            for (DigitalChannel c : exits) if (c != null) n++;
            return n;
        }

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

        private static int check(int i) {
            if (i < 0 || i >= EXIT_COUNT) throw new IllegalArgumentException("exit sensor index must be 0-" + (EXIT_COUNT - 1) + ", got " + i);
            return i;
        }
    }
}
