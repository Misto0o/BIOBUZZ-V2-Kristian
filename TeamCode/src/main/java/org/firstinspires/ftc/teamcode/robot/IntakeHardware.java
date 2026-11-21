package org.firstinspires.ftc.teamcode.robot;

import android.graphics.Color;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.SensorPairCombiner;

/**
 * V2 intake-path hardware: transfer motor, ball gate servo, four ball sensors.
 * Compiles; NOT verified on hardware. (Intake.java is separate: an unchanged copy.)
 *
 * Merged file (no behavior change): TransferMotor, Gate, BallSensors (Stage E Part 2),
 * each a static nested class. BallSensors extended to 4 sensors in Stage E1.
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
     * V2 ball sensors: four REV Color Sensor V3 (Stage E Part 2, 4 sensors in Stage E1).
     * Compiles; NOT verified on hardware.
     *
     * Two sensors (A, B) at the intake entry (count balls) and two at the top of the magazine
     * (detect empty). Each sensor is fetched in its own try/catch: a missing sensor just reads NaN
     * and never disables the others. This class only reads distances; the two readings per position
     * are combined by Utils/IntakeLogic.SensorPairCombiner, and "ball present" is decided by
     * Utils/IntakeLogic.IntakeTransferController using the per-position thresholds below.
     * Each V3 has the same fixed I2C address, so each needs its own I2C bus (see README).
     */
    public static final class BallSensors {

        /** Sensor indexes. */
        public static final int ENTRY_A = 0, ENTRY_B = 1, TOP_A = 2, TOP_B = 3;
        public static final int COUNT = 4;

        // ── Config (ALL UNVERIFIED placeholders) ──
        public static final String SENSOR1_NAME  = "intakeColorSensor";    // entry A (existing name)
        public static final String SENSOR1B_NAME = "intakeColorSensor2";   // entry B
        public static final String SENSOR2_NAME  = "magazineColorSensor";  // top A (existing name)
        public static final String SENSOR2B_NAME = "magazineColorSensor2"; // top B
        /** Config names by index (ENTRY_A, ENTRY_B, TOP_A, TOP_B). */
        public static final String[] NAMES = { SENSOR1_NAME, SENSOR1B_NAME, SENSOR2_NAME, SENSOR2B_NAME };
        /** "Ball present" when combined distance <= threshold, inches. Shared by both sensors of a position. NaN = unset. */
        public static final double SENSOR1_THRESHOLD_IN = Double.NaN; // intake entry pair
        public static final double SENSOR2_THRESHOLD_IN = Double.NaN; // magazine top pair
        /** Sensor gain. NaN = never call setGain (sensor keeps its default). Old robot used 2 (reference only). */
        public static final float GAIN = Float.NaN;
        /** How the two readings per position are combined. Team default ANY, UNVERIFIED. */
        public static final SensorPairCombiner.Mode COMBINE_MODE = SensorPairCombiner.Mode.ANY;
        /** A missing/dead sensor falls back to the other one at its position. UNVERIFIED. */
        public static final boolean IGNORE_INVALID = true;

        public static final BallSensors INSTANCE = new BallSensors();
        private BallSensors() {}

        private final RevColorSensorV3[] sensors = new RevColorSensorV3[COUNT];
        private final String[] errors = { "", "", "", "" };
        private final double[] distIn = { Double.NaN, Double.NaN, Double.NaN, Double.NaN };

        /** Gets each sensor separately; never throws for a missing sensor. Sends no actuator command. */
        public void init(HardwareMap hardwareMap) {
            for (int i = 0; i < COUNT; i++) {
                sensors[i] = null;
                errors[i] = "";
                distIn[i] = Double.NaN;
                try {
                    sensors[i] = hardwareMap.get(RevColorSensorV3.class, NAMES[i]);
                } catch (RuntimeException e) {
                    errors[i] = String.valueOf(e.getMessage());
                }
            }
            if (!Float.isNaN(GAIN)) {
                for (RevColorSensorV3 s : sensors) {
                    if (s != null) s.setGain(GAIN);
                }
            }
        }

        /** Reads distance only, once per loop (one I2C read per present sensor). */
        public void update() {
            for (int i = 0; i < COUNT; i++) {
                distIn[i] = sensors[i] == null ? Double.NaN : sensors[i].getDistance(DistanceUnit.INCH);
            }
        }

        /** Last distance from sensor i in inches, NaN if missing. */
        public double getDistanceIn(int i) { return distIn[check(i)]; }
        public boolean isPresent(int i) { return sensors[check(i)] != null; }
        public String getError(int i) { return errors[check(i)]; }

        /** Intake entry pair combined with COMBINE_MODE / IGNORE_INVALID. */
        public SensorPairCombiner.Result getEntry() {
            return SensorPairCombiner.combine(distIn[ENTRY_A], distIn[ENTRY_B], COMBINE_MODE, IGNORE_INVALID);
        }

        /** Magazine top pair combined with COMBINE_MODE / IGNORE_INVALID. */
        public SensorPairCombiner.Result getTop() {
            return SensorPairCombiner.combine(distIn[TOP_A], distIn[TOP_B], COMBINE_MODE, IGNORE_INVALID);
        }

        /**
         * Reads hue (0-360), saturation and value (0-1) into hsvOut, for tuning.
         * @return false (hsvOut untouched) if that sensor is missing
         * @throws IllegalArgumentException if i is not 0-3, or hsvOut is not length 3
         */
        public boolean readHsv(int i, float[] hsvOut) {
            check(i);
            if (hsvOut == null || hsvOut.length != 3) throw new IllegalArgumentException("hsvOut must be float[3]");
            RevColorSensorV3 s = sensors[i];
            if (s == null) return false;
            Color.colorToHSV(s.getNormalizedColors().toColor(), hsvOut);
            return true;
        }

        private static int check(int i) {
            if (i < 0 || i >= COUNT) throw new IllegalArgumentException("sensor index must be 0-3, got " + i);
            return i;
        }
    }
}
