package org.firstinspires.ftc.teamcode.robot;

import android.graphics.Color;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Utils.IntakeLogic.GateLogic.GateCommand;

/**
 * V2 intake-path hardware: transfer motor, ball gate servo, two ball sensors.
 * Compiles; NOT verified on hardware. (Intake.java is separate: an unchanged copy.)
 *
 * Merged file (no behavior change): TransferMotor, Gate, BallSensors (Stage E Part 2),
 * each kept unchanged as a static nested class.
 */
public final class IntakeHardware {

    private IntakeHardware() {}

    /**
     * V2 transfer: one motor that moves balls from the intake up to the magazine (Stage E Part 2).
     * Compiles; NOT verified on hardware. Not used by any OpMode yet.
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

        /** Gets the motor and sends power 0. Throws if the motor is missing from the configuration. */
        public void init(HardwareMap hardwareMap) {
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
     * Not used by any OpMode yet.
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
     * V2 ball sensors: two REV Color Sensor V3 (Stage E Part 2). Compiles; NOT verified on hardware.
     * Not used by any OpMode yet.
     *
     * Sensor 1 sits at the intake entry (counts balls); sensor 2 at the top of the magazine
     * (detects empty). Each sensor is fetched in its own try/catch: a missing sensor just reads NaN.
     * This class only reads distances; "ball present" is decided by Utils/IntakeTransferController
     * using the thresholds below.
     */
    public static final class BallSensors {

        // ── Config (ALL UNVERIFIED placeholders) ──
        public static final String SENSOR1_NAME = "intakeColorSensor";
        public static final String SENSOR2_NAME = "magazineColorSensor";
        /** "Ball present" when distance <= threshold, inches. NaN = unset. */
        public static final double SENSOR1_THRESHOLD_IN = Double.NaN;
        public static final double SENSOR2_THRESHOLD_IN = Double.NaN;
        /** Sensor gain. NaN = never call setGain (sensor keeps its default). Old robot used 2 (reference only). */
        public static final float GAIN = Float.NaN;

        public static final BallSensors INSTANCE = new BallSensors();
        private BallSensors() {}

        private RevColorSensorV3 s1, s2;
        private String error1 = "", error2 = "";
        private double dist1In = Double.NaN, dist2In = Double.NaN;

        /** Gets each sensor separately; never throws for a missing sensor. Sends no actuator command. */
        public void init(HardwareMap hardwareMap) {
            s1 = null;
            s2 = null;
            error1 = "";
            error2 = "";
            dist1In = Double.NaN;
            dist2In = Double.NaN;
            try {
                s1 = hardwareMap.get(RevColorSensorV3.class, SENSOR1_NAME);
            } catch (RuntimeException e) {
                error1 = String.valueOf(e.getMessage());
            }
            try {
                s2 = hardwareMap.get(RevColorSensorV3.class, SENSOR2_NAME);
            } catch (RuntimeException e) {
                error2 = String.valueOf(e.getMessage());
            }
            if (!Float.isNaN(GAIN)) {
                if (s1 != null) s1.setGain(GAIN);
                if (s2 != null) s2.setGain(GAIN);
            }
        }

        /** Reads distance only, once per loop (one I2C read per present sensor). */
        public void update() {
            dist1In = s1 == null ? Double.NaN : s1.getDistance(DistanceUnit.INCH);
            dist2In = s2 == null ? Double.NaN : s2.getDistance(DistanceUnit.INCH);
        }

        /** Last distance from sensor 1 in inches, NaN if missing. */
        public double getDistance1In() { return dist1In; }
        /** Last distance from sensor 2 in inches, NaN if missing. */
        public double getDistance2In() { return dist2In; }

        public boolean isSensor1Present() { return s1 != null; }
        public boolean isSensor2Present() { return s2 != null; }
        public String getError1() { return error1; }
        public String getError2() { return error2; }

        /**
         * Reads hue (0-360), saturation and value (0-1) into hsvOut, for tuning.
         * @return false (hsvOut untouched) if that sensor is missing
         * @throws IllegalArgumentException if which is not 1 or 2, or hsvOut is not length 3
         */
        public boolean readHsv(int which, float[] hsvOut) {
            if (which != 1 && which != 2) throw new IllegalArgumentException("which must be 1 or 2, got " + which);
            if (hsvOut == null || hsvOut.length != 3) throw new IllegalArgumentException("hsvOut must be float[3]");
            RevColorSensorV3 s = which == 1 ? s1 : s2;
            if (s == null) return false;
            Color.colorToHSV(s.getNormalizedColors().toColor(), hsvOut);
            return true;
        }
    }
}
