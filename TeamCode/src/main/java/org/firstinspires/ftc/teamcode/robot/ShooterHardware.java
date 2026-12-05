package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * V2 shooter hardware (Stage F Part 2): two flywheel motors and the hood servo.
 * Compiles; NOT verified on hardware. Used by teleop/V2TeleOp and tuning/V2ShooterDataCollection.
 * Control decisions live in Utils/ShooterLogic; these wrappers only send and read.
 * No FTC Dashboard. A missing config never throws: the part reports "not configured".
 */
public final class ShooterHardware {

    private ShooterHardware() {}

    /**
     * Two flywheel motors (DcMotorEx with encoders). Speed is read from BOTH motors (change from the
     * old robot, which read motor 1 only). Control gets BOTH readings (review Fix 2:
     * FlywheelController controls on the faster one); the average is for telemetry only, because
     * with one dead encoder it reads half the real speed (review R1).
     *
     * Safety:
     * - init() sends power 0 only (G403) and sets FLOAT, directions and RUN_WITHOUT_ENCODER.
     * - If either motor is missing, nothing is ever sent (never one motor alone).
     * - Encoder mismatch beyond MISMATCH_TPS: FlywheelController shows ENCODER_MISMATCH (never READY)
     *   and gives power 0 once it lasted MISMATCH_HOLD_SEC (review Run 4; NaN = never cut, status
     *   only); while MISMATCH_TPS is NaN the flywheel runs but is never READY.
     * - Both encoders dead: power 1 with no reading above MIN_SPINUP_TPS for SPINUP_TIMEOUT_SEC gives
     *   power 0 (ENCODER_DEAD, latched until SHOOT is left); while either is NaN the flywheel refuses
     *   to run (review Run 4).
     */
    public static final class Flywheel {

        // ── Config (ALL UNVERIFIED placeholders) ──
        public static final String MOTOR1_NAME = "shoot1"; // old robot's name
        public static final String MOTOR2_NAME = "shoot2"; // old robot's name
        /** Same effect as the old robot's -power on motor 1. One constant per motor, no sign tricks. */
        public static final DcMotorSimple.Direction MOTOR1_DIRECTION = DcMotorSimple.Direction.REVERSE;
        /** Same effect as the old robot's +power on motor 2. */
        public static final DcMotorSimple.Direction MOTOR2_DIRECTION = DcMotorSimple.Direction.FORWARD;
        /** Encoder ticks per flywheel revolution; telemetry RPM only. NaN = RPM shows NaN. */
        public static final double TICKS_PER_REV = Double.NaN;
        /**
         * Max allowed |v1 - v2|, ticks/s, before the readings are distrusted. REQUIRED (review Fix 2):
         * NaN = the flywheel runs but is never READY in V2TeleOp. UNVERIFIED; the Mechanism Test
         * FLYWHEEL step 2 shows the largest difference seen.
         */
        public static final double MISMATCH_TPS = Double.NaN;
        /**
         * Spin-up check (review Run 4), ticks/s: with power 1, the faster encoder must read above this
         * within SPINUP_TIMEOUT_SEC, else FlywheelController gives power 0 and ENCODER_DEAD (latched
         * until SHOOT is left). Catches BOTH encoders dead. Keep it well below the lowest table /
         * fallback speed. REQUIRED: NaN = the flywheel refuses to run (CONFIG_UNSET). UNVERIFIED.
         */
        public static final double MIN_SPINUP_TPS = Double.NaN;
        /**
         * Mismatch hold (review Run 4), seconds (>= 0): a difference beyond MISMATCH_TPS must last
         * this long before power is cut (longer than the spin-up transient). Not latched.
         * NaN = never cut (status ENCODER_MISMATCH and never READY only). UNVERIFIED.
         */
        public static final double MISMATCH_HOLD_SEC = Double.NaN;
        /**
         * Spin-up check time limit, seconds (> 0). Longer than the slowest healthy time to pass
         * MIN_SPINUP_TPS (low battery). REQUIRED: NaN = the flywheel refuses to run. UNVERIFIED.
         */
        public static final double SPINUP_TIMEOUT_SEC = Double.NaN;

        public static final Flywheel INSTANCE = new Flywheel();
        private Flywheel() {}

        private DcMotorEx m1, m2;
        private boolean configured = false;
        private String error = "";
        private double v1 = Double.NaN, v2 = Double.NaN, measured = Double.NaN;
        private double signed1 = Double.NaN, signed2 = Double.NaN; // before Math.abs (bring-up check only)
        private double lastPower = 0;

        /** Gets both motors; never throws for a missing one. Sends power 0 only (G403). */
        public void init(HardwareMap hardwareMap) {
            configured = false;
            error = "";
            m1 = null;
            m2 = null;
            v1 = v2 = measured = Double.NaN;
            signed1 = signed2 = Double.NaN;
            lastPower = 0;
            try {
                DcMotorEx a = hardwareMap.get(DcMotorEx.class, MOTOR1_NAME);
                DcMotorEx b = hardwareMap.get(DcMotorEx.class, MOTOR2_NAME);
                for (DcMotorEx m : new DcMotorEx[] { a, b }) {
                    m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // as the old robot
                    m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // direct power; encoder still read
                }
                a.setDirection(MOTOR1_DIRECTION);
                b.setDirection(MOTOR2_DIRECTION);
                a.setPower(0);
                b.setPower(0);
                m1 = a;
                m2 = b;
                configured = true;
            } catch (RuntimeException e) {
                error = String.valueOf(e.getMessage());
            }
        }

        /** Reads both encoder speeds once per loop. NaN if not configured. */
        public void update() {
            if (!configured) {
                v1 = v2 = measured = Double.NaN;
                signed1 = signed2 = Double.NaN;
                return;
            }
            signed1 = m1.getVelocity();
            signed2 = m2.getVelocity();
            v1 = Math.abs(signed1);
            v2 = Math.abs(signed2);
            measured = measuredTps(v1, v2, MISMATCH_TPS);
        }

        /** Sends power 0..1 to both motors (directions handle the sign). Nothing if not configured. */
        public void setPower(double p) {
            double out = powerFor(p);
            if (!configured) return;
            m1.setPower(out);
            m2.setPower(out);
            lastPower = out;
        }

        public void stop() { setPower(0); }

        public boolean isConfigured() { return configured; }
        public String getError() { return error; }
        public double getVelocity1Tps() { return v1; }
        public double getVelocity2Tps() { return v2; }
        /**
         * Motor 1 / 2 speed WITH its sign (getVelocity() before Math.abs), NaN if not configured.
         * Only for the bring-up direction check (tuning/V2MechanismTest); control uses the values above.
         */
        public double getSignedVelocity1Tps() { return signed1; }
        public double getSignedVelocity2Tps() { return signed2; }
        /**
         * Average of both, or NaN (not configured, or encoder mismatch). TELEMETRY ONLY: never use it
         * for control or a speed cap (one dead encoder halves it, review R1). Use getFasterTps().
         */
        public double getMeasuredTps() { return measured; }
        /** The faster of the two readings (review Fix 2), for speed caps; NaN if not configured. */
        public double getFasterTps() { return fasterTps(v1, v2); }
        /** True when both readings exist but differ by more than MISMATCH_TPS. */
        public boolean isMismatch() { return isMismatch(v1, v2, MISMATCH_TPS); }
        public double getRpm() { return rpm(measured, TICKS_PER_REV); }
        public double getLastPower() { return lastPower; }

        /** Pure: average of v1 and v2; NaN if either is NaN or they differ by more than mismatchTps. */
        public static double measuredTps(double v1, double v2, double mismatchTps) {
            if (Double.isNaN(v1) || Double.isNaN(v2)) return Double.NaN;
            if (isMismatch(v1, v2, mismatchTps)) return Double.NaN;
            return (v1 + v2) / 2.0;
        }

        /**
         * Pure: the faster of v1 and v2 (review Fix 2). One NaN reading = the other one; both NaN = NaN.
         * A dead encoder (reading 0) can't lower it, so a cap on it can't be fooled.
         */
        public static double fasterTps(double v1, double v2) {
            if (Double.isNaN(v1)) return v2;
            if (Double.isNaN(v2)) return v1;
            return Math.max(v1, v2);
        }

        /** Pure: mismatch check; false if mismatchTps is NaN (disabled) or a reading is NaN. */
        public static boolean isMismatch(double v1, double v2, double mismatchTps) {
            if (Double.isNaN(mismatchTps) || Double.isNaN(v1) || Double.isNaN(v2)) return false;
            return Math.abs(v1 - v2) > mismatchTps;
        }

        /**
         * Pure: the power to send. NaN gives 0.
         * @throws IllegalArgumentException if p is outside 0..1
         */
        public static double powerFor(double p) {
            if (Double.isNaN(p)) return 0;
            if (p < 0 || p > 1) throw new IllegalArgumentException("power must be 0..1, got " + p);
            return p;
        }

        /** Pure: ticks/s to RPM; NaN if either is NaN or ticksPerRev <= 0. */
        public static double rpm(double tps, double ticksPerRev) {
            if (Double.isNaN(tps) || Double.isNaN(ticksPerRev) || ticksPerRev <= 0) return Double.NaN;
            return tps * 60.0 / ticksPerRev;
        }
    }

    /**
     * Hood servo. Plain Servo: no position feedback, so the code cannot detect the gear hard stop.
     * MIN_POS / MAX_POS are the only protection and must be measured INSIDE the gear-contact range,
     * with margin from the hard stop.
     *
     * Safety:
     * - init() sends NO position (G403). The OpMode must not call command() in init / init_loop,
     *   so the first hood command is sent on Start.
     * - While MIN_POS or MAX_POS is NaN, nothing is ever sent.
     * - Every command is clamped to [MIN_POS, MAX_POS] here as well (second guard after HoodSelector).
     */
    public static final class Hood {

        // ── Config (ALL UNVERIFIED placeholders) ──
        public static final String NAME = "hood"; // old robot's name
        /** Servo limits inside the gear-contact range. NaN = unset = nothing sent. */
        public static final double MIN_POS = Double.NaN;
        public static final double MAX_POS = Double.NaN;

        public static final Hood INSTANCE = new Hood();
        private Hood() {}

        private Servo servo;
        private String error = "";
        private double lastPos = Double.NaN;

        /** Gets the servo; sends no position. Never throws for a missing servo. */
        public void init(HardwareMap hardwareMap) {
            servo = null;
            error = "";
            lastPos = Double.NaN;
            try {
                servo = hardwareMap.get(Servo.class, NAME);
            } catch (RuntimeException e) {
                error = String.valueOf(e.getMessage());
            }
        }

        /** Servo found and both limits set. */
        public boolean isConfigured() {
            return servo != null && !Double.isNaN(MIN_POS) && !Double.isNaN(MAX_POS);
        }

        /** Sends the clamped position if configured and pos is not NaN, and only when it changes. */
        public void command(double pos) {
            if (!isConfigured()) return;
            double p = positionFor(pos, MIN_POS, MAX_POS);
            if (Double.isNaN(p) || p == lastPos) return;
            servo.setPosition(p);
            lastPos = p;
        }

        public boolean isPresent() { return servo != null; }
        public String getError() { return error; }
        /** Last position actually sent, NaN if none. */
        public double getLastPosition() { return lastPos; }

        /**
         * Pure: pos clamped to [min, max]; NaN if any input is NaN.
         * @throws IllegalArgumentException if min > max
         */
        public static double positionFor(double pos, double min, double max) {
            if (Double.isNaN(pos) || Double.isNaN(min) || Double.isNaN(max)) return Double.NaN;
            if (min > max) throw new IllegalArgumentException("min (" + min + ") > max (" + max + ")");
            return Math.max(min, Math.min(max, pos));
        }
    }
}
