package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Utils.TurretLogic.TurretControl.GuardConfig;
import org.firstinspires.ftc.teamcode.Utils.TurretLogic.TurretControl.GuardStatus;
import org.firstinspires.ftc.teamcode.Utils.TurretLogic.TurretControl.RawAngleSource;
import org.firstinspires.ftc.teamcode.Utils.TurretLogic.TurretControl.TurretController;
import org.firstinspires.ftc.teamcode.Utils.TurretLogic.TurretControl.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.Utils.TurretLogic.TurretControl.TurretLoop;

/**
 * V2 turret hardware: 2 Axon servos in continuous-rotation mode (CRServo) + absolute encoder.
 * Compiles; NOT verified on hardware. (Was 3 servos; the super servos did not arrive, 12/2026.)
 *
 * Merged file (no behavior change): TurretServos and AnalogTurretEncoder (Stage C Part 2),
 * each kept unchanged as a static nested class.
 */
public final class TurretHardware {

    private TurretHardware() {}

    /**
     * V2 turret hardware (Stage C Part 2): continuous-rotation servos (now 2 Axons in CR mode,
     * one per SERVO_NAMES entry) driven with the SAME power, plus an absolute encoder on a 100T:16T
     * pulley. Compiles; NOT verified on hardware. Nothing here assumes a servo count: every loop
     * runs over SERVO_NAMES, and the controller / guard work on the turret angle, not per servo.
     * Used by teleop/V2TeleOp.
     *
     * Safety:
     * - init() never sets any power (G403).
     * - init() always builds a fresh, UNHOMED turret. Homed state only carries over from AUTO
     *   through snapshot()/restore(), which checks the encoder hasn't moved.
     * - Limits are NaN and gains are 0 until measured/tuned, so the turret cannot move yet.
     * - Runaway / stale guard (review Fix 3) inside TurretLoop: power 0 and a latched status on
     *   motion against the power, a growing error, or power with no motion (stale / unplugged
     *   encoder). Cleared only by re-homing. While its thresholds are NaN the turret never moves.
     *
     * (Old robot, for reference only: a DC motor named "turret" and an analog encoder named
     * "turretEncoder". Not used here.)
     */
    public static final class TurretServos {

        // ── Hardware config (ALL UNVERIFIED placeholders; must match the V2 robot config) ──
        /** 2 Axon servos in continuous-rotation mode (turretServoC removed: super servos did not arrive). */
        public static final String[] SERVO_NAMES = { "turretServoA", "turretServoB" };
        public static final String ENCODER_NAME = "turretAbsEncoder";
        /**
         * One direction per servo, same order as SERVO_NAMES. Must make + power = turret angle increasing (CCW).
         * UNVERIFIED: two servos on one gear may need OPPOSITE directions (mirror-mounted); find each with
         * "Tune: V2 Turret" DIR TEST. Must have exactly one entry per SERVO_NAMES entry (unit-tested).
         */
        public static final DcMotorSimple.Direction[] SERVO_DIRECTIONS = {
                DcMotorSimple.Direction.FORWARD,
                DcMotorSimple.Direction.FORWARD
        };

        // ── Encoder (UNVERIFIED) ──
        public static final double RATIO = TurretEncoderTracker.DEFAULT_RATIO;
        public static final int ENCODER_SIGN = 1;

        // ── Software limits, turret degrees (UNVERIFIED; NaN = unset = turret will not move) ──
        public static final double MIN_DEG = Double.NaN;
        public static final double MAX_DEG = Double.NaN;

        // ── Turret pivot offset from the Pinpoint tracking point, inches (forward +, left +) ──
        // UNVERIFIED; NaN = unset. Shared by V2TeleOp (aiming + shot distance) and the shooter
        // tuning OpMode (Stage F5: moved here from V2TeleOp so both use the same value).
        public static final double PIVOT_FORWARD_IN = Double.NaN;
        public static final double PIVOT_LEFT_IN    = Double.NaN;

        // ── Controller gains (UNTUNED placeholders; 0 = no output even when homed) ──
        public static final double KP = 0.0;
        public static final double KD = 0.0;
        public static final double MAX_POWER = 0.0;

        // ── Runaway / stale guard (review Fix 3; ALL UNVERIFIED; any NaN = the turret refuses to move) ──
        // Find them with "Tune: V2 Turret" (RUNAWAY_OPPOSITE_DEG / RUNAWAY_ERROR_GROWTH_DEG there have the
        // same meaning). Each must exceed normal overshoot / coast; see tuning/README.md.
        /** Net motion against the power's direction that trips RUNAWAY, turret degrees. */
        public static final double RUNAWAY_OPPOSITE_DEG = Double.NaN;
        /** Error growth while pushing toward a fixed target that trips RUNAWAY, turret degrees. */
        public static final double RUNAWAY_ERROR_GROWTH_DEG = Double.NaN;
        /** Time pushing at >= STALL_MIN_POWER without moving STALL_MIN_MOVE_DEG that trips STALE, seconds. */
        public static final double STALL_SEC = Double.NaN;
        /** Motion that proves the turret responds, turret degrees. */
        public static final double STALL_MIN_MOVE_DEG = Double.NaN;
        /** Power at or above which the turret is expected to move (0..1]. Below it, no stall check. */
        public static final double STALL_MIN_POWER = Double.NaN;
        /**
         * Settle exemption (review Run 4), turret degrees: within this of the target the stall check
         * is suspended. NaN = no exemption (the stall check applies everywhere; the turret still moves).
         * Optional, UNVERIFIED.
         */
        public static final double SETTLED_DEADBAND_DEG = Double.NaN;

        public static final TurretServos INSTANCE = new TurretServos();
        private TurretServos() {}

        private CRServo[] servos;
        private TurretLoop loop;
        private long lastNanos = 0;

        /**
         * Gets hardware and builds a fresh, unhomed turret loop. Sets NO power. The previous
         * OpMode's servos and loop are forgotten first, so if this throws part-way nothing is
         * commanded and there is no loop (review R12).
         */
        public void init(HardwareMap hardwareMap) {
            servos = null;
            loop = null;
            lastNanos = 0;
            if (SERVO_DIRECTIONS.length != SERVO_NAMES.length) {
                throw new IllegalStateException("SERVO_DIRECTIONS needs one entry per SERVO_NAMES entry ("
                        + SERVO_NAMES.length + "), has " + SERVO_DIRECTIONS.length);
            }
            CRServo[] s = new CRServo[SERVO_NAMES.length];
            for (int i = 0; i < s.length; i++) {
                s[i] = hardwareMap.get(CRServo.class, SERVO_NAMES[i]);
                s[i].setDirection(SERVO_DIRECTIONS[i]); // configuration only, no motion
            }
            servos = s;

            // ASSUMES ANALOG encoder. To swap sensors, replace this line with another RawAngleSource.
            AnalogTurretEncoder encoder =
                    new AnalogTurretEncoder(hardwareMap.get(AnalogInput.class, ENCODER_NAME));

            loop = new TurretLoop(
                    encoder,
                    new TurretEncoderTracker(RATIO, ENCODER_SIGN),
                    new TurretController(KP, KD, MAX_POWER),
                    this::setAllServos,
                    new GuardConfig(RUNAWAY_OPPOSITE_DEG, RUNAWAY_ERROR_GROWTH_DEG,
                            STALL_SEC, STALL_MIN_MOVE_DEG, STALL_MIN_POWER,
                            SETTLED_DEADBAND_DEG)); // review Fix 3 + Run 4
            loop.setLimits(MIN_DEG, MAX_DEG);
            lastNanos = 0;
        }

        /** Call every loop. Measures dt itself (first call uses dt = 0). */
        public void periodic() {
            if (loop == null) return;
            long now = System.nanoTime();
            double dt = (lastNanos == 0) ? 0.0 : (now - lastNanos) / 1e9;
            lastNanos = now;
            loop.update(dt);
        }

        /** Reads the encoder and updates turn counting WITHOUT sending any power (safe in init_loop, G403). */
        public void observe() {
            if (loop != null) loop.observe();
        }

        /** Sends 0 power to every turret servo. */
        public void stop() {
            if (loop != null) loop.stop();
        }

        /** Turret must physically be at knownDeg. @return false if not initialized or the reading is invalid. */
        public boolean home(double knownDeg) {
            return loop != null && loop.home(knownDeg);
        }

        public void setTargetDeg(double deg) {
            if (loop != null) loop.setTargetDeg(deg);
        }

        public boolean isHomed() {
            return loop != null && loop.isHomed();
        }

        /** Turret angle in degrees, or NaN if not initialized / not homed. */
        public double getAngleDeg() {
            return loop == null ? Double.NaN : loop.getAngleDeg();
        }

        public double getLastPower() {
            return loop == null ? 0.0 : loop.getLastPower();
        }

        /** Runaway / stale guard status (review Fix 3); null if not initialized. */
        public GuardStatus getGuardStatus() {
            return loop == null ? null : loop.getGuardStatus();
        }

        public TurretEncoderTracker.Snapshot snapshot() {
            return loop == null ? TurretEncoderTracker.Snapshot.NONE : loop.snapshot();
        }

        /** toleranceDeg is in encoder degrees, UNVERIFIED. @return false if not initialized or restore refused. */
        public boolean restore(TurretEncoderTracker.Snapshot snap, double toleranceDeg) {
            return loop != null && loop.restore(snap, toleranceDeg);
        }

        private void setAllServos(double power) {
            for (CRServo s : servos) s.setPower(power);
        }
    }

    /**
     * ASSUMES ANALOG, UNVERIFIED: reads an analog absolute encoder as
     * voltage / max voltage * 360 degrees.
     *
     * The V2 turret encoder's sensor type is not confirmed. If it isn't analog, write
     * another RawAngleSource and change the one line in TurretServos.init() that creates this.
     */
    public static final class AnalogTurretEncoder implements RawAngleSource {

        private final AnalogInput input;

        public AnalogTurretEncoder(AnalogInput input) {
            if (input == null) throw new IllegalArgumentException("input must not be null");
            this.input = input;
        }

        /** Raw encoder angle in degrees (0-360), or NaN if the max voltage is invalid. */
        @Override
        public double readRawDegrees() {
            return voltsToDegrees(input.getVoltage(), input.getMaxVoltage());
        }

        /** volts / maxVolts * 360. NaN if maxVolts is not a positive finite number, or volts is not finite. */
        public static double voltsToDegrees(double volts, double maxVolts) {
            if (Double.isNaN(maxVolts) || Double.isInfinite(maxVolts) || maxVolts <= 0) return Double.NaN;
            if (Double.isNaN(volts) || Double.isInfinite(volts)) return Double.NaN;
            return volts / maxVolts * 360.0;
        }
    }
}
