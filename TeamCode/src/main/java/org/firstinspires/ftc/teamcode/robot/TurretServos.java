package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Utils.TurretController;
import org.firstinspires.ftc.teamcode.Utils.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.Utils.TurretLoop;

/**
 * V2 turret hardware (Stage C Part 2): 3 continuous-rotation servos driven with the SAME
 * power, plus an absolute encoder on a 100T:16T pulley. Compiles; NOT verified on hardware.
 * Not used by any OpMode yet.
 *
 * Safety:
 * - init() never sets any power (G403).
 * - init() always builds a fresh, UNHOMED turret. Homed state only carries over from AUTO
 *   through snapshot()/restore(), which checks the encoder hasn't moved.
 * - Limits are NaN and gains are 0 until measured/tuned, so the turret cannot move yet.
 *
 * (Old robot, for reference only: a DC motor named "turret" and an analog encoder named
 * "turretEncoder". Not used here.)
 */
public final class TurretServos {

    // ── Hardware config (ALL UNVERIFIED placeholders; must match the V2 robot config) ──
    public static final String[] SERVO_NAMES = { "turretServoA", "turretServoB", "turretServoC" };
    public static final String ENCODER_NAME = "turretAbsEncoder";
    /** One direction per servo, same order as SERVO_NAMES. Must make + power = turret angle increasing (CCW). */
    public static final DcMotorSimple.Direction[] SERVO_DIRECTIONS = {
            DcMotorSimple.Direction.FORWARD,
            DcMotorSimple.Direction.FORWARD,
            DcMotorSimple.Direction.FORWARD
    };

    // ── Encoder (UNVERIFIED) ──
    public static final double RATIO = TurretEncoderTracker.DEFAULT_RATIO;
    public static final int ENCODER_SIGN = 1;

    // ── Software limits, turret degrees (UNVERIFIED; NaN = unset = turret will not move) ──
    public static final double MIN_DEG = Double.NaN;
    public static final double MAX_DEG = Double.NaN;

    // ── Controller gains (UNTUNED placeholders; 0 = no output even when homed) ──
    public static final double KP = 0.0;
    public static final double KD = 0.0;
    public static final double MAX_POWER = 0.0;

    public static final TurretServos INSTANCE = new TurretServos();
    private TurretServos() {}

    private CRServo[] servos;
    private TurretLoop loop;
    private long lastNanos = 0;

    /** Gets hardware and builds a fresh, unhomed turret loop. Sets NO power. */
    public void init(HardwareMap hardwareMap) {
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
                this::setAllServos);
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

    /** Sends 0 power to all servos. */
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
