package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * V2 transfer: one motor that moves balls from the intake up to the magazine (Stage E Part 2).
 * Compiles; NOT verified on hardware. Not used by any OpMode yet.
 *
 * Safety:
 * - init() sends power 0 only (no motion, G403).
 * - POWER is NaN until chosen, and NaN means every command sends 0: the transfer cannot run yet.
 */
public final class TransferMotor {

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
