// ════════════════════════════════════════════════════════════════════════
// TRANSFER: the motor that moves balls from the intake to the gate.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Utils.Automation.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.Utils.Automation.IntakeTransferController;

/**
 * The closed gate can't hold 4 balls against full power, so match code uses only apply(),
 * which carries the gate / transfer safety rule. init() sends power 0 only (G403).
 */
public final class Transfer {
    // UNVERIFIED. NaN = sends 0.
    public static final String NAME = "transfer";
    public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;
    /** Full power (firing and reverse), 0..1. */
    public static final double POWER = Double.NaN;
    /** Low power while the gate is closed, 0..1. Must not push 4 balls past the gate. Tune after the gate open position. */
    public static final double INTAKE_TRANSFER_POWER = Double.NaN;

    /** Limit for hand tests unless the gate is open. */
    public static final double MANUAL_CAP = 0.2;

    public static final Transfer INSTANCE = new Transfer();
    private Transfer() {}

    private DcMotor motor;
    private double lastPower = 0.0;

    /** Power 0. The old motor is dropped first, so a failed init can't command it. */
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

    /** Sends the controller's power, already interlocked with the gate. */
    public void apply(IntakeTransferController.Output o) {
        if (o == null) throw new IllegalArgumentException("output must not be null");
        send(o.transferPower);
    }

    /** TUNING ONLY, hold to run. Pass OPEN only if the gate really is open. */
    public void manual(double requested, GateCommand gate) {
        send(manualPower(requested, gate));
    }

    public static double manualPower(double requested, GateCommand gate) {
        double p = IntakeTransferController.interlockedTransferPower(Math.abs(requested), gate, MANUAL_CAP);
        return requested < 0 ? -p : p;
    }

    /** For a test only. Robot code must use apply(). */
    void setDir(int dir) {
        double p = powerFor(dir, POWER);
        if (motor == null) return;
        motor.setPower(p);
        lastPower = p;
    }

    public void stop() {
        setDir(0);
    }

    private void send(double p) {
        double v = Double.isNaN(p) ? 0.0 : Math.max(-1.0, Math.min(1.0, p));
        if (motor == null) return;
        motor.setPower(v);
        lastPower = v;
    }

    public double getLastPower() { return lastPower; }

    public static boolean isPowerSet() { return !Double.isNaN(POWER); }

    public static double powerFor(int dir, double power) {
        if (dir < -1 || dir > 1) throw new IllegalArgumentException("dir must be -1, 0 or +1, got " + dir);
        if (Double.isNaN(power)) return 0.0;
        if (power < 0 || power > 1) throw new IllegalArgumentException("power must be 0..1 or NaN, got " + power);
        return dir * power;
    }
}
