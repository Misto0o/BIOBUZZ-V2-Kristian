// ════════════════════════════════════════════════════════════════════════
// GATE: one servo that holds the balls until the robot fires.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.Automation.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.Utils.Automation.IntakeTransferController;

/** Match code uses only apply(), which carries the gate / transfer safety rule. init() sends no position (G403). */
public final class Gate {
    public static final String NAME = "gate";
    /** UNVERIFIED. NaN = the gate never opens, so firing is blocked. Find with Tune: V2 Lower Body. */
    public static final double OPEN_POS = Double.NaN;
    /** From the team, servos zeroed 12/16. */
    public static final double CLOSED_POS = 0.0;

    public static final Gate INSTANCE = new Gate();
    private Gate() {}

    private Servo servo;
    private GateCommand lastSent = null;
    private double lastPos = Double.NaN;

    public void init(HardwareMap hardwareMap) {
        servo = null;
        lastSent = null;
        lastPos = Double.NaN;
        servo = hardwareMap.get(Servo.class, NAME);
    }

    /** True if it can open; canClose() needs only CLOSED_POS. */
    public boolean isConfigured() {
        return servo != null && !Double.isNaN(OPEN_POS) && !Double.isNaN(CLOSED_POS);
    }

    public boolean canClose() {
        return servo != null && !Double.isNaN(CLOSED_POS);
    }

    /** Sends the controller's command, already interlocked with the transfer. */
    public void apply(IntakeTransferController.Output o) {
        if (o == null) throw new IllegalArgumentException("output must not be null");
        command(o.gate);
    }

    private void command(GateCommand cmd) {
        if (cmd == null) throw new IllegalArgumentException("cmd must not be null");
        if (servo == null || cmd == lastSent) return;
        double p = positionFor(cmd, OPEN_POS, CLOSED_POS);
        if (Double.isNaN(p)) return;
        servo.setPosition(p);
        lastSent = cmd;
        lastPos = p;
    }

    /** TUNING ONLY. */
    public void manual(GateCommand cmd, double testOpenPos) {
        double p = positionFor(cmd, testOpenPos, CLOSED_POS);
        if (servo == null || Double.isNaN(p) || (cmd == lastSent && p == lastPos)) return;
        servo.setPosition(p);
        lastSent = cmd;
        lastPos = p;
    }

    public double getLastPosition() { return lastPos; }

    public GateCommand getLastCommand() { return lastSent; }

    /** OPEN needs both positions: never open a gate that can't be closed again. */
    public static double positionFor(GateCommand cmd, double openPos, double closedPos) {
        if (cmd == null) throw new IllegalArgumentException("cmd must not be null");
        if (cmd == GateCommand.CLOSED) return closedPos;
        if (Double.isNaN(openPos) || Double.isNaN(closedPos)) return Double.NaN;
        return openPos;
    }
}
