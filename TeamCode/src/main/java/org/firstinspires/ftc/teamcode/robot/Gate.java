package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.GateLogic.GateCommand;

/**
 * V2 ball gate: one servo that blocks balls (Stage E Part 2). Compiles; NOT verified on hardware.
 * Not used by any OpMode yet.
 *
 * Safety:
 * - init() sends NO position command (G403). The first command is sent by the OpMode after Start.
 * - OPEN_POS / CLOSED_POS are NaN until measured; if either is NaN, command() sends nothing.
 * (AUTO init may pre-position the gate under R103.B; that is a later Autonomous stage.)
 */
public final class Gate {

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
