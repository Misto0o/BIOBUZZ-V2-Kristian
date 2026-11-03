package org.firstinspires.ftc.teamcode.Utils;

/**
 * Ball gate open/closed decision (Stage E Part 1): pure logic, no hardware, unit-tested on a PC.
 * NOT verified on the robot.
 *
 * - INTAKE: CLOSED immediately.
 * - SHOOT: OPEN once openDelaySec has passed since entering SHOOT AND (if required)
 *   shooterReady is true. Once open it stays open (latched) until INTAKE, even if
 *   shooterReady drops, because closing on a ball could jam it.
 */
public final class GateLogic {

    public enum GateCommand { OPEN, CLOSED }

    private final double openDelaySec;
    private final boolean requireShooterReady;

    private RobotMode lastMode = null;
    private double shootStart = Double.NaN;
    private boolean open = false;

    /**
     * @param openDelaySec        seconds after entering SHOOT before opening (UNVERIFIED; may be 0)
     * @param requireShooterReady if true, also wait for shooterReady
     * @throws IllegalArgumentException if openDelaySec is NaN, infinite or negative
     */
    public GateLogic(double openDelaySec, boolean requireShooterReady) {
        if (Double.isNaN(openDelaySec) || Double.isInfinite(openDelaySec) || openDelaySec < 0) {
            throw new IllegalArgumentException("openDelaySec must be finite >= 0, got " + openDelaySec);
        }
        this.openDelaySec = openDelaySec;
        this.requireShooterReady = requireShooterReady;
    }

    /**
     * @throws IllegalArgumentException if mode is null or nowSec is not finite
     */
    public GateCommand update(RobotMode mode, double nowSec, boolean shooterReady) {
        if (mode == null) throw new IllegalArgumentException("mode must not be null");
        BallPassCounter.checkTime(nowSec);

        if (mode == RobotMode.INTAKE) {
            open = false;
            shootStart = Double.NaN;
            lastMode = RobotMode.INTAKE;
            return GateCommand.CLOSED;
        }
        if (lastMode != RobotMode.SHOOT) {
            shootStart = nowSec;
            open = false;
        }
        lastMode = RobotMode.SHOOT;
        if (!open && nowSec - shootStart >= openDelaySec && (!requireShooterReady || shooterReady)) {
            open = true;
        }
        return open ? GateCommand.OPEN : GateCommand.CLOSED;
    }

    public boolean isOpen() { return open; }
    public double getOpenDelaySec() { return openDelaySec; }
    public boolean isShooterReadyRequired() { return requireShooterReady; }
}
