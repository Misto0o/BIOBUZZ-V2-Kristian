package org.firstinspires.ftc.teamcode.Utils;

/**
 * Where a control loop sends its power (-1 to 1). Keeps the loop logic hardware-free:
 * the hardware class implements this (e.g. setting several servos to the same power).
 */
public interface PowerOutput {
    void setPower(double power);
}
