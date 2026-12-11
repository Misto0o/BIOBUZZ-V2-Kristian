package org.firstinspires.ftc.teamcode.Utils;

/**
 * Field-centric stick math for tuning/V2FieldCentricTest (TUNING ONLY; the match drivetrain stays
 * robot-centric). Pure logic, no hardware, unit-tested on a PC. NOT verified on the robot.
 *
 * Conventions (same as robot/Drivetrain.drive(y, x, rx)): y = forward, x = strafe right,
 * rx = turn right. Heading is in radians, counter-clockwise positive (seen from above), 0 = the
 * direction the robot faced when the heading was zeroed.
 *
 * The stick vector is rotated by the NEGATIVE of the heading (gm0 formula):
 *   rotX = x*cos(-h) - y*sin(-h)
 *   rotY = x*sin(-h) + y*cos(-h)
 * and the result goes into the existing robot-centric drive(rotY, rotX, rx).
 *
 * Safety: a heading, stick or scale that is not finite (NaN = unknown) gives ZERO motion, never a
 * guess.
 */
public final class FieldCentricMath {

    private FieldCentricMath() {}

    /**
     * Rotates the stick vector (x, y) by -headingRad.
     * @return {rotX, rotY}; {0, 0} if any input is NaN or infinite
     */
    public static double[] rotate(double x, double y, double headingRad) {
        if (!finite(x) || !finite(y) || !finite(headingRad)) return new double[]{0.0, 0.0};
        double c = Math.cos(-headingRad);
        double s = Math.sin(-headingRad);
        return new double[]{x * c - y * s, x * s + y * c};
    }

    /**
     * Field-centric command for Drivetrain.drive(y, x, rx), every value multiplied by scale.
     * @return {y, x, rx}; all 0 if the heading, a stick value or the scale is invalid
     */
    public static double[] fieldCentricCommand(double y, double x, double rx, double headingRad, double scale) {
        if (!finite(headingRad) || !finite(y) || !finite(x) || !finite(rx) || !validScale(scale)) {
            return new double[]{0.0, 0.0, 0.0};
        }
        double[] r = rotate(x, y, headingRad);
        return new double[]{r[1] * scale, r[0] * scale, rx * scale};
    }

    /**
     * Robot-centric command for Drivetrain.drive(y, x, rx) (the sticks as they are), scaled.
     * @return {y, x, rx}; all 0 if a stick value or the scale is invalid
     */
    public static double[] robotCentricCommand(double y, double x, double rx, double scale) {
        if (!finite(y) || !finite(x) || !finite(rx) || !validScale(scale)) return new double[]{0.0, 0.0, 0.0};
        return new double[]{y * scale, x * scale, rx * scale};
    }

    /**
     * Heading relative to a zero offset (the "zero heading" button stores the raw heading as the
     * offset; the hardware is never reset), wrapped to (-pi, pi]. NaN if either is not finite.
     */
    public static double zeroedHeadingRad(double rawRad, double offsetRad) {
        if (!finite(rawRad) || !finite(offsetRad)) return Double.NaN;
        return wrapRad(rawRad - offsetRad);
    }

    /** Wraps an angle to (-pi, pi]. NaN / infinite in = NaN out. */
    public static double wrapRad(double a) {
        if (!finite(a)) return Double.NaN;
        double w = a % (2 * Math.PI);           // (-2pi, 2pi)
        if (w <= -Math.PI) w += 2 * Math.PI;
        else if (w > Math.PI) w -= 2 * Math.PI;
        return w;
    }

    /** A usable power scale: finite and in (0, 1]. */
    public static boolean validScale(double s) {
        return finite(s) && s > 0.0 && s <= 1.0;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
