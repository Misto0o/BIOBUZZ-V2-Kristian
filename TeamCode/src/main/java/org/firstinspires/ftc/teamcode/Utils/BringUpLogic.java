package org.firstinspires.ftc.teamcode.Utils;

import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Bring-up tool logic (Stage J), used by the tuning/ bring-up OpModes. Pure logic, no hardware,
 * unit-tested on a PC. NOT verified on the robot.
 *
 * Every threshold is passed in; NaN means "no verdict" (never a guessed default).
 */
public final class BringUpLogic {

    private BringUpLogic() {}

    static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    static boolean positive(double v) {
        return finite(v) && v > 0;
    }

    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Hardware names that exist only as string literals inside protected files. Kept in sync by
     * the unit test HardwareNamesSyncTest, which reads those files' source text.
     */
    public static final class ProtectedNames {
        private ProtectedNames() {}

        /** robot/Drivetrain.java, in this order. */
        public static final String[] DRIVE = { "fl", "bl", "fr", "br" };
        /** robot/Pinpoint.java. */
        public static final String PINPOINT = "pinpoint";
        /** robot/Intake.java. */
        public static final String INTAKE = "intake";
        /** Vision/Limelight.java. */
        public static final String LIMELIGHT = "limelight";
    }

    /** Index of the only pressed button, or -1 if none or more than one is pressed. */
    public static int singlePressed(boolean... pressed) {
        int found = -1;
        for (int i = 0; i < pressed.length; i++) {
            if (pressed[i]) {
                if (found >= 0) return -1;
                found = i;
            }
        }
        return found;
    }

    /** True if any button is pressed. */
    public static boolean anyPressed(boolean... pressed) {
        for (boolean p : pressed) if (p) return true;
        return false;
    }

    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Drivetrain direction check. Mirrors robot/Drivetrain: field names and the sign each motor gets
     * from drive(y = 1, x = 0, rx = 0) ("stick forward"): fl +y, bl -y, fr -y, br +y.
     */
    public static final class DriveCheck {

        private DriveCheck() {}

        /** Same order as ProtectedNames.DRIVE. */
        public static final String[] FIELD_NAMES = { "frontLeftMotor", "backLeftMotor", "frontRightMotor", "backRightMotor" };
        /** Sign of each motor's power in Drivetrain.drive() for stick forward. */
        public static final int[] FORWARD_SIGNS = { 1, -1, -1, 1 };

        public enum Verdict { NOT_RUN, FORWARD, BACKWARD }

        public enum Composite { FORWARD, STRAFE_RIGHT, TURN_CW }

        public enum CompositeResult { NOT_RUN, PASS, FAIL }

        /** Per-motor and composite results, recorded by motor name. */
        public static final class Results {
            private final Map<String, Verdict> motor = new LinkedHashMap<>();
            private final EnumMap<Composite, CompositeResult> composite = new EnumMap<>(Composite.class);

            public Results() {
                for (String n : ProtectedNames.DRIVE) motor.put(n, Verdict.NOT_RUN);
                for (Composite c : Composite.values()) composite.put(c, CompositeResult.NOT_RUN);
            }

            /** @throws IllegalArgumentException for an unknown motor name or null verdict */
            public void recordMotor(String name, Verdict v) {
                if (!motor.containsKey(name) || v == null) throw new IllegalArgumentException("unknown motor " + name);
                motor.put(name, v);
            }

            public Verdict getMotor(String name) { return motor.get(name); }

            public void recordComposite(Composite c, CompositeResult r) {
                if (c == null || r == null) throw new IllegalArgumentException("null");
                composite.put(c, r);
            }

            public CompositeResult getComposite(Composite c) { return composite.get(c); }

            public boolean allMotorsForward() {
                for (Verdict v : motor.values()) if (v != Verdict.FORWARD) return false;
                return true;
            }

            /** Advice for one motor. */
            public String motorAdvice(String name, String currentDirection) {
                Verdict v = getMotor(name);
                if (v == Verdict.BACKWARD) {
                    return "FLIP " + name + ": " + flipLine(name, currentDirection)
                            + " in robot/Drivetrain.java (protected: ask first), then re-run the COMPOSITE test";
                }
                if (v == Verdict.FORWARD) return "OK (rolls the robot forward)";
                return "not run";
            }

            /** Advice for one composite test. */
            public String compositeAdvice(Composite c) {
                CompositeResult r = getComposite(c);
                if (r == CompositeResult.PASS) return "PASS";
                if (r == CompositeResult.NOT_RUN) return "not run";
                if (allMotorsForward()) {
                    return "FAIL with every wheel OK alone: the cause is the signs inside Drivetrain.drive() "
                            + "(robot/Drivetrain.java, protected: ask first)";
                }
                return "FAIL: first fix / run each motor alone (SINGLE mode), then re-run this test";
            }
        }

        /** Index of a motor name in ProtectedNames.DRIVE, or -1. */
        public static int indexOf(String name) {
            for (int i = 0; i < ProtectedNames.DRIVE.length; i++) if (ProtectedNames.DRIVE[i].equals(name)) return i;
            return -1;
        }

        /**
         * The Drivetrain.java line with the opposite direction, e.g.
         * "frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);".
         * @param currentDirection "FORWARD" or "REVERSE" (as the motor reports it)
         */
        public static String flipLine(String name, String currentDirection) {
            int i = indexOf(name);
            if (i < 0) throw new IllegalArgumentException("unknown motor " + name);
            String flipped = "FORWARD".equals(currentDirection) ? "REVERSE"
                    : "REVERSE".equals(currentDirection) ? "FORWARD" : "?";
            return FIELD_NAMES[i] + ".setDirection(DcMotor.Direction." + flipped + ");";
        }
    }

    // ─────────────────────────────────────────────────────────────────────────

    public enum Trend { UNSET, TOO_SMALL, RISING, FALLING }

    /** RISING / FALLING if |delta| >= minChange, TOO_SMALL otherwise, UNSET if minChange is not > 0 or delta NaN. */
    public static Trend trend(double delta, double minChange) {
        if (!positive(minChange) || !finite(delta)) return Trend.UNSET;
        if (delta >= minChange) return Trend.RISING;
        if (delta <= -minChange) return Trend.FALLING;
        return Trend.TOO_SMALL;
    }

    /** a - b wrapped into (-180, 180]. */
    public static double angleDiffDeg(double a, double b) {
        double d = (a - b) % 360.0;
        if (d > 180.0) d -= 360.0;
        if (d <= -180.0) d += 360.0;
        return d;
    }

    /**
     * Pinpoint push test (read-only). Baseline on begin(); update() every loop. Heading change is
     * summed loop to loop (wrap-safe), so turns past 180 degrees still count.
     */
    public static final class PushTest {

        public enum Kind { PUSH_FORWARD, PUSH_LEFT, ROTATE_CCW }

        private Kind kind = null;
        private double x0, y0;
        private double lastHeading = Double.NaN;
        private double dx, dy, dHeading;

        public void begin(Kind kind, double x, double y, double headingDeg) {
            this.kind = kind;
            x0 = x;
            y0 = y;
            lastHeading = headingDeg;
            dx = 0;
            dy = 0;
            dHeading = 0;
        }

        public void update(double x, double y, double headingDeg) {
            if (kind == null) return;
            dx = x - x0;
            dy = y - y0;
            if (finite(headingDeg) && finite(lastHeading)) dHeading += angleDiffDeg(headingDeg, lastHeading);
            lastHeading = headingDeg;
        }

        public Kind getKind() { return kind; }
        public double getDx() { return dx; }
        public double getDy() { return dy; }
        public double getDHeading() { return dHeading; }

        /** The trend that matters for this test: x for PUSH_FORWARD, y for PUSH_LEFT, heading for ROTATE_CCW. */
        public Trend verdict(double minMoveIn, double minTurnDeg) {
            if (kind == null) return Trend.UNSET;
            switch (kind) {
                case PUSH_FORWARD: return trend(dx, minMoveIn);
                case PUSH_LEFT: return trend(dy, minMoveIn);
                default: return trend(dHeading, minTurnDeg);
            }
        }

        /** True for a push test where the OTHER axis moved more than the expected one (pods may be swapped). */
        public boolean axesLookSwapped(double minMoveIn) {
            if (!positive(minMoveIn)) return false;
            if (kind == Kind.PUSH_FORWARD) return Math.abs(dy) >= minMoveIn && Math.abs(dy) > Math.abs(dx);
            if (kind == Kind.PUSH_LEFT) return Math.abs(dx) >= minMoveIn && Math.abs(dx) > Math.abs(dy);
            return false;
        }

        public String advice(double minMoveIn, double minTurnDeg) {
            if (kind == null) return "Start a test";
            Trend t = verdict(minMoveIn, minTurnDeg);
            if (axesLookSwapped(minMoveIn)) {
                return "The other axis moved more: X/Y pods may be swapped (check wiring and pod ports)";
            }
            switch (t) {
                case UNSET: return "Set MIN_MOVE_IN / MIN_TURN_DEG on Dashboard for a verdict";
                case TOO_SMALL: return "Move further";
                case RISING: return "OK";
                default:
                    if (kind == Kind.PUSH_FORWARD) {
                        return "x FELL: flip the X (first) argument of setEncoderDirections in robot/Pinpoint.java (protected: ask first)";
                    }
                    if (kind == Kind.PUSH_LEFT) {
                        return "y FELL: flip the Y (second) argument of setEncoderDirections in robot/Pinpoint.java (protected: ask first)";
                    }
                    return "Heading FELL on a CCW turn: no constant in Pinpoint.java sets this; investigate (no fix in code)";
            }
        }
    }

    // ─────────────────────────────────────────────────────────────────────────

    public enum PairResult { UNSET, NO_READING, TOO_SLOW, PASS, BOTH_NEGATIVE, MOTOR1_NEGATIVE, MOTOR2_NEGATIVE }

    /**
     * Flywheel encoder check with NO power: spin by hand the shooting way; both encoders must read
     * at least minTps, positive. TOO_SLOW if either |v| is below minTps.
     */
    public static PairResult encoderPair(double v1, double v2, double minTps) {
        if (!positive(minTps)) return PairResult.UNSET;
        if (!finite(v1) || !finite(v2)) return PairResult.NO_READING;
        if (Math.abs(v1) < minTps || Math.abs(v2) < minTps) return PairResult.TOO_SLOW;
        if (v1 > 0 && v2 > 0) return PairResult.PASS;
        if (v1 < 0 && v2 < 0) return PairResult.BOTH_NEGATIVE;
        return v1 < 0 ? PairResult.MOTOR1_NEGATIVE : PairResult.MOTOR2_NEGATIVE;
    }

    public static String encoderPairAdvice(PairResult r) {
        switch (r) {
            case UNSET: return "Set MIN_CHECK_TPS on Dashboard";
            case NO_READING: return "No reading (flywheel not configured?)";
            case TOO_SLOW: return "Spin faster by hand (or one encoder reads ~0: check its cable)";
            case PASS: return "PASS: both positive the shooting way";
            case BOTH_NEGATIVE: return "Flip BOTH MOTOR1_DIRECTION and MOTOR2_DIRECTION";
            case MOTOR1_NEGATIVE: return "Flip MOTOR1_DIRECTION";
            default: return "Flip MOTOR2_DIRECTION";
        }
    }

    /** False (power must be 0) if the cap is not > 0, speed is NaN, or |speed| > cap. */
    public static boolean speedAllowed(double measuredTps, double capTps) {
        return positive(capTps) && finite(measuredTps) && Math.abs(measuredTps) <= capTps;
    }

    /**
     * Time since power went to 0 while the flywheel is still above a speed threshold.
     * NaN while powered, when below the threshold, or when the threshold is unset.
     */
    public static final class CoastTimer {
        private double sinceOff = Double.NaN;

        public double update(double powerSent, double speedTps, double thresholdTps, double dtSec) {
            if (!positive(thresholdTps) || powerSent != 0.0
                    || !finite(speedTps) || Math.abs(speedTps) <= thresholdTps) {
                sinceOff = Double.NaN;
                return Double.NaN;
            }
            if (Double.isNaN(sinceOff)) sinceOff = 0.0;
            else if (finite(dtSec) && dtSec > 0) sinceOff += dtSec;
            return sinceOff;
        }
    }

    // ─────────────────────────────────────────────────────────────────────────

    /**
     * COLOR_V3 is no longer in the config check (the REV Color Sensor V3 were removed); kept so the
     * Tally stays general. DIGITAL = a Digital Device channel; PRISM = goBILDA Prism (I2C); WEBCAM = USB.
     */
    public enum Kind { MOTOR, CRSERVO, SERVO, COLOR_V3, PINPOINT, ANALOG, LIMELIGHT, DIGITAL, PRISM, WEBCAM }

    public enum Presence { FOUND, MISSING, WRONG_TYPE }

    /**
     * The channel number at the end of a REV digital channel's connection info, "...; digital port N"
     * (SDK 12.0 DigitalChannelImpl.getConnectionInfo()), or -1 if it is not in that form.
     */
    public static int digitalChannel(String connectionInfo) {
        if (connectionInfo == null) return -1;
        java.util.regex.Matcher m = java.util.regex.Pattern.compile("digital port (\\d+)\\s*$").matcher(connectionInfo);
        if (!m.find()) return -1;
        try {
            return Integer.parseInt(m.group(1));
        } catch (NumberFormatException e) {
            return -1;
        }
    }

    /** Counts by kind; servos = SERVO + CRSERVO; I2C = COLOR_V3 + PINPOINT + PRISM. */
    public static final class Tally {
        private final EnumMap<Kind, Integer> counts = new EnumMap<>(Kind.class);

        public Tally() {
            for (Kind k : Kind.values()) counts.put(k, 0);
        }

        public void add(Kind k) {
            if (k == null) throw new IllegalArgumentException("null kind");
            counts.put(k, counts.get(k) + 1);
        }

        public int get(Kind k) { return counts.get(k); }
        public int motors() { return get(Kind.MOTOR); }
        public int servos() { return get(Kind.SERVO) + get(Kind.CRSERVO); }
        public int i2c() { return get(Kind.COLOR_V3) + get(Kind.PINPOINT) + get(Kind.PRISM); }
        public int analog() { return get(Kind.ANALOG); }
        public int digital() { return get(Kind.DIGITAL); }
        public int webcam() { return get(Kind.WEBCAM); }
        public int limelight() { return get(Kind.LIMELIGHT); }
        public int total() {
            int t = 0;
            for (int c : counts.values()) t += c;
            return t;
        }

        /** R503: at most 8 motors and 8 servos. */
        public boolean r503Ok() { return motors() <= 8 && servos() <= 8; }
    }

    /** First duplicate name, or null if all names are distinct. */
    public static String firstDuplicate(String... names) {
        for (int i = 0; i < names.length; i++) {
            for (int j = i + 1; j < names.length; j++) {
                if (names[i].equals(names[j])) return names[i];
            }
        }
        return null;
    }

    /** Java constant for a paste line: "Double.NaN" for NaN/infinite, else 3 decimals. */
    public static String num3(double v) {
        if (!finite(v)) return "Double.NaN";
        return String.format(java.util.Locale.US, "%.3f", v);
    }

    /** "FORWARD" <-> "REVERSE", anything else unchanged. */
    public static String flipDirection(String dir) {
        if ("FORWARD".equals(dir)) return "REVERSE";
        if ("REVERSE".equals(dir)) return "FORWARD";
        return dir;
    }
}
