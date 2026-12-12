package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.ShooterLogic.FlywheelController;
import org.firstinspires.ftc.teamcode.Utils.TurretLogic.TurretControl.GuardStatus;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * ROBOT LOGIC (robot state, status LEDs, bring-up tools)
 *
 * The robot mode enum (RobotMode), the status LED state selector (LedStatus) and the bring-up
 * tool logic used by the tuning/ bring-up OpModes (BringUpLogic).
 * Pure logic, no hardware imports, unit-tested on a PC. NOT verified on the robot.
 *
 * Merged (no behavior change) from Utils/RobotMode.java, Utils/LedStatus.java and
 * Utils/BringUpLogic.java. Each is kept with the same name as a public static nested type
 * (RobotLogic.RobotMode, RobotLogic.LedStatus, RobotLogic.BringUpLogic).
 * Aliance stays in its own file Utils/Aliance.java: Vision/Limelight.java imports it and is
 * not edited.
 * Search for a banner title ("ROBOT MODE", "LED STATUS", "BRING-UP LOGIC") to jump.
 */
public final class RobotLogic {

    /** Not instantiable: a holder for the nested classes below. */
    private RobotLogic() {}

    // ════════════════════════════════════════════════════════════════════════
    // ROBOT MODE   (was Utils/RobotMode.java)
    // ════════════════════════════════════════════════════════════════════════

    /** What the robot is doing: collecting (turret parked) or shooting (turret aims). */
    public enum RobotMode {
        INTAKE,
        SHOOT
    }

    // ════════════════════════════════════════════════════════════════════════
    // LED STATUS   (was Utils/LedStatus.java)
    // ════════════════════════════════════════════════════════════════════════

    /**
     * Status LEDs: which state to show, from signals the TeleOp already has. Pure logic, no hardware or
     * vendor imports. Unit-tested; NOT verified on the robot. The hardware layer (robot/PrismLeds) maps
     * each {@link Look} to a real colour and sends only when the {@link State} changes.
     *
     * Priority (highest first):
     *   FAULT (turret guard tripped / flywheel overspeed, mismatch, dead encoders)  slow blink
     *   OVERRIDE (fire override held)
     *   READY (flywheel READY)
     *   SHOOT (SHOOT mode, not ready)
     *   FULL (4 balls)
     *   INTAKE (1-3 balls, fill = count / 4)
     *   NOT_CONFIGURED (a mechanism is missing from the config)  alliance colour, slow blink
     *   IDLE (nothing else: 0 balls in INTAKE)  alliance colour, steady
     *
     * Match rules: slow blink is SLOW_BLINK_HZ (<= 2 Hz), and the rate limit means a state can't change
     * faster than every MIN_UPDATE_SEC, so no change pattern can exceed 1 / (2 * MIN_UPDATE_SEC) Hz
     * (2 Hz) (R202.J: never faster than 5 Hz). The alliance colour is a status hint only, NEVER the
     * alliance marker (R402.E).
     */
    public static final class LedStatus {

        /** Not instantiable: static members only. */
        private LedStatus() {}

        /** Slow blink frequency. UI choice (well under the 5 Hz limit), not a robot value. */
        public static final double SLOW_BLINK_HZ = 1.0;
        /** Shortest time between two output changes. UI choice: limits flashing and I2C traffic. */
        public static final double MIN_UPDATE_SEC = 0.25;
        /** A new (non-fault) state must be wanted this long before it is shown. UI choice, anti-flicker. */
        public static final double STABLE_SEC = 0.15;
        /** Balls the robot may hold (G407). */
        public static final int MAX_BALLS = 4;

        /** Colour class. The real colour is chosen by the hardware layer. */
        public enum Look { OFF, FAULT, OVERRIDE, READY, SHOOT, FULL, INTAKE, ALLIANCE_BLUE, ALLIANCE_RED }

        /** How the LEDs show a look: steady or slow blink. */
        public enum Pattern { STEADY, SLOW_BLINK }

        /** What the LEDs should show. Immutable; equals() compares all fields. */
        public static final class State {
            public final Look look;
            /** Fraction of the LEDs lit, 0..1 (lit from the first LED). */
            public final double fill;
            public final Pattern pattern;
            /** Which priority rule chose it (for telemetry). */
            public final String reason;

            /** Builds a state; fill is clamped to 0..1 (NaN = 0). */
            public State(Look look, double fill, Pattern pattern, String reason) {
                this.look = look;
                this.fill = Double.isNaN(fill) ? 0.0 : Math.max(0.0, Math.min(1.0, fill));
                this.pattern = pattern;
                this.reason = reason;
            }

            /** LEDs to light for a strip of ledCount (0 = none). */
            public int litCount(int ledCount) {
                if (ledCount <= 0 || look == Look.OFF) return 0;
                return (int) Math.round(fill * ledCount);
            }

            /** Equal when every field is equal. */
            @Override
            public boolean equals(Object o) {
                if (!(o instanceof State)) return false;
                State s = (State) o;
                return look == s.look && Double.compare(fill, s.fill) == 0 && pattern == s.pattern;
            }

            /** Hash code consistent with equals(). */
            @Override
            public int hashCode() {
                return (look.hashCode() * 31 + Double.valueOf(fill).hashCode()) * 31 + pattern.hashCode();
            }

            /** Short text for telemetry and test messages. */
            @Override
            public String toString() {
                return reason + " (" + look + ", " + Math.round(fill * 100) + "%, " + pattern + ")";
            }
        }

        public static final State OFF = new State(Look.OFF, 0, Pattern.STEADY, "OFF");

        /** One loop's inputs. All are signals V2TeleOp already has. */
        public static final class Inputs {
            public RobotMode mode = RobotMode.INTAKE;
            public int ballCount = 0;
            public boolean shooterReady = false;
            public boolean fireOverride = false;
            public boolean fault = false;
            public Aliance alliance = Aliance.BLUE;
            /** A mechanism is missing from the hardware config. */
            public boolean hardwareNotConfigured = false;
        }

        /** True if the turret guard has tripped (latched) or the flywheel reports a fault. */
        public static boolean isFault(GuardStatus turretGuard, FlywheelController.Status flywheel) {
            boolean turret = turretGuard != null && turretGuard != GuardStatus.OK && turretGuard != GuardStatus.THRESHOLDS_UNSET;
            boolean fly = flywheel == FlywheelController.Status.OVERSPEED
                    || flywheel == FlywheelController.Status.ENCODER_MISMATCH
                    || flywheel == FlywheelController.Status.ENCODER_DEAD;
            return turret || fly;
        }

        /** The state wanted right now, by priority (no time logic). */
        public static State desired(Inputs in) {
            if (in == null) return OFF;
            Look allianceLook = in.alliance == Aliance.RED ? Look.ALLIANCE_RED : Look.ALLIANCE_BLUE;
            int balls = Math.max(0, Math.min(MAX_BALLS, in.ballCount));
            if (in.fault) return new State(Look.FAULT, 1, Pattern.SLOW_BLINK, "FAULT");
            if (in.fireOverride) return new State(Look.OVERRIDE, 1, Pattern.STEADY, "OVERRIDE");
            if (in.shooterReady) return new State(Look.READY, 1, Pattern.STEADY, "READY");
            if (in.mode == RobotMode.SHOOT) return new State(Look.SHOOT, 1, Pattern.STEADY, "SHOOT");
            if (balls >= MAX_BALLS) return new State(Look.FULL, 1, Pattern.STEADY, "FULL");
            if (balls > 0) return new State(Look.INTAKE, balls / (double) MAX_BALLS, Pattern.STEADY, "INTAKE " + balls + "/4");
            if (in.hardwareNotConfigured) return new State(allianceLook, 1, Pattern.SLOW_BLINK, "NOT_CONFIGURED");
            return new State(allianceLook, 1, Pattern.STEADY, "IDLE");
        }

        /** One example of every state (each priority rule, both alliances, every fill), plus OFF. For Tune: V2 LEDs. */
        public static List<State> examples() {
            List<State> out = new ArrayList<>();
            out.add(OFF);
            for (Aliance a : Aliance.values()) {
                Inputs in = new Inputs();
                in.alliance = a;
                out.add(desired(in));                       // IDLE
                in.hardwareNotConfigured = true;
                out.add(desired(in));                       // NOT_CONFIGURED
            }
            for (int balls = 1; balls <= MAX_BALLS; balls++) {
                Inputs in = new Inputs();
                in.ballCount = balls;
                out.add(desired(in));                       // INTAKE 1-3, FULL
            }
            Inputs in = new Inputs();
            in.mode = RobotMode.SHOOT;
            out.add(desired(in));                           // SHOOT
            in.shooterReady = true;
            out.add(desired(in));                           // READY
            in.fireOverride = true;
            out.add(desired(in));                           // OVERRIDE
            in.fault = true;
            out.add(desired(in));                           // FAULT
            return out;
        }

        /**
         * Turns the wanted state into the shown state with anti-flicker and a rate limit. Returns the SAME
         * State object while nothing changes, so the hardware layer can skip sending.
         */
        public static final class Selector {
            private State output = null;
            private double lastChangeSec = Double.NaN;
            private State candidate = null;
            private double candidateSinceSec = Double.NaN;

            /** The state to show this loop for these inputs. */
            public State update(Inputs in, double nowSec) {
                return update(desired(in), nowSec);
            }

            /** Same as update(Inputs, now) with the wanted state given directly. */
            public State update(State want, double nowSec) {
                if (want == null) want = OFF;
                if (output == null) {                       // first call: show at once
                    output = want;
                    lastChangeSec = nowSec;
                    candidate = want;
                    candidateSinceSec = nowSec;
                    return output;
                }
                if (Double.isNaN(nowSec)) return output;    // no clock: keep what is shown
                if (!want.equals(candidate)) {
                    candidate = want;
                    candidateSinceSec = nowSec;
                }
                if (candidate.equals(output)) return output;
                boolean stable = want.look == Look.FAULT || nowSec - candidateSinceSec >= STABLE_SEC;
                boolean rateOk = Double.isNaN(lastChangeSec) || nowSec - lastChangeSec >= MIN_UPDATE_SEC;
                if (stable && rateOk) {
                    output = candidate;
                    lastChangeSec = nowSec;
                }
                return output;
            }

            /** The state shown now (null before the first update). */
            public State current() {
                return output;
            }
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // BRING-UP LOGIC   (was Utils/BringUpLogic.java)
    // ════════════════════════════════════════════════════════════════════════

    /**
     * Bring-up tool logic (Stage J), used by the tuning/ bring-up OpModes. Pure logic, no hardware,
     * unit-tested on a PC. NOT verified on the robot.
     *
     * Every threshold is passed in; NaN means "no verdict" (never a guessed default).
     */
    public static final class BringUpLogic {

        /** Not instantiable: static members only. */
        private BringUpLogic() {}

        /** True if v is neither NaN nor infinite. */
        static boolean finite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }

        /** True if v is finite and > 0. */
        static boolean positive(double v) {
            return finite(v) && v > 0;
        }

        // ─────────────────────────────────────────────────────────────────────────

        /**
         * Hardware names that exist only as string literals inside protected files. Kept in sync by
         * the unit test HardwareNamesSyncTest, which reads those files' source text.
         */
        public static final class ProtectedNames {
            /** Not instantiable: static members only. */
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

            /** Not instantiable: static members only. */
            private DriveCheck() {}

            /** Same order as ProtectedNames.DRIVE. Field names in robot/Drivetrain.java (HardwareNamesSyncTest). */
            public static final String[] FIELD_NAMES = { "frontLeftMotor", "backLeftMotor", "frontRightMotor", "backRightMotor" };
            /** Sign of each motor's power in Drivetrain.drive() for stick forward. */
            public static final int[] FORWARD_SIGNS = { 1, -1, -1, 1 };

            /** Single-motor result: which way the wheel rolled the robot. */
            public enum Verdict { NOT_RUN, FORWARD, BACKWARD }

            /** The composite drive() tests. */
            public enum Composite { FORWARD, STRAFE_RIGHT, TURN_CW }

            /** Composite test result. */
            public enum CompositeResult { NOT_RUN, PASS, FAIL }

            /** Per-motor and composite results, recorded by motor name. */
            public static final class Results {
                private final Map<String, Verdict> motor = new LinkedHashMap<>();
                private final EnumMap<Composite, CompositeResult> composite = new EnumMap<>(Composite.class);

                /** Creates the results with every motor and composite test NOT_RUN. */
                public Results() {
                    for (String n : ProtectedNames.DRIVE) motor.put(n, Verdict.NOT_RUN);
                    for (Composite c : Composite.values()) composite.put(c, CompositeResult.NOT_RUN);
                }

                /** @throws IllegalArgumentException for an unknown motor name or null verdict */
                public void recordMotor(String name, Verdict v) {
                    if (!motor.containsKey(name) || v == null) throw new IllegalArgumentException("unknown motor " + name);
                    motor.put(name, v);
                }

                /** Verdict recorded for a motor name. */
                public Verdict getMotor(String name) { return motor.get(name); }

                /** Records a composite test result; rejects nulls. */
                public void recordComposite(Composite c, CompositeResult r) {
                    if (c == null || r == null) throw new IllegalArgumentException("null");
                    composite.put(c, r);
                }

                /** Result recorded for a composite test. */
                public CompositeResult getComposite(Composite c) { return composite.get(c); }

                /** True if every motor rolled the robot forward. */
                public boolean allMotorsForward() {
                    for (Verdict v : motor.values()) if (v != Verdict.FORWARD) return false;
                    return true;
                }

                /**
                 * Advice for one motor: "OK (rolls the robot forward)", "not run", or just "BACKWARD".
                 * The flip advice for a BACKWARD wheel (the Drivetrain.java direction-constant line to
                 * set, e.g. "FL_DIR = DcMotor.Direction.REVERSE") is built ONLY by
                 * tuning/V2DriveTest.motorAdvice, which handles BACKWARD itself and calls this method
                 * for the other verdicts. currentDirection is not used here; it is kept so the caller's
                 * signature stays the same.
                 */
                public String motorAdvice(String name, String currentDirection) {
                    Verdict v = getMotor(name);
                    if (v == Verdict.BACKWARD) return "BACKWARD";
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
        }

        // ─────────────────────────────────────────────────────────────────────────

        /** Direction of a change compared with a minimum size. */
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

            /** Which push test is running. */
            public enum Kind { PUSH_FORWARD, PUSH_LEFT, ROTATE_CCW }

            private Kind kind = null;
            private double x0, y0;
            private double lastHeading = Double.NaN;
            private double dx, dy, dHeading;

            /** Starts a push test from this pose (baseline). */
            public void begin(Kind kind, double x, double y, double headingDeg) {
                this.kind = kind;
                x0 = x;
                y0 = y;
                lastHeading = headingDeg;
                dx = 0;
                dy = 0;
                dHeading = 0;
            }

            /** Updates the deltas from the baseline; heading change is summed wrap-safe. */
            public void update(double x, double y, double headingDeg) {
                if (kind == null) return;
                dx = x - x0;
                dy = y - y0;
                if (finite(headingDeg) && finite(lastHeading)) dHeading += angleDiffDeg(headingDeg, lastHeading);
                lastHeading = headingDeg;
            }

            /** The running test, or null. */
            public Kind getKind() { return kind; }
            /** x change since begin(), inches. */
            public double getDx() { return dx; }
            /** y change since begin(), inches. */
            public double getDy() { return dy; }
            /** Summed heading change since begin(), degrees. */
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

            /** Advice text for the running push test. */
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

        /** Flywheel encoder pair check result. */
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

        /** Advice text for an encoder pair check result. */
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

            /** Seconds since power went to 0 while still above the threshold; NaN otherwise. */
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

        /** Config check result for one hardware name. */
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

            /** Creates a tally with every kind at 0. */
            public Tally() {
                for (Kind k : Kind.values()) counts.put(k, 0);
            }

            /** Counts one device of this kind; rejects null. */
            public void add(Kind k) {
                if (k == null) throw new IllegalArgumentException("null kind");
                counts.put(k, counts.get(k) + 1);
            }

            /** Count for one kind. */
            public int get(Kind k) { return counts.get(k); }
            /** Motors counted. */
            public int motors() { return get(Kind.MOTOR); }
            /** Servos counted (SERVO + CRSERVO). */
            public int servos() { return get(Kind.SERVO) + get(Kind.CRSERVO); }
            /** I2C devices counted (COLOR_V3 + PINPOINT + PRISM). */
            public int i2c() { return get(Kind.COLOR_V3) + get(Kind.PINPOINT) + get(Kind.PRISM); }
            /** Analog devices counted. */
            public int analog() { return get(Kind.ANALOG); }
            /** Digital channels counted. */
            public int digital() { return get(Kind.DIGITAL); }
            /** Webcams counted. */
            public int webcam() { return get(Kind.WEBCAM); }
            /** Limelights counted. */
            public int limelight() { return get(Kind.LIMELIGHT); }
            /** Total devices counted. */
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
}
