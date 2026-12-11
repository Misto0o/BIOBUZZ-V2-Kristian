package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.ShooterLogic.FlywheelController;
import org.firstinspires.ftc.teamcode.Utils.TurretControl.GuardStatus;

import java.util.ArrayList;
import java.util.List;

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
public final class LedStatus {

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

    public enum Pattern { STEADY, SLOW_BLINK }

    /** What the LEDs should show. Immutable; equals() compares all fields. */
    public static final class State {
        public final Look look;
        /** Fraction of the LEDs lit, 0..1 (lit from the first LED). */
        public final double fill;
        public final Pattern pattern;
        /** Which priority rule chose it (for telemetry). */
        public final String reason;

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

        @Override
        public boolean equals(Object o) {
            if (!(o instanceof State)) return false;
            State s = (State) o;
            return look == s.look && Double.compare(fill, s.fill) == 0 && pattern == s.pattern;
        }

        @Override
        public int hashCode() {
            return (look.hashCode() * 31 + Double.valueOf(fill).hashCode()) * 31 + pattern.hashCode();
        }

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
