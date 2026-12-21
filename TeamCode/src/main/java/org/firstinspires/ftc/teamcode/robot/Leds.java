// ════════════════════════════════════════════════════════════════════════
// LEDS (one file per mechanism, Run 2 consolidation: pure refactor, no behavior change)
//
// Replaces these old files (their code is moved here unchanged, as public static nested classes):
//   - Utils/RobotLogic.java (the LED STATUS part) -> Leds.LedStatus
//   - robot/PrismLeds.java -> Leds.PrismLeds
//
// Prism/ (goBILDA vendor driver) is unchanged and stays its own folder.
//
// Layout: "SECTION: PURE LOGIC, NO HARDWARE" first, then "SECTION: HARDWARE".
// Search a title in capitals (for example "LEDS") to jump between parts.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;
import org.firstinspires.ftc.teamcode.robot.Leds.LedStatus;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.GuardStatus;

import java.util.ArrayList;
import java.util.List;

/**
 * Status LEDs: which state to show (LedStatus, pure logic) and the goBILDA Prism driver wrapper
 * (PrismLeds, hardware).
 */
public final class Leds {

    /** Not instantiable: a holder for the nested classes below. */
    private Leds() {}

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: PURE LOGIC, NO HARDWARE
    // No SDK hardware type (com.qualcomm, HardwareMap, DcMotor, Servo, DigitalChannel, ...) may be
    // used from here to the next "SECTION: HARDWARE" line, so this logic stays unit-testable on a PC.
    // Checked by MatchRuleSourceTest.pureLogicSectionsHaveNoHardwareTypes.
    // ════════════════════════════════════════════════════════════════════════

    // ────────────────────────────────────────────────────────────────────────
    // LED STATUS   (was Utils/RobotLogic.java, nested class LedStatus)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * Status LEDs: which state to show, from signals the TeleOp already has. Pure logic, no hardware or
     * vendor imports. Unit-tested; NOT verified on the robot. The hardware layer (Leds.PrismLeds) maps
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
    // SECTION: HARDWARE
    // Hardware wrappers: these talk to the SDK. Compiles; NOT verified on the robot.
    // ════════════════════════════════════════════════════════════════════════

    // ────────────────────────────────────────────────────────────────────────
    // PRISM LEDS   (was robot/PrismLeds.java)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * goBILDA Prism RGB LED Driver over I2C (vendor driver in teamcode/Prism, copied unchanged).
     * Compiles; NOT verified on the robot. I2C only, never PWM.
     *
     * Never throws: a missing device gives NOT_CONFIGURED, an I2C error gives ERROR, and every call
     * then does nothing. Sends to the device ONLY when the requested state differs from the last one
     * sent. No FTC Dashboard here.
     *
     * Each change = clearAllAnimations() + one Solid or Blink animation on LAYER_0 covering LEDs
     * 0 .. lit-1 (vendor API names checked in the copied source).
     */
    public static class PrismLeds {

        /** Hardware-config name. UNVERIFIED (the vendor example uses the same name). */
        public static final String NAME = "prism";
        /** LEDs on the robot: 4 strips x 6 LEDs. UNVERIFIED. */
        public static final int LED_COUNT = 24;
        /** Animation brightness cap, 0..100 (vendor scale). UI choice (less glare and current), not measured. */
        public static final int BRIGHTNESS = 50;

        /** Device status: not configured, ready, or an I2C error. */
        public enum Status { NOT_CONFIGURED, READY, ERROR }

        private GoBildaPrismDriver prism;
        private Status status = Status.NOT_CONFIGURED;
        private String error = "";
        private LedStatus.State lastSent = null;
        private int deviceLedCount = -1;
        private int sends = 0;
        private double lastSendMs = Double.NaN;
        private boolean lastSendOk = false;
        private int brightness = BRIGHTNESS;

        /** Gets the device and reads its LED count once (an I2C read, no light output). Never throws. */
        public void init(HardwareMap hardwareMap) {
            prism = null;
            lastSent = null;
            deviceLedCount = -1;
            try {
                prism = hardwareMap.get(GoBildaPrismDriver.class, NAME);
                status = Status.READY;
                error = "";
            } catch (RuntimeException e) {
                prism = null;
                status = Status.NOT_CONFIGURED;
                error = String.valueOf(e.getMessage());
                return;
            }
            try {
                deviceLedCount = prism.getNumberOfLEDs();
            } catch (RuntimeException e) {
                deviceLedCount = -1;   // not fatal: telemetry shows "unknown"
            }
        }

        /**
         * Shows a state. Sends ONLY if it differs from the last one sent; returns true if it sent.
         * After an I2C error the state is still remembered, so a failing device isn't retried every loop.
         */
        public boolean show(LedStatus.State state) {
            if (prism == null || state == null) return false;
            if (state.equals(lastSent)) return false;
            lastSent = state;
            long t0 = System.nanoTime();
            try {
                prism.clearAllAnimations();
                int lit = state.litCount(LED_COUNT);
                if (lit > 0) {
                    Color c = colourOf(state.look);
                    PrismAnimations.AnimationBase anim;
                    if (state.pattern == LedStatus.Pattern.SLOW_BLINK) {
                        int periodMs = (int) Math.round(1000.0 / LedStatus.SLOW_BLINK_HZ);
                        anim = new PrismAnimations.Blink(c, Color.TRANSPARENT, periodMs, periodMs / 2);
                    } else {
                        anim = new PrismAnimations.Solid(c);
                    }
                    anim.setBrightness(brightness);
                    anim.setStartIndex(0);
                    anim.setStopIndex(lit - 1);
                    prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, anim);
                }
                lastSendOk = true;
                if (status == Status.ERROR) status = Status.READY;
            } catch (RuntimeException e) {
                lastSendOk = false;
                status = Status.ERROR;
                error = String.valueOf(e.getMessage());
            }
            lastSendMs = (System.nanoTime() - t0) / 1e6;
            sends++;
            return true;
        }

        /** All LEDs off (black). Safe to call at any time; sends only if they aren't already off. */
        public void off() {
            show(LedStatus.OFF);
        }

        /** Tuning only: brightness 0..BRIGHTNESS (never above the cap). Forces a re-send on the next show(). */
        public void setBrightness(int b) {
            int nb = Math.max(0, Math.min(BRIGHTNESS, b));
            if (nb != brightness) {
                brightness = nb;
                lastSent = null;
            }
        }

        /** Brightness: the current brightness setting. */
        public int getBrightness() {
            return brightness;
        }

        /** The real colour for each look. UI choice (alliance looks match the alliance), not a rule value. */
        static Color colourOf(LedStatus.Look look) {
            switch (look) {
                case FAULT:         return Color.ORANGE;
                case OVERRIDE:      return Color.WHITE;
                case READY:         return Color.GREEN;
                case SHOOT:         return Color.YELLOW;
                case FULL:          return Color.PURPLE;
                case INTAKE:        return Color.CYAN;
                case ALLIANCE_BLUE: return Color.BLUE;
                case ALLIANCE_RED:  return Color.RED;
                default:            return Color.TRANSPARENT;
            }
        }

        /** Status: NOT_CONFIGURED, READY or ERROR. */
        public Status getStatus() { return status; }
        /** Error: the last error text, or empty. */
        public String getError() { return error; }
        /** Configured: true if the Prism was found in the config. */
        public boolean isConfigured() { return prism != null; }
        /** The device's own LED count (read once in init), or -1 if unknown. */
        public int getDeviceLedCount() { return deviceLedCount; }
        /** Last sent: the last state sent to the device, or null. */
        public LedStatus.State getLastSent() { return lastSent; }
        /** Send count: how many times a state was sent. */
        public int getSendCount() { return sends; }
        /** Last send time: how long the last send took, in ms. */
        public double getLastSendMs() { return lastSendMs; }
        /** Last send OK: true if the last send had no I2C error. */
        public boolean isLastSendOk() { return lastSendOk; }

        /** One line for telemetry: "LEDs: <this>". */
        public String describe() {
            if (status == Status.NOT_CONFIGURED) return "not configured (" + NAME + ")";
            String s = status + ", " + (lastSent == null ? "nothing sent" : lastSent.toString());
            s += ", device LEDs " + (deviceLedCount < 0 ? "unknown" : String.valueOf(deviceLedCount));
            if (status == Status.ERROR) s += " (" + error + ")";
            return s;
        }
    }
}
