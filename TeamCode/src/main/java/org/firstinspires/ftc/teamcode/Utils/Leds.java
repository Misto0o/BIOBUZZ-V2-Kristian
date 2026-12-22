// ════════════════════════════════════════════════════════════════════════
// LEDS: which status to show (LedStatus) and the goBILDA Prism strip (PrismLeds).
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.Utils;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.Utils.Automation.RobotMode;
import org.firstinspires.ftc.teamcode.Utils.Leds.LedStatus;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.V2Turret.GuardStatus;

import java.util.ArrayList;
import java.util.List;

public final class Leds {
    private Leds() {}

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: PURE LOGIC, NO HARDWARE
    // No SDK hardware types here (checked by MatchRuleSourceTest).
    // ════════════════════════════════════════════════════════════════════════

    /**
     * Priority: FAULT, OVERRIDE, READY, SHOOT, FULL, INTAKE (fill = balls / 4), NOT_CONFIGURED, IDLE.
     * Blinks at most 2 Hz (R202.J allows 5). Alliance colour is only a hint, never the alliance marker (R402.E).
     */
    public static final class LedStatus {
        private LedStatus() {}

        public static final double SLOW_BLINK_HZ = 1.0;
        /** Limits flashing and I2C traffic. */
        public static final double MIN_UPDATE_SEC = 0.25;
        /** A new state must last this long before it shows, to stop flicker. */
        public static final double STABLE_SEC = 0.15;
        /** G407. */
        public static final int MAX_BALLS = 4;

        public enum Look { OFF, FAULT, OVERRIDE, READY, SHOOT, FULL, INTAKE, ALLIANCE_BLUE, ALLIANCE_RED }

        public enum Pattern { STEADY, SLOW_BLINK }

        public static final class State {
            public final Look look;
            /** Fraction of the LEDs lit, 0..1. */
            public final double fill;
            public final Pattern pattern;
            public final String reason;

            public State(Look look, double fill, Pattern pattern, String reason) {
                this.look = look;
                this.fill = Double.isNaN(fill) ? 0.0 : Math.max(0.0, Math.min(1.0, fill));
                this.pattern = pattern;
                this.reason = reason;
            }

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

        public static final class Inputs {
            public RobotMode mode = RobotMode.INTAKE;
            public int ballCount = 0;
            public boolean shooterReady = false;
            public boolean fireOverride = false;
            public boolean fault = false;
            public Aliance alliance = Aliance.BLUE;
            public boolean hardwareNotConfigured = false;
        }

        public static boolean isFault(GuardStatus turretGuard, FlywheelController.Status flywheel) {
            boolean turret = turretGuard != null && turretGuard != GuardStatus.OK && turretGuard != GuardStatus.THRESHOLDS_UNSET;
            boolean fly = flywheel == FlywheelController.Status.OVERSPEED
                    || flywheel == FlywheelController.Status.ENCODER_MISMATCH
                    || flywheel == FlywheelController.Status.ENCODER_DEAD;
            return turret || fly;
        }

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

        /** Every state, for Tune: V2 LEDs. */
        public static List<State> examples() {
            List<State> out = new ArrayList<>();
            out.add(OFF);
            for (Aliance a : Aliance.values()) {
                Inputs in = new Inputs();
                in.alliance = a;
                out.add(desired(in));
                in.hardwareNotConfigured = true;
                out.add(desired(in));
            }
            for (int balls = 1; balls <= MAX_BALLS; balls++) {
                Inputs in = new Inputs();
                in.ballCount = balls;
                out.add(desired(in));
            }
            Inputs in = new Inputs();
            in.mode = RobotMode.SHOOT;
            out.add(desired(in));
            in.shooterReady = true;
            out.add(desired(in));
            in.fireOverride = true;
            out.add(desired(in));
            in.fault = true;
            out.add(desired(in));
            return out;
        }

        /** Adds anti-flicker and a rate limit. Returns the same object while nothing changes. */
        public static final class Selector {
            private State output = null;
            private double lastChangeSec = Double.NaN;
            private State candidate = null;
            private double candidateSinceSec = Double.NaN;

            public State update(Inputs in, double nowSec) {
                return update(desired(in), nowSec);
            }

            public State update(State want, double nowSec) {
                if (want == null) want = OFF;
                if (output == null) {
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

            public State current() {
                return output;
            }
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: HARDWARE
    // ════════════════════════════════════════════════════════════════════════

    /** I2C, using the vendor driver in Prism/. Never throws; sends only when the state changes. */
    public static class PrismLeds {
        /** UNVERIFIED. */
        public static final String NAME = "prism";
        /** 4 strips x 6 LEDs. UNVERIFIED. */
        public static final int LED_COUNT = 24;
        /** Brightness cap, 0..100. */
        public static final int BRIGHTNESS = 50;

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
                deviceLedCount = -1;   // not fatal
            }
        }

        /** After an I2C error the state is still remembered, so a broken device is not retried every loop. */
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

        public void off() {
            show(LedStatus.OFF);
        }

        /** Tuning only; never above BRIGHTNESS. */
        public void setBrightness(int b) {
            int nb = Math.max(0, Math.min(BRIGHTNESS, b));
            if (nb != brightness) {
                brightness = nb;
                lastSent = null;
            }
        }

        public int getBrightness() {
            return brightness;
        }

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

        public Status getStatus() { return status; }
        public String getError() { return error; }
        public boolean isConfigured() { return prism != null; }
        public int getDeviceLedCount() { return deviceLedCount; }
        public LedStatus.State getLastSent() { return lastSent; }
        public int getSendCount() { return sends; }
        public double getLastSendMs() { return lastSendMs; }
        public boolean isLastSendOk() { return lastSendOk; }

        public String describe() {
            if (status == Status.NOT_CONFIGURED) return "not configured (" + NAME + ")";
            String s = status + ", " + (lastSent == null ? "nothing sent" : lastSent.toString());
            s += ", device LEDs " + (deviceLedCount < 0 ? "unknown" : String.valueOf(deviceLedCount));
            if (status == Status.ERROR) s += " (" + error + ")";
            return s;
        }
    }
}
