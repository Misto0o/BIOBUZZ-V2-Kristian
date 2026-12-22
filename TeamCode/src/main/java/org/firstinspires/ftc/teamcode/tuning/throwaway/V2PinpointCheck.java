package org.firstinspires.ftc.teamcode.tuning.throwaway;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Pinpoint;
import org.firstinspires.ftc.teamcode.tuning.V2ConfigCheck;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2PinpointCheck.PushLogic.PushTest;

import java.util.Locale;

/**
 * TUNING ONLY. Checks the Pinpoint directions by pushing the robot by hand. Nothing moves by itself.
 * Dpad up = push forward (x rises), Dpad left = push left (y rises), Triangle = turn CCW (heading rises).
 * Keep the robot still during INIT.
 */
@Config
@TeleOp(name = "Tune: V2 Pinpoint Check", group = "Tuning")
public class V2PinpointCheck extends OpMode {
    /** Inches needed for a verdict. NaN = show changes only. */
    public static double MIN_MOVE_IN = Double.NaN;
    /** Degrees needed for a verdict. NaN = show changes only. */
    public static double MIN_TURN_DEG = Double.NaN;

    private boolean ok = false;
    private String error = "";
    private GoBildaPinpointDriver driver;
    private final PushTest test = new PushTest();
    private boolean lUp, lLeft, lTri;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        try {
            Pinpoint.INSTANCE.init(hardwareMap); // robot must be still
            driver = hardwareMap.get(GoBildaPinpointDriver.class, V2ConfigCheck.PINPOINT_NAME); // read-only use
            ok = true;
        } catch (RuntimeException e) {
            ok = false;
            error = String.valueOf(e.getMessage());
        }
    }

    @Override
    public void init_loop() { run(); }

    @Override
    public void loop() { run(); }

    private void run() {
        telemetry.addLine("══ V2 PINPOINT CHECK (TUNING ONLY, read-only) ══");
        telemetry.addLine("Dpad up = push forward test   Dpad left = push left test   Triangle = turn left (CCW) test");
        if (!ok) {
            telemetry.addData("PINPOINT", "not configured (" + error + ")");
            telemetry.update();
            return;
        }
        Pinpoint.INSTANCE.periodic();
        double x = Pinpoint.INSTANCE.getPosX(), y = Pinpoint.INSTANCE.getPosY(), h = Pinpoint.INSTANCE.getHeading();

        boolean up = gamepad1.dpad_up, left = gamepad1.dpad_left, tri = gamepad1.triangle;
        if (up && !lUp) test.begin(PushTest.Kind.PUSH_FORWARD, x, y, h);
        if (left && !lLeft) test.begin(PushTest.Kind.PUSH_LEFT, x, y, h);
        if (tri && !lTri) test.begin(PushTest.Kind.ROTATE_CCW, x, y, h);
        lUp = up;
        lLeft = left;
        lTri = tri;
        test.update(x, y, h);

        telemetry.addData("x / y (in)", String.format(Locale.US, "%.2f / %.2f", x, y));
        telemetry.addData("heading (deg)", String.format(Locale.US, "%.1f", h));
        telemetry.addData("raw encoder X / Y", driver.getEncoderX() + " / " + driver.getEncoderY());
        telemetry.addData("device status", String.valueOf(driver.getDeviceStatus()));
        telemetry.addData("loop time (us)", driver.getLoopTime());
        telemetry.addData("MIN_MOVE_IN / MIN_TURN_DEG", MIN_MOVE_IN + " / " + MIN_TURN_DEG);

        telemetry.addLine("── Push test (Dpad ↑ forward, Dpad ← left, △ rotate CCW from above) ──");
        if (test.getKind() == null) {
            telemetry.addLine("Press a test button, then move the robot by hand.");
        } else {
            telemetry.addData("Test", test.getKind());
            telemetry.addData("Δx / Δy / Δheading", String.format(Locale.US, "%+.2f in / %+.2f in / %+.1f°",
                    test.getDx(), test.getDy(), test.getDHeading()));
            telemetry.addData("Verdict", test.verdict(MIN_MOVE_IN, MIN_TURN_DEG));
            telemetry.addData("Advice", test.advice(MIN_MOVE_IN, MIN_TURN_DEG));
            if (test.getKind() == PushTest.Kind.ROTATE_CCW) {
                telemetry.addLine("Rotate in place: large Δx / Δy = the offsets (setOffsets) are off. "
                        + "No tool computes the values yet (Pedro tuner once Pedro is configured).");
            }
        }
        telemetry.addLine("Fixes go in robot/Pinpoint.java (protected: ask first).");
        telemetry.update();
    }

    // ════════════════════════════════════════════════════════════════════════
    // PUSH TEST LOGIC (unit-tested)
    // ════════════════════════════════════════════════════════════════════════

    public static final class PushLogic {
        private PushLogic() {}

        static boolean finite(double v) {
            return !Double.isNaN(v) && !Double.isInfinite(v);
        }

        static boolean positive(double v) {
            return finite(v) && v > 0;
        }

        public enum Trend { UNSET, TOO_SMALL, RISING, FALLING }

        public static Trend trend(double delta, double minChange) {
            if (!positive(minChange) || !finite(delta)) return Trend.UNSET;
            if (delta >= minChange) return Trend.RISING;
            if (delta <= -minChange) return Trend.FALLING;
            return Trend.TOO_SMALL;
        }

        /** Wrapped into (-180, 180]. */
        public static double angleDiffDeg(double a, double b) {
            double d = (a - b) % 360.0;
            if (d > 180.0) d -= 360.0;
            if (d <= -180.0) d += 360.0;
            return d;
        }

        /** Heading is summed loop to loop, so turns past 180 degrees still count. */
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

            public Trend verdict(double minMoveIn, double minTurnDeg) {
                if (kind == null) return Trend.UNSET;
                switch (kind) {
                    case PUSH_FORWARD: return trend(dx, minMoveIn);
                    case PUSH_LEFT: return trend(dy, minMoveIn);
                    default: return trend(dHeading, minTurnDeg);
                }
            }

            /** The other axis moved more: the pods may be swapped. */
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
    }
}
