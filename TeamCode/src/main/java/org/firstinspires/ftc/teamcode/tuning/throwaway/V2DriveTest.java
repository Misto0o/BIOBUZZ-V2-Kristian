package org.firstinspires.ftc.teamcode.tuning.throwaway;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.tuning.TurretTools.JogRamp;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.tuning.V2ConfigCheck;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriveTest.DriveCheck.Composite;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriveTest.DriveCheck.CompositeResult;
import org.firstinspires.ftc.teamcode.tuning.throwaway.V2DriveTest.DriveCheck.Verdict;

import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * TUNING ONLY. Checks the drive motor directions, robot on blocks. Options = switch mode.
 * SINGLE: hold Dpad up = fl, down = bl, left = fr, right = br. Then Triangle = rolled forward, Cross = backward.
 * COMPOSITE: hold Dpad up = forward, right = strafe right, RB = turn clockwise. Then Triangle = pass, Cross = fail.
 * The sticks drive at full range (NOT capped) while no test button is held.
 */
@Config
@TeleOp(name = "Tune: V2 Drive Test", group = "Tuning")
public class V2DriveTest extends OpMode {
    /** 0-1. NaN = disabled. */
    public static double DRIVE_TEST_POWER = Double.NaN;
    /** 0-1. NaN = disabled. */
    public static double COMPOSITE_INPUT = Double.NaN;
    /** Per second. NaN = disabled. */
    public static double RAMP_PER_SEC = Double.NaN;

    /** Constants in robot/Drivetrain.java, order fl, bl, fr, br (checked by HardwareNamesSyncTest). */
    static final String[] DIR_CONSTANTS = {"FL_DIR", "BL_DIR", "FR_DIR", "BR_DIR"};

    static String directionConstantLine(String name, String direction) {
        int i = DriveCheck.indexOf(name);
        if (i < 0) throw new IllegalArgumentException("unknown motor " + name);
        return DIR_CONSTANTS[i] + " = DcMotor.Direction." + direction;
    }

    static String flipConstantLine(String name, String currentDirection) {
        String flipped = "FORWARD".equals(currentDirection) ? "REVERSE"
                : "REVERSE".equals(currentDirection) ? "FORWARD" : "?";
        return directionConstantLine(name, flipped);
    }

    /** A backward wheel gets the line to paste into Drivetrain.java. */
    static String motorAdvice(DriveCheck.Results r, String name, String currentDirection) {
        if (r.getMotor(name) == Verdict.BACKWARD) {
            return "FLIP " + name + ": " + flipConstantLine(name, currentDirection)
                    + " in robot/Drivetrain.java (protected: ask first), then re-run the COMPOSITE test";
        }
        return r.motorAdvice(name, currentDirection);
    }

    private enum Mode { SINGLE, COMPOSITE }

    private Mode mode = Mode.SINGLE;
    private boolean ok = false;
    private String error = "";
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final JogRamp ramp = new JogRamp();
    private final DriveCheck.Results results = new DriveCheck.Results();
    private int lastRunMotor = -1;
    private Composite lastComposite = null;
    private int active = -1;
    private long lastNanos = 0;
    private boolean lOptions, lTri, lCross;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        try {
            Drivetrain.getInstance().init(hardwareMap);
            for (int i = 0; i < 4; i++) motors[i] = hardwareMap.get(DcMotorEx.class, V2ConfigCheck.DRIVE_NAMES[i]);
            ok = true;
        } catch (RuntimeException e) {
            ok = false;
            error = String.valueOf(e.getMessage());
        }
    }

    @Override
    public void init_loop() {
        edges();
        show(false);
    }

    @Override
    public void loop() {
        double dt = dt();
        boolean[] e = edges();
        if (!ok) {
            show(true);
            return;
        }
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, left = gamepad1.dpad_left,
                right = gamepad1.dpad_right, rb = gamepad1.right_bumper;
        boolean anyHeld = anyPressed(up, down, left, right, rb);

        if (e[0] && !anyHeld) {
            stopAll();
            mode = (mode == Mode.SINGLE) ? Mode.COMPOSITE : Mode.SINGLE;
        }

        if (!anyHeld) {
            // No test button held: the sticks drive.
            active = -1;
            ramp.reset();
            Drivetrain.getInstance().drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
            recordResult(e[1], e[2]);
            show(true);
            return;
        }

        if (mode == Mode.SINGLE) {
            int idx = singlePressed(up, down, left, right);
            double p = 0.0;
            if (idx >= 0 && (idx == active || active < 0)) {
                active = idx;
                p = ramp.update(1.0, DRIVE_TEST_POWER, RAMP_PER_SEC, 0.0, dt);
                lastRunMotor = idx;
            } else {
                active = -1;
                ramp.reset();
            }
            for (int i = 0; i < 4; i++) {
                motors[i].setPower(i == active ? p * DriveCheck.FORWARD_SIGNS[i] : 0.0);
            }
        } else {
            int idx = singlePressed(up, right, rb);
            double in = 0.0;
            if (idx >= 0 && (idx == active || active < 0)) {
                active = idx;
                in = ramp.update(1.0, COMPOSITE_INPUT, RAMP_PER_SEC, 0.0, dt);
                lastComposite = Composite.values()[idx];
            } else {
                active = -1;
                ramp.reset();
            }
            double y = 0, x = 0, rx = 0;
            if (active == 0) y = in;
            else if (active == 1) x = in;       // strafe right
            else if (active == 2) rx = in;      // turn clockwise
            Drivetrain.getInstance().drive(y, x, rx);
        }
        show(true);
    }

    @Override
    public void stop() {
        if (ok) stopAll();
    }

    private void recordResult(boolean good, boolean bad) {
        if (!good && !bad) return;
        if (mode == Mode.SINGLE && lastRunMotor >= 0) {
            results.recordMotor(V2ConfigCheck.DRIVE_NAMES[lastRunMotor], good ? Verdict.FORWARD : Verdict.BACKWARD);
        } else if (mode == Mode.COMPOSITE && lastComposite != null) {
            results.recordComposite(lastComposite, good ? CompositeResult.PASS : CompositeResult.FAIL);
        }
    }

    private void stopAll() {
        ramp.reset();
        active = -1;
        for (DcMotorEx m : motors) if (m != null) m.setPower(0.0);
    }

    private boolean[] edges() {
        boolean o = gamepad1.options, t = gamepad1.triangle, c = gamepad1.cross;
        boolean[] e = { o && !lOptions, t && !lTri, c && !lCross };
        lOptions = o;
        lTri = t;
        lCross = c;
        return e;
    }

    private double dt() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0.0 : (now - lastNanos) / 1e9;
        lastNanos = now;
        return dt;
    }

    private void show(boolean started) {
        telemetry.addLine("══ V2 DRIVE TEST (TUNING ONLY) ══  robot ON BLOCKS");
        if (!ok) {
            telemetry.addData("DRIVETRAIN", "not configured (" + error + ")");
            telemetry.update();
            return;
        }
        telemetry.addData("MODE", (started ? mode : "INIT (nothing moves)") + "   [Options = switch, nothing held]");
        telemetry.addLine("Sticks = drive (FULL range) while no test button is held");
        telemetry.addData("Caps", String.format(Locale.US, "DRIVE_TEST_POWER %.3f  COMPOSITE_INPUT %.3f  RAMP_PER_SEC %.3f",
                DRIVE_TEST_POWER, COMPOSITE_INPUT, RAMP_PER_SEC));
        if (!JogRamp.settingsValid(mode == Mode.SINGLE ? DRIVE_TEST_POWER : COMPOSITE_INPUT, RAMP_PER_SEC, 0.0)) {
            telemetry.addLine("DISABLED: set the cap for this mode and RAMP_PER_SEC on Dashboard");
        }
        for (int i = 0; i < 4; i++) {
            String name = V2ConfigCheck.DRIVE_NAMES[i];
            String dir = String.valueOf(motors[i].getDirection());
            telemetry.addData(name, String.format(Locale.US, "dir %s  enc %d  power %.2f  | %s",
                    dir, motors[i].getCurrentPosition(), motors[i].getPower(),
                    motorAdvice(results, name, dir)));
        }
        for (Composite c : Composite.values()) {
            telemetry.addData("Composite " + c, results.compositeAdvice(c));
        }
        if (mode == Mode.SINGLE) {
            telemetry.addLine("SINGLE: hold Dpad ↑ fl, ↓ bl, ← fr, → br. Release, then △ = rolled FORWARD, ✕ = BACKWARD");
            telemetry.addData("Last run", lastRunMotor < 0 ? "-" : V2ConfigCheck.DRIVE_NAMES[lastRunMotor]);
        } else {
            telemetry.addLine("COMPOSITE (real drive()): hold Dpad ↑ forward, Dpad → strafe right, RB turn CW. Release, then △ PASS, ✕ FAIL");
            telemetry.addData("Last run", lastComposite == null ? "-" : String.valueOf(lastComposite));
        }
        telemetry.update();
    }

    // ════════════════════════════════════════════════════════════════════════
    // DRIVE CHECK LOGIC (unit-tested)
    // ════════════════════════════════════════════════════════════════════════

    /** -1 if none or more than one is pressed. */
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

    public static boolean anyPressed(boolean... pressed) {
        for (boolean p : pressed) if (p) return true;
        return false;
    }

    public static final class DriveCheck {
        private DriveCheck() {}

        /** Field names in robot/Drivetrain.java, same order as DRIVE_NAMES. */
        public static final String[] FIELD_NAMES = { "frontLeftMotor", "backLeftMotor", "frontRightMotor", "backRightMotor" };
        /** Sign each motor gets for stick forward. */
        public static final int[] FORWARD_SIGNS = { 1, 1, 1, 1 };

        public enum Verdict { NOT_RUN, FORWARD, BACKWARD }

        public enum Composite { FORWARD, STRAFE_RIGHT, TURN_CW }

        public enum CompositeResult { NOT_RUN, PASS, FAIL }

        public static final class Results {
            private final Map<String, Verdict> motor = new LinkedHashMap<>();
            private final EnumMap<Composite, CompositeResult> composite = new EnumMap<>(Composite.class);

            public Results() {
                for (String n : V2ConfigCheck.DRIVE_NAMES) motor.put(n, Verdict.NOT_RUN);
                for (Composite c : Composite.values()) composite.put(c, CompositeResult.NOT_RUN);
            }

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

            /** currentDirection is not used here; V2DriveTest.motorAdvice gives the flip advice. */
            public String motorAdvice(String name, String currentDirection) {
                Verdict v = getMotor(name);
                if (v == Verdict.BACKWARD) return "BACKWARD";
                if (v == Verdict.FORWARD) return "OK (rolls the robot forward)";
                return "not run";
            }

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

        public static int indexOf(String name) {
            for (int i = 0; i < V2ConfigCheck.DRIVE_NAMES.length; i++) if (V2ConfigCheck.DRIVE_NAMES[i].equals(name)) return i;
            return -1;
        }
    }}
