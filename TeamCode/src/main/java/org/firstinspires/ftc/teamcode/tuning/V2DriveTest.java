package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.DriveCheck;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.DriveCheck.Composite;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.DriveCheck.CompositeResult;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.DriveCheck.Verdict;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.ProtectedNames;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretTuning.JogRamp;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;

import java.util.Locale;

/**
 * TUNING ONLY. V2 drivetrain direction test (Stage J). Compiles; NOT verified on hardware.
 * Uses FTC Dashboard for the caps only.
 *
 * Drivetrain.init() sets the directions and BRAKE (unchanged code, no power). This OpMode then
 * gets the same 4 motors by name to run ONE at a time (bypassing Drivetrain.drive()) and to read
 * encoders. COMPOSITE mode uses the real Drivetrain.drive() at a capped input.
 *
 * Safety: nothing moves in init. Robot on blocks. Caps start NaN (= disabled). Held buttons only;
 * power ramps up and drops to 0 on release. More than one button held = nothing runs.
 *
 * Controls (gamepad 1, after Start). Options = switch mode (only while nothing is held).
 *   SINGLE:    hold Dpad up = fl, down = bl, left = fr, right = br (each at cap x its stick-forward sign)
 *              then Triangle = that wheel rolled the robot FORWARD, Cross = BACKWARD
 *   COMPOSITE: hold Dpad up = forward, Dpad right = strafe right, RB = turn clockwise
 *              then Triangle = PASS, Cross = FAIL
 */
@Config
@TeleOp(name = "Tune: V2 Drive Test", group = "Tuning")
public class V2DriveTest extends OpMode {

    /** SINGLE mode motor power cap, 0-1. NaN = disabled. */
    public static double DRIVE_TEST_POWER = Double.NaN;
    /** COMPOSITE mode drive() input cap, 0-1. NaN = disabled. */
    public static double COMPOSITE_INPUT = Double.NaN;
    /** Ramp-up rate (per second) for both modes. NaN = disabled. */
    public static double RAMP_PER_SEC = Double.NaN;

    /**
     * The direction constants in robot/Drivetrain.java, in ProtectedNames.DRIVE order (fl, bl, fr, br).
     * HardwareNamesSyncTest checks that each motor's setDirection uses its own constant.
     */
    static final String[] DIR_CONSTANTS = {"FL_DIR", "BL_DIR", "FR_DIR", "BR_DIR"};

    /** The constant line as written in Drivetrain.java, e.g. "FL_DIR = DcMotor.Direction.REVERSE". */
    static String directionConstantLine(String name, String direction) {
        int i = DriveCheck.indexOf(name);
        if (i < 0) throw new IllegalArgumentException("unknown motor " + name);
        return DIR_CONSTANTS[i] + " = DcMotor.Direction." + direction;
    }

    /** The constant line with the opposite direction ("?" if the current one is not FORWARD / REVERSE). */
    static String flipConstantLine(String name, String currentDirection) {
        String flipped = "FORWARD".equals(currentDirection) ? "REVERSE"
                : "REVERSE".equals(currentDirection) ? "FORWARD" : "?";
        return directionConstantLine(name, flipped);
    }

    /** Per-motor advice; a BACKWARD wheel gets the Drivetrain.java constant line to paste. */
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
            Drivetrain.getInstance().init(hardwareMap); // directions + BRAKE only, no power
            for (int i = 0; i < 4; i++) motors[i] = hardwareMap.get(DcMotorEx.class, ProtectedNames.DRIVE[i]);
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
        boolean anyHeld = BringUpLogic.anyPressed(up, down, left, right, rb);

        if (e[0] && !anyHeld) {
            stopAll();
            mode = (mode == Mode.SINGLE) ? Mode.COMPOSITE : Mode.SINGLE;
        }

        if (mode == Mode.SINGLE) {
            int idx = BringUpLogic.singlePressed(up, down, left, right);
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
            if (lastRunMotor >= 0 && active < 0) {
                String name = ProtectedNames.DRIVE[lastRunMotor];
                if (e[1]) results.recordMotor(name, Verdict.FORWARD);
                if (e[2]) results.recordMotor(name, Verdict.BACKWARD);
            }
        } else {
            int idx = BringUpLogic.singlePressed(up, right, rb);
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
            if (active == 0) y = in;            // forward
            else if (active == 1) x = in;       // strafe right (stick right, as V2TeleOp)
            else if (active == 2) rx = in;      // turn clockwise (right stick right, as V2TeleOp)
            Drivetrain.getInstance().drive(y, x, rx);
            if (lastComposite != null && active < 0) {
                if (e[1]) results.recordComposite(lastComposite, CompositeResult.PASS);
                if (e[2]) results.recordComposite(lastComposite, CompositeResult.FAIL);
            }
        }
        show(true);
    }

    @Override
    public void stop() {
        if (ok) stopAll();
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
        telemetry.addData("Caps", String.format(Locale.US, "DRIVE_TEST_POWER %s  COMPOSITE_INPUT %s  RAMP_PER_SEC %s",
                BringUpLogic.num3(DRIVE_TEST_POWER), BringUpLogic.num3(COMPOSITE_INPUT), BringUpLogic.num3(RAMP_PER_SEC)));
        if (!JogRamp.settingsValid(mode == Mode.SINGLE ? DRIVE_TEST_POWER : COMPOSITE_INPUT, RAMP_PER_SEC, 0.0)) {
            telemetry.addLine("DISABLED: set the cap for this mode and RAMP_PER_SEC on Dashboard");
        }
        for (int i = 0; i < 4; i++) {
            String name = ProtectedNames.DRIVE[i];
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
            telemetry.addData("Last run", lastRunMotor < 0 ? "-" : ProtectedNames.DRIVE[lastRunMotor]);
        } else {
            telemetry.addLine("COMPOSITE (real drive()): hold Dpad ↑ forward, Dpad → strafe right, RB turn CW. Release, then △ PASS, ✕ FAIL");
            telemetry.addData("Last run", lastComposite == null ? "-" : String.valueOf(lastComposite));
        }
        telemetry.update();
    }
}
