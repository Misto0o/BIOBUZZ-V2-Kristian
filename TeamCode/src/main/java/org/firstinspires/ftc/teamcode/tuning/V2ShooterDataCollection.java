package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.ShotLog;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.HiveTargets;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretAim;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.TransferMotor;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Hood;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.TurretServos;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.List;
import java.util.Locale;

/**
 * TUNING ONLY. V2 shooter data collection (Stage F Part 3), adapted from the old robot's
 * tuning/DataCollection without the spindexer. Compiles; NOT verified on hardware.
 *
 * Spin the flywheel to a Dashboard speed, set the hood on Dashboard, measure the distance with a
 * tape (turret pivot to target) and type it into Dashboard, shoot, and log the point with Cross.
 * Distance (Stage F5): the odometry distance uses the SAME helper, pivot offset and target as
 * V2TeleOp (TurretAim.distanceToUpCellIn with TurretServos.PIVOT_* and HiveTargets.createV2()).
 * Logged distance = tape if set, else odometry; the source is written to the file.
 * Logged points are printed as lines to paste into Shooter.ShooterLogicV2.ShotTables, and appended
 * to FILE_PATH on the robot.
 *
 * Every Dashboard value starts at NaN, so nothing spins until values are typed in.
 * The hood only moves once Shooter.ShooterHardware.Hood.MIN_POS / MAX_POS are set (hard-stop safety).
 * The turret is NOT used (not initialized, no power): aim with the robot heading.
 * Init sends power 0 only and no servo position (G403). FTC Dashboard is used here only.
 *
 * Controls (gamepad 1):
 *   Init: Dpad up/dn alliance BLUE / RED (for the odometry distance)
 *   Sticks           drive (robot-centric)
 *   Left bumper      toggle our up CELL (same as V2TeleOp)
 *   Right bumper     flywheel on / off
 *   Square (hold)    feed: gate open + transfer full, only while READY (through the
 *                    IntakeTransferController interlock: no gate open position = no full transfer)
 *   Right trigger    intake on while held
 *   Cross            log point (READY, a distance known, hood position sent)
 *   Triangle         undo last point
 *   Circle           kill: flywheel off, feed stops
 */
@Config
@TeleOp(name = "Tune: V2 Shooter Data", group = "Tuning")
public class V2ShooterDataCollection extends OpMode {

    // ── Dashboard values (TUNING ONLY). NaN = unset. ──
    /** Flywheel speed, ticks/s. Old robot started at 1000 (reference only). */
    public static double targetTps = Double.NaN;
    /** Hood servo position 0-1 (clamped to Hood.MIN_POS / MAX_POS). */
    public static double hoodPos = Double.NaN;
    /** Tape-measured distance, turret pivot to target, inches. */
    public static double distanceIn = Double.NaN;
    /** FlywheelController settings (find good values here for V2TeleOp). */
    public static double bangBandTps = Double.NaN;
    public static double readyTolTps = Double.NaN;
    public static double dropTolTps = Double.NaN;
    public static double readyHoldSec = Double.NaN;
    /**
     * Hard overspeed cutoff on either encoder, ticks/s (review Fix 2). NaN = flywheel refuses to run.
     * Copy the value you trust to V2TeleOp.FLYWHEEL_MAX_TPS. The mismatch limit is
     * Flywheel.MISMATCH_TPS (NaN = runs, never READY).
     */
    public static double maxTps = Double.NaN;

    public static final String FILE_PATH = "/sdcard/FIRST/v2_shot_points.txt";
    private static final double TRIGGER_PRESSED = 0.3;

    private boolean intakeOk, transferOk, gateOk;
    /** Gate + transfer for the feed, through the same interlocked controller as V2TeleOp (12/2026). */
    private IntakeTransferController feedCtl;
    private String intakeError = "", transferError = "", gateError = "";

    private FlywheelController ctl;
    private String ctlError = "";
    private double cTps, cBand, cReady, cDrop, cHold, cMax; // values the controller was built with
    private FlywheelController.Output out;
    private boolean flywheelOn = false, wasReady = false;
    private final ShotLog log = new ShotLog();
    private String logMsg = "", fileError = "";
    private boolean lastRb, lastCross, lastTriangle, lastCircle, lastLb;
    private Aliance alliance = Aliance.BLUE;
    private final HiveTargets hive = HiveTargets.createV2(); // same targets as V2TeleOp
    private double odoDistIn = Double.NaN;
    private long lastNanos = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Drivetrain.getInstance().init(hardwareMap);
        Pinpoint.INSTANCE.init(hardwareMap);
        Flywheel.INSTANCE.init(hardwareMap); // power 0 only; never throws
        Hood.INSTANCE.init(hardwareMap);     // no position; never throws
        try {
            Intake.INSTANCE.init(hardwareMap);
            intakeOk = true;
        } catch (RuntimeException e) {
            intakeError = String.valueOf(e.getMessage());
        }
        try {
            TransferMotor.INSTANCE.init(hardwareMap);
            transferOk = true;
        } catch (RuntimeException e) {
            transferError = String.valueOf(e.getMessage());
        }
        try {
            Gate.INSTANCE.init(hardwareMap); // no position
            gateOk = true;
        } catch (RuntimeException e) {
            gateError = String.valueOf(e.getMessage());
        }
        IntakeTransferController.Config fc = new IntakeTransferController.Config();
        fc.transferFullPower = TransferMotor.POWER;
        fc.transferLowPower = TransferMotor.INTAKE_TRANSFER_POWER;
        try {
            feedCtl = new IntakeTransferController(fc);
        } catch (IllegalArgumentException e) {
            transferError = "bad transfer-power constant (transfer sends 0): " + e.getMessage();
            feedCtl = new IntakeTransferController(new IntakeTransferController.Config());
        }
        rebuildController();
    }

    @Override
    public void init_loop() {
        Pinpoint.INSTANCE.periodic();
        Flywheel.INSTANCE.update(); // reads only
        if (gamepad1.dpad_up)   alliance = Aliance.BLUE;
        if (gamepad1.dpad_down) alliance = Aliance.RED;
        odoDistIn = odometryDistanceIn();
        trackButtons();
        telemetry.addLine("TUNING ONLY - Tune: V2 Shooter Data. Nothing moves until Start.");
        addTelemetry();
        telemetry.update();
    }

    @Override
    public void loop() {
        Pinpoint.INSTANCE.periodic();
        Drivetrain.getInstance().drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        if (settingsChanged()) rebuildController();

        if (gamepad1.right_bumper && !lastRb) flywheelOn = !flywheelOn;
        if (gamepad1.left_bumper && !lastLb) hive.toggle(alliance);
        odoDistIn = odometryDistanceIn();
        if (gamepad1.circle && !lastCircle) flywheelOn = false;

        // Flywheel.
        Flywheel.INSTANCE.update();
        RobotMode mode = flywheelOn ? RobotMode.SHOOT : RobotMode.INTAKE;
        // Both encoder readings (review Fix 2): control on the faster, READY needs both.
        out = ctl == null ? null : ctl.update(mode, getRuntime(), 0,
                Flywheel.INSTANCE.getVelocity1Tps(), Flywheel.INSTANCE.getVelocity2Tps());
        Flywheel.INSTANCE.setPower(out == null ? 0 : out.power);
        boolean ready = out != null && out.ready;
        if (ready && !wasReady) gamepad1.rumbleBlips(1);
        wasReady = ready;

        // Hood (after Start only; sends nothing while its limits are NaN).
        Hood.INSTANCE.command(hoodPos);

        // Feed only while READY.
        boolean feed = ready && gamepad1.square && !gamepad1.circle;
        // The held feed is the controller's fire override in SHOOT: gate open + full transfer in the same
        // loop, both from one interlocked output (no sensors here, so no automatic emptying).
        IntakeTransferController.Inputs fi = new IntakeTransferController.Inputs();
        fi.mode = RobotMode.SHOOT;
        fi.nowSec = getRuntime();
        fi.gateConfigured = gateOk && Gate.INSTANCE.isConfigured();
        fi.fireOverride = feed;
        IntakeTransferController.Output fo = feedCtl.update(fi);
        if (gateOk) Gate.INSTANCE.apply(fo);
        if (transferOk) TransferMotor.INSTANCE.apply(fo);
        if (intakeOk) {
            if (gamepad1.right_trigger > TRIGGER_PRESSED) Intake.INSTANCE.on();
            else Intake.INSTANCE.idle();
        }

        if (gamepad1.cross && !lastCross) logPoint(ready);
        if (gamepad1.triangle && !lastTriangle) {
            logMsg = log.undo() ? "undid last point" : "nothing to undo";
            if (!logMsg.startsWith("nothing")) appendFile("// UNDO last point");
        }
        trackButtons();

        addTelemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        Drivetrain.getInstance().drive(0, 0, 0);
        Flywheel.INSTANCE.stop();
        if (intakeOk) Intake.INSTANCE.idle();
        if (transferOk) TransferMotor.INSTANCE.stop();
    }

    private void logPoint(boolean ready) {
        double hood = Hood.INSTANCE.getLastPosition();
        if (!ready) { logMsg = "not logged: flywheel not READY"; return; }
        boolean tape = !Double.isNaN(distanceIn);
        double dist = tape ? distanceIn : odoDistIn;
        if (Double.isNaN(dist)) { logMsg = "not logged: no distance (tape unset, odometry NaN)"; return; }
        if (Double.isNaN(hood)) { logMsg = "not logged: no hood position sent"; return; }
        try {
            boolean replaced = log.add(dist, cTps, hood);
            logMsg = replaced ? "logged (replaced point at same distance)" : "logged";
            gamepad1.rumbleBlips(2);
            double d = ShotLog.roundDist(dist);
            appendFile(String.format(Locale.US,
                    "// t=%.1fs pose x=%.1f y=%.1f h=%.1f dist=%s (tape %.1f, odometry %.1f) %s cell %d%s",
                    getRuntime(), Pinpoint.INSTANCE.getPosX(), Pinpoint.INSTANCE.getPosY(),
                    Pinpoint.INSTANCE.getHeading(), tape ? "tape" : "odometry", distanceIn, odoDistIn,
                    alliance, hive.getUpCell(alliance), replaced ? " (replaces earlier point)" : ""));
            appendFile(String.format(Locale.US, "S: t.addPoint(%.1f, %.0f);", d, cTps));
            appendFile(String.format(Locale.US, "H: t.addPoint(%.1f, %.3f);", d, hood));
        } catch (IllegalArgumentException e) {
            logMsg = "not logged: " + e.getMessage();
        }
    }

    private void appendFile(String line) {
        try (FileWriter w = new FileWriter(new File(FILE_PATH), true)) {
            w.write(line + "\n");
            fileError = "";
        } catch (IOException | RuntimeException e) {
            fileError = String.valueOf(e.getMessage());
        }
    }

    private boolean settingsChanged() {
        return !same(cTps, targetTps) || !same(cBand, bangBandTps) || !same(cReady, readyTolTps)
                || !same(cDrop, dropTolTps) || !same(cHold, readyHoldSec) || !same(cMax, maxTps);
    }

    /** One-point table (0 in -> targetTps), queried at distance 0: a fixed tuning speed. */
    private void rebuildController() {
        cTps = targetTps;
        cBand = bangBandTps;
        cReady = readyTolTps;
        cDrop = dropTolTps;
        cHold = readyHoldSec;
        cMax = maxTps;
        ctl = null;
        ctlError = "";
        wasReady = false;
        try {
            DistanceTable t = new DistanceTable();
            if (!Double.isNaN(cTps)) t.addPoint(0, cTps);
            FlywheelController.Config c = new FlywheelController.Config();
            c.bangBandTps = cBand;
            c.readyTolTps = cReady;
            c.dropTolTps = cDrop;
            c.readyHoldSec = cHold;
            c.maxTps = cMax;
            c.mismatchTps = Flywheel.MISMATCH_TPS;
            c.mismatchHoldSec = Flywheel.MISMATCH_HOLD_SEC;   // review Run 4 (same values as V2TeleOp)
            c.minSpinupTps = Flywheel.MIN_SPINUP_TPS;         // review Run 4
            c.spinupTimeoutSec = Flywheel.SPINUP_TIMEOUT_SEC; // review Run 4
            ctl = new FlywheelController(c, t);
        } catch (IllegalArgumentException e) {
            ctlError = String.valueOf(e.getMessage()); // flywheel stays at power 0
        }
    }

    private static boolean same(double a, double b) {
        return Double.compare(a, b) == 0; // NaN equals NaN here
    }

    /** Same helper, pivot offset and target as V2TeleOp. NaN while the CELL point or pivot is unset. */
    private double odometryDistanceIn() {
        return TurretAim.distanceToUpCellIn(Pinpoint.INSTANCE.getPosX(), Pinpoint.INSTANCE.getPosY(),
                Pinpoint.INSTANCE.getHeading(), TurretServos.PIVOT_FORWARD_IN, TurretServos.PIVOT_LEFT_IN,
                hive, alliance);
    }

    private void trackButtons() {
        lastRb = gamepad1.right_bumper;
        lastLb = gamepad1.left_bumper;
        lastCross = gamepad1.cross;
        lastTriangle = gamepad1.triangle;
        lastCircle = gamepad1.circle;
    }

    private void addTelemetry() {
        long now = System.nanoTime();
        double loopMs = lastNanos == 0 ? Double.NaN : (now - lastNanos) / 1e6;
        lastNanos = now;
        Flywheel f = Flywheel.INSTANCE;
        Hood h = Hood.INSTANCE;

        telemetry.addLine("TUNING ONLY | RB flywheel | LB cell | Sq feed | Cross log | Tri undo | O kill");
        telemetry.addData("Loop (ms)", "%.1f", loopMs);

        telemetry.addLine("-- FLYWHEEL --");
        if (!f.isConfigured()) {
            telemetry.addLine("not configured (" + f.getError() + ")");
        } else {
            telemetry.addData("On", flywheelOn);
            telemetry.addData("Status", ctl == null ? "invalid settings: " + ctlError
                    : out == null ? "-" : String.valueOf(out.status));
            telemetry.addData("Target (tps)", "%.0f", cTps);
            telemetry.addData("Motor 1 / 2 (tps)", "%.0f / %.0f", f.getVelocity1Tps(), f.getVelocity2Tps());
            telemetry.addData("Average (tps) / RPM", "%.0f / %.0f", f.getMeasuredTps(), f.getRpm());
            if (f.isMismatch()) telemetry.addLine(Double.isNaN(Flywheel.MISMATCH_HOLD_SEC)
                    ? "ENCODER MISMATCH: never READY (MISMATCH_HOLD_SEC unset: no power cut)"
                    : "ENCODER MISMATCH: power 0 if it lasts MISMATCH_HOLD_SEC");
            if (Double.isNaN(maxTps)) telemetry.addLine("maxTps UNSET: flywheel off");
            if (Double.isNaN(Flywheel.MISMATCH_TPS)) telemetry.addLine("MISMATCH_TPS UNSET: never READY");
            if (Double.isNaN(Flywheel.MIN_SPINUP_TPS) || Double.isNaN(Flywheel.SPINUP_TIMEOUT_SEC)) {
                telemetry.addLine("SPIN-UP CHECK UNSET (Flywheel.MIN_SPINUP_TPS / SPINUP_TIMEOUT_SEC): flywheel off");
            }
            telemetry.addData("Power", "%.2f", f.getLastPower());
        }

        telemetry.addLine("-- HOOD --");
        if (!h.isPresent()) telemetry.addLine("not configured (" + h.getError() + ")");
        else if (!h.isConfigured()) telemetry.addLine("hood limits unset (Hood.MIN_POS / MAX_POS): nothing sent");
        else telemetry.addData("Sent position", "%.3f (requested %.3f)", h.getLastPosition(), hoodPos);

        telemetry.addLine("-- FEED --");
        telemetry.addData("Intake", intakeOk ? "ok" : "not configured (" + intakeError + ")");
        telemetry.addData("Transfer", !transferOk ? "not configured (" + transferError + ")"
                : TransferMotor.isPowerSet() ? "ok" : "POWER unset: sends 0");
        telemetry.addData("Gate", !gateOk ? "not configured (" + gateError + ")"
                : Gate.INSTANCE.isConfigured() ? "ok" : "OPEN_POS unset: stays closed, feed blocked");

        telemetry.addLine("-- POSITION --");
        telemetry.addData("Alliance / up CELL", "%s / %d", alliance, hive.getUpCell(alliance));
        telemetry.addData("Distance tape (in)", "%.1f", distanceIn);
        telemetry.addData("Distance odometry (in)", Double.isNaN(odoDistIn)
                ? "NaN (CELL point / pivot unset)" : String.format(Locale.US, "%.1f", odoDistIn));
        telemetry.addData("Tape - odometry (in)", "%.1f", distanceIn - odoDistIn);
        telemetry.addData("Logged distance source", !Double.isNaN(distanceIn) ? "tape"
                : !Double.isNaN(odoDistIn) ? "odometry" : "none");
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.1f",
                Pinpoint.INSTANCE.getPosX(), Pinpoint.INSTANCE.getPosY(), Pinpoint.INSTANCE.getHeading());

        telemetry.addLine("-- LOGGED POINTS (paste into ShotTables) --");
        telemetry.addData("Points", log.size());
        if (!logMsg.isEmpty()) telemetry.addData("Last", logMsg);
        if (!fileError.isEmpty()) telemetry.addData("File error", fileError);
        List<String> s = log.speedLines(), hl = log.hoodLines();
        for (int i = 0; i < s.size(); i++) {
            telemetry.addData("S" + i, s.get(i));
            telemetry.addData("H" + i, hl.get(i));
        }
    }
}
