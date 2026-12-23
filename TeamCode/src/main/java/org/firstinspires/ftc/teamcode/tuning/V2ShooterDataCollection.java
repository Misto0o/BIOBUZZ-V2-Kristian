package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.Utils.Automation.IntakeTransferController;
import org.firstinspires.ftc.teamcode.Utils.Automation.RobotMode;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.DistanceTable;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterLogicV2.FlywheelController;
import org.firstinspires.ftc.teamcode.robot.V2Turret;
import org.firstinspires.ftc.teamcode.robot.V2Turret.HiveTargets;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretAim;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Transfer;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Hood;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretServos;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretTargetSelector;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * TUNING ONLY. Collects shot data for ShotTables. NOT verified on the robot.
 * Set speed and hood on Dashboard, shoot, then press Cross (went in) or Dpad left (missed).
 * The distance is distanceIn (tape) if set, else from odometry. Every shot is also saved to FILE_PATH.
 * The turret aims while the flywheel is on and parks forward while it is off
 * (V2 TeleOp tracks all the time). Unset parts don't move.
 */
@Config
@TeleOp(name = "Tune: V2 Shooter Data", group = "Tuning")
public class V2ShooterDataCollection extends OpMode {
    // Dashboard values. NaN = unset.
    /** Ticks/s. The old robot started at 1000. */
    public static double targetTps = Double.NaN;
    /** 0-1, kept inside Hood.MIN_POS / MAX_POS. */
    public static double hoodPos = Double.NaN;
    /** Tape distance, turret pivot to target, inches. */
    public static double distanceIn = Double.NaN;
    /** Copy the values that work to V2TeleOp. */
    public static double bangBandTps = Double.NaN;
    public static double readyTolTps = Double.NaN;
    public static double dropTolTps = Double.NaN;
    public static double readyHoldSec = Double.NaN;
    /** Overspeed cutoff, ticks/s. NaN = flywheel off. */
    public static double maxTps = Double.NaN;

    public static final String FILE_PATH = "/sdcard/FIRST/v2_shot_points.txt";
    private static final double TRIGGER_PRESSED = 0.3;

    public static final String[] BUTTONS = {
            "Sticks = drive   Init: Dpad up / down = BLUE / RED",
            "INIT: hold Cross = home turret (turret facing forward, toward the intake)",
            "RB = flywheel + turret aim on / off   Circle = kill flywheel, feed, turret   LB = up CELL",
            "Hold Square = feed (only when READY)   Hold Right trigger = intake",
            "Cross = shot MADE   Dpad left = shot MISSED   Triangle = undo last",
    };

    private boolean driveOk, pinpointOk;
    private String driveError = "", pinpointError = "";
    private boolean intakeOk, transferOk, gateOk;
    private IntakeTransferController feedCtl;
    private String intakeError = "", transferError = "", gateError = "";

    private boolean turretOk = false, turretKilled = false;
    private String turretError = "";
    private String turretStatus = "-";
    private double turretTargetDeg = Double.NaN;

    private FlywheelController ctl;
    private String ctlError = "";
    private double cTps, cBand, cReady, cDrop, cHold, cMax; // values the controller was built with
    private FlywheelController.Output out;
    private boolean flywheelOn = false, wasReady = false;
    private final ShotLog log = new ShotLog();
    private String logMsg = "", fileError = "";
    private boolean lastRb, lastCross, lastTriangle, lastCircle, lastLb, lastDpadLeft;
    private Aliance alliance = Aliance.BLUE;
    private final HiveTargets hive = HiveTargets.createV2();
    private double odoDistIn = Double.NaN;
    private long lastNanos = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        try {
            Drivetrain.getInstance().init(hardwareMap);
            driveOk = true;
        } catch (RuntimeException e) {
            driveError = String.valueOf(e.getMessage());
        }
        try {
            Pinpoint.INSTANCE.init(hardwareMap);
            pinpointOk = true;
        } catch (RuntimeException e) {
            pinpointError = String.valueOf(e.getMessage());
        }
        Flywheel.INSTANCE.init(hardwareMap);
        Hood.INSTANCE.init(hardwareMap);
        try {
            Intake.INSTANCE.init(hardwareMap);
            intakeOk = true;
        } catch (RuntimeException e) {
            intakeError = String.valueOf(e.getMessage());
        }
        try {
            Transfer.INSTANCE.init(hardwareMap);
            transferOk = true;
        } catch (RuntimeException e) {
            transferError = String.valueOf(e.getMessage());
        }
        try {
            Gate.INSTANCE.init(hardwareMap);
            gateOk = true;
        } catch (RuntimeException e) {
            gateError = String.valueOf(e.getMessage());
        }
        try {
            TurretServos.INSTANCE.init(hardwareMap);
            turretOk = true;
        } catch (RuntimeException e) {
            turretError = String.valueOf(e.getMessage());
        }
        IntakeTransferController.Config fc = new IntakeTransferController.Config();
        fc.transferFullPower = Transfer.POWER;
        fc.transferLowPower = Transfer.INTAKE_TRANSFER_POWER;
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
        if (pinpointOk) Pinpoint.INSTANCE.periodic();
        Flywheel.INSTANCE.update();
        if (turretOk) {
            TurretServos.INSTANCE.observe();
            if (gamepad1.cross) TurretServos.INSTANCE.home(TurretEncoderTracker.HOME_ANGLE_DEG);
        }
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
        // Drive first, so nothing else can stop it.
        if (driveOk) Drivetrain.getInstance().drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        if (pinpointOk) Pinpoint.INSTANCE.periodic();

        if (settingsChanged()) rebuildController();

        if (gamepad1.right_bumper && !lastRb) flywheelOn = !flywheelOn;
        if (gamepad1.left_bumper && !lastLb) hive.toggle(alliance);
        odoDistIn = odometryDistanceIn();
        if (gamepad1.circle && !lastCircle) {
            flywheelOn = false;
            turretKilled = true;
        }
        if (flywheelOn) turretKilled = false;

        Flywheel.INSTANCE.update();
        RobotMode mode = flywheelOn ? RobotMode.SHOOT : RobotMode.INTAKE;
        out = ctl == null ? null : ctl.update(mode, getRuntime(), 0,
                Flywheel.INSTANCE.getVelocity1Tps(), Flywheel.INSTANCE.getVelocity2Tps());
        Flywheel.INSTANCE.setPower(out == null ? 0 : out.power);
        boolean ready = out != null && out.ready;
        if (ready && !wasReady) gamepad1.rumbleBlips(1);
        wasReady = ready;

        turretStep(mode);

        Hood.INSTANCE.command(hoodPos);

        boolean feed = ready && gamepad1.square && !gamepad1.circle;
        // Fires through the same gate / transfer safety rule as the match code.
        IntakeTransferController.Inputs fi = new IntakeTransferController.Inputs();
        fi.mode = RobotMode.SHOOT;
        fi.nowSec = getRuntime();
        fi.gateConfigured = gateOk && Gate.INSTANCE.isConfigured();
        fi.fireOverride = feed;
        IntakeTransferController.Output fo = feedCtl.update(fi);
        if (gateOk) Gate.INSTANCE.apply(fo);
        if (transferOk) Transfer.INSTANCE.apply(fo);
        if (intakeOk) {
            if (gamepad1.right_trigger > TRIGGER_PRESSED) Intake.INSTANCE.on();
            else Intake.INSTANCE.idle();
        }

        if (gamepad1.cross && !lastCross) logShot(ready, true);
        else if (gamepad1.dpad_left && !lastDpadLeft) logShot(ready, false);
        if (gamepad1.triangle && !lastTriangle) {
            logMsg = log.undo() ? "undid last shot" : "nothing to undo";
            if (!logMsg.startsWith("nothing")) appendFile("// UNDO last shot");
        }
        trackButtons();

        addTelemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        if (driveOk) Drivetrain.getInstance().drive(0, 0, 0);
        Flywheel.INSTANCE.stop();
        if (intakeOk) Intake.INSTANCE.idle();
        if (transferOk) Transfer.INSTANCE.stop();
        if (turretOk) TurretServos.INSTANCE.stop();
    }

    /** Flywheel on = aim at our up CELL, off = park. No target after Circle. */
    private void turretStep(RobotMode mode) {
        if (!turretOk) return;
        TurretServos t = TurretServos.INSTANCE;
        TurretTargetSelector.Result aim = TurretTargetSelector.select(posX(), posY(), heading(), alliance, hive,
                TurretServos.PIVOT_FORWARD_IN, TurretServos.PIVOT_LEFT_IN,
                TurretServos.MIN_DEG, TurretServos.MAX_DEG, t.getAngleDeg(), t.isHomed());
        boolean on = mode == RobotMode.SHOOT;
        turretStatus = on ? String.valueOf(aim.status) : "PARKED";
        turretTargetDeg = TurretTools.shooterDataTarget(on, aim.targetDeg);
        t.setTargetDeg(turretKilled ? Double.NaN : turretTargetDeg); // NaN = power 0
        t.periodic();
    }

    private void logShot(boolean ready, boolean made) {
        double hood = Hood.INSTANCE.getLastPosition();
        if (!ready) { logMsg = "not logged: flywheel not READY"; return; }
        boolean tape = !Double.isNaN(distanceIn);
        double dist = tape ? distanceIn : odoDistIn;
        if (Double.isNaN(dist)) { logMsg = "not logged: no distance (tape unset, odometry NaN)"; return; }
        if (Double.isNaN(hood)) { logMsg = "not logged: no hood position sent"; return; }
        try {
            boolean replaced = false;
            if (made) replaced = log.add(dist, cTps, hood);
            else log.addMiss(dist, cTps, hood);
            logMsg = !made ? "logged MISSED" : replaced ? "logged MADE (replaced shot at same distance)" : "logged MADE";
            gamepad1.rumbleBlips(made ? 2 : 3);
            double d = ShotLog.roundDist(dist);
            appendFile(String.format(Locale.US,
                    "// %s t=%.1fs pose x=%.1f y=%.1f h=%.1f dist=%s (tape %.1f, odometry %.1f) %s cell %d%s",
                    made ? "MADE" : "MISSED", getRuntime(), posX(), posY(),
                    heading(), tape ? "tape" : "odometry", distanceIn, odoDistIn,
                    alliance, hive.getUpCell(alliance), replaced ? " (replaces earlier point)" : ""));
            if (!made) { // a comment, so a miss can't be pasted into the tables
                appendFile(String.format(Locale.US, "// MISSED: dist %.1f, tps %.0f, hood %.3f", d, cTps, hood));
                return;
            }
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

    /** A one-point table makes the target a fixed speed. */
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
            c.mismatchHoldSec = Flywheel.MISMATCH_HOLD_SEC;
            c.minSpinupTps = Flywheel.MIN_SPINUP_TPS;
            c.spinupTimeoutSec = Flywheel.SPINUP_TIMEOUT_SEC;
            ctl = new FlywheelController(c, t);
        } catch (IllegalArgumentException e) {
            ctlError = String.valueOf(e.getMessage());
        }
    }

    private static boolean same(double a, double b) {
        return Double.compare(a, b) == 0; // NaN equals NaN here
    }

    private double odometryDistanceIn() {
        if (!pinpointOk) return Double.NaN;
        return TurretAim.distanceToUpCellIn(Pinpoint.INSTANCE.getPosX(), Pinpoint.INSTANCE.getPosY(),
                Pinpoint.INSTANCE.getHeading(), TurretServos.PIVOT_FORWARD_IN, TurretServos.PIVOT_LEFT_IN,
                hive, alliance);
    }

    // NaN without a Pinpoint.
    private double posX() { return pinpointOk ? Pinpoint.INSTANCE.getPosX() : Double.NaN; }
    private double posY() { return pinpointOk ? Pinpoint.INSTANCE.getPosY() : Double.NaN; }
    private double heading() { return pinpointOk ? Pinpoint.INSTANCE.getHeading() : Double.NaN; }

    private void trackButtons() {
        lastRb = gamepad1.right_bumper;
        lastLb = gamepad1.left_bumper;
        lastCross = gamepad1.cross;
        lastTriangle = gamepad1.triangle;
        lastCircle = gamepad1.circle;
        lastDpadLeft = gamepad1.dpad_left;
    }

    private void addTelemetry() {
        long now = System.nanoTime();
        double loopMs = lastNanos == 0 ? Double.NaN : (now - lastNanos) / 1e6;
        lastNanos = now;
        Flywheel f = Flywheel.INSTANCE;
        Hood h = Hood.INSTANCE;

        telemetry.addLine("TUNING ONLY");
        for (String b : BUTTONS) telemetry.addLine(b);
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

        telemetry.addLine("-- TURRET --");
        if (!turretOk) {
            telemetry.addLine("not configured (" + turretError + ")");
        } else {
            TurretServos t = TurretServos.INSTANCE;
            telemetry.addData("Turret", "%s, homed %s, power %.2f", turretKilled ? "KILLED (RB to restart)"
                    : turretStatus, t.isHomed(), t.getLastPower());
            telemetry.addData("Angle / target (deg)", "%.1f / %.1f", t.getAngleDeg(), turretTargetDeg);
            if (t.getGuardStatus() != V2Turret.GuardStatus.OK) {
                telemetry.addLine("TURRET GUARD " + t.getGuardStatus() + ": power 0");
            }
        }

        telemetry.addLine("-- FEED --");
        telemetry.addData("Intake", intakeOk ? "ok" : "not configured (" + intakeError + ")");
        telemetry.addData("Transfer", !transferOk ? "not configured (" + transferError + ")"
                : Transfer.isPowerSet() ? "ok" : "POWER unset: sends 0");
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
                posX(), posY(), heading());
        if (!pinpointOk) telemetry.addLine("PINPOINT: not configured (" + pinpointError + "): use the tape distance");
        if (!driveOk) telemetry.addLine("DRIVE: not configured (" + driveError + ")");

        telemetry.addLine("-- MADE SHOTS (paste into ShotTables) --");
        telemetry.addData("Made / missed", "%d / %d", log.size(), log.missCount());
        if (!logMsg.isEmpty()) telemetry.addData("Last", logMsg);
        if (!fileError.isEmpty()) telemetry.addData("File error", fileError);
        List<String> s = log.speedLines(), hl = log.hoodLines();
        for (int i = 0; i < s.size(); i++) {
            telemetry.addData("S" + i, s.get(i));
            telemetry.addData("H" + i, hl.get(i));
        }
        telemetry.addLine("-- MISSED SHOTS --");
        for (String m : log.missLines()) telemetry.addLine(m);
    }

    // ════════════════════════════════════════════════════════════════════════
    // SHOT LOG
    // ════════════════════════════════════════════════════════════════════════

    /**
     * MADE shots become the lines to paste into ShotTables; MISSED shots are only listed.
     * A new MADE shot at the same distance (to 0.1 in) replaces the old one, because a table can't hold duplicates.
     */
    public static final class ShotLog {
        private static final class Point {
            final double distIn, tps, hoodPos;

            Point(double distIn, double tps, double hoodPos) {
                if (!V2Turret.finite(distIn) || distIn < 0) {
                    throw new IllegalArgumentException("distIn must be finite >= 0, got " + distIn);
                }
                if (!V2Turret.positive(tps)) throw new IllegalArgumentException("tps must be finite > 0, got " + tps);
                if (!V2Turret.finite(hoodPos) || hoodPos < 0 || hoodPos > 1) {
                    throw new IllegalArgumentException("hoodPos must be within 0-1, got " + hoodPos);
                }
                this.distIn = roundDist(distIn);
                this.tps = tps;
                this.hoodPos = hoodPos;
            }
        }

        private final List<Point> made = new ArrayList<>();    // sorted by distIn
        private final List<Point> missed = new ArrayList<>();  // in logging order
        private final List<Point> order = new ArrayList<>();   // both, in logging order, for undo

        /** True if it replaced a shot at the same distance. */
        public boolean add(double distIn, double tps, double hoodPos) {
            Point p = new Point(distIn, tps, hoodPos);
            int i = 0;
            while (i < made.size() && made.get(i).distIn < p.distIn) i++;
            boolean replaced = i < made.size() && made.get(i).distIn == p.distIn;
            if (replaced) order.remove(made.remove(i));
            made.add(i, p);
            order.add(p);
            return replaced;
        }

        public void addMiss(double distIn, double tps, double hoodPos) {
            Point p = new Point(distIn, tps, hoodPos);
            missed.add(p);
            order.add(p);
        }

        /** Removes the last shot, made or missed. */
        public boolean undo() {
            if (order.isEmpty()) return false;
            Point p = order.remove(order.size() - 1);
            if (!made.remove(p)) missed.remove(p);
            return true;
        }

        public int size() { return made.size(); }

        public int missCount() { return missed.size(); }

        public List<String> speedLines() {
            List<String> out = new ArrayList<>();
            for (Point p : made) out.add(String.format(Locale.US, "t.addPoint(%.1f, %.0f);", p.distIn, p.tps));
            return out;
        }

        public List<String> hoodLines() {
            List<String> out = new ArrayList<>();
            for (Point p : made) out.add(String.format(Locale.US, "t.addPoint(%.1f, %.3f);", p.distIn, p.hoodPos));
            return out;
        }

        public List<String> missLines() {
            List<String> out = new ArrayList<>();
            for (Point p : missed) {
                out.add(String.format(Locale.US, "%.1f in, %.0f tps, hood %.3f", p.distIn, p.tps, p.hoodPos));
            }
            return out;
        }

        public static double roundDist(double distIn) {
            return Math.round(distIn * 10.0) / 10.0;
        }
    }
}
