package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.Kind;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.Presence;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.ProtectedNames;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.BallCounter;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.BallSensors;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.TransferMotor;
import org.firstinspires.ftc.teamcode.Vision.Vision.ThriftyCam;
import org.firstinspires.ftc.teamcode.robot.Leds.PrismLeds;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Hood;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.AnalogTurretEncoder;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.TurretServos;
import org.firstinspires.ftc.teamcode.robot.Intake.Wedge;

import java.util.Locale;
import java.util.SortedSet;
import java.util.TreeSet;

/**
 * TUNING ONLY. V2 configuration bring-up check (Stage J). Compiles; NOT verified on hardware.
 * No FTC Dashboard.
 *
 * For every hardware name the code uses (BUILD_DAY_CHECKLIST.md section 0.1), looks it up in its
 * own try/catch and reports FOUND / MISSING / WRONG TYPE, with live readings.
 *
 * NO ACTUATOR COMMANDS AT ALL: no setPower, setPosition, setDirection, setMode or
 * setZeroPowerBehavior. Motors and servos are only looked up (motor encoder counts are read).
 * Digital devices (entryBeam, exitSensor1..4) are only read with getState() (no setMode; REV hub
 * digital channels start as inputs); each exit sensor also shows its channel vs the Pin 0 channel.
 * The Prism and the webcam are only looked up (nothing sent, no camera stream).
 * Limelight: Triangle calls start() (polling, not an actuator), Square reads getStatus() once
 * (a network request, so only on a press); stop() is always called on exit if it was started.
 */
@TeleOp(name = "Tune: V2 Config Check", group = "Tuning")
public class V2ConfigCheck extends OpMode {

    /** One hardware name the code uses. */
    public static final class Entry {
        public final String name;
        public final Kind kind;
        public final Class<? extends HardwareDevice> type;
        public final String source;

        Entry(String name, Kind kind, Class<? extends HardwareDevice> type, String source) {
            this.name = name;
            this.kind = kind;
            this.type = type;
            this.source = source;
        }
    }

    /** The 24 names, from the robot constants where they are public (ball-count rework: 4 REV color sensors out; entryBeam, exitSensor1..4, prism, Webcam 1 in; turret 3 -> 2 servos: turretServoC out). */
    public static final Entry[] ENTRIES = {
            new Entry(ProtectedNames.DRIVE[0], Kind.MOTOR, DcMotor.class, "robot/Drivetrain"),
            new Entry(ProtectedNames.DRIVE[1], Kind.MOTOR, DcMotor.class, "robot/Drivetrain"),
            new Entry(ProtectedNames.DRIVE[2], Kind.MOTOR, DcMotor.class, "robot/Drivetrain"),
            new Entry(ProtectedNames.DRIVE[3], Kind.MOTOR, DcMotor.class, "robot/Drivetrain"),
            new Entry(ProtectedNames.INTAKE, Kind.MOTOR, DcMotor.class, "robot/Intake"),
            new Entry(TransferMotor.NAME, Kind.MOTOR, DcMotor.class, "TransferMotor.NAME"),
            new Entry(Flywheel.MOTOR1_NAME, Kind.MOTOR, DcMotor.class, "Flywheel.MOTOR1_NAME"),
            new Entry(Flywheel.MOTOR2_NAME, Kind.MOTOR, DcMotor.class, "Flywheel.MOTOR2_NAME"),
            new Entry(TurretServos.SERVO_NAMES[0], Kind.CRSERVO, CRServo.class, "TurretServos.SERVO_NAMES[0]"),
            new Entry(TurretServos.SERVO_NAMES[1], Kind.CRSERVO, CRServo.class, "TurretServos.SERVO_NAMES[1]"),
            new Entry(Gate.NAME, Kind.SERVO, Servo.class, "Gate.NAME"),
            new Entry(Hood.NAME, Kind.SERVO, Servo.class, "Hood.NAME"),
            new Entry(Wedge.LEFT_NAME, Kind.SERVO, Servo.class, "Wedge.LEFT_NAME"),
            new Entry(Wedge.RIGHT_NAME, Kind.SERVO, Servo.class, "Wedge.RIGHT_NAME"),
            new Entry(ProtectedNames.PINPOINT, Kind.PINPOINT, GoBildaPinpointDriver.class, "robot/Pinpoint"),
            new Entry(BallSensors.ENTRY_NAME, Kind.DIGITAL, DigitalChannel.class, "BallSensors.ENTRY_NAME"),
            new Entry(BallSensors.EXIT_NAMES[0], Kind.DIGITAL, DigitalChannel.class, "BallSensors.EXIT_NAMES[0]"),
            new Entry(BallSensors.EXIT_NAMES[1], Kind.DIGITAL, DigitalChannel.class, "BallSensors.EXIT_NAMES[1]"),
            new Entry(BallSensors.EXIT_NAMES[2], Kind.DIGITAL, DigitalChannel.class, "BallSensors.EXIT_NAMES[2]"),
            new Entry(BallSensors.EXIT_NAMES[3], Kind.DIGITAL, DigitalChannel.class, "BallSensors.EXIT_NAMES[3]"),
            new Entry(PrismLeds.NAME, Kind.PRISM, GoBildaPrismDriver.class, "PrismLeds.NAME"),
            new Entry(ThriftyCam.WEBCAM_NAME, Kind.WEBCAM, WebcamName.class, "ThriftyCam.WEBCAM_NAME"),
            new Entry(TurretServos.ENCODER_NAME, Kind.ANALOG, AnalogInput.class, "TurretServos.ENCODER_NAME"),
            new Entry(ProtectedNames.LIMELIGHT, Kind.LIMELIGHT, Limelight3A.class, "Vision/Limelight"),
    };

    private final Presence[] presence = new Presence[ENTRIES.length];
    private final HardwareDevice[] device = new HardwareDevice[ENTRIES.length];
    private final String[] detail = new String[ENTRIES.length];
    private final SortedSet<String> unused = new TreeSet<>();
    private Limelight3A limelight;
    private boolean limelightStarted = false;
    private String limelightStatus = "not read (Square)";
    private boolean lTri, lSquare;

    @Override
    public void init() {
        for (int i = 0; i < ENTRIES.length; i++) {
            Entry e = ENTRIES[i];
            try {
                HardwareDevice d = hardwareMap.get(e.name); // any type; lookup only
                if (e.type.isInstance(d)) {
                    presence[i] = Presence.FOUND;
                    device[i] = d;
                    detail[i] = "";
                } else {
                    presence[i] = Presence.WRONG_TYPE;
                    detail[i] = "is " + d.getClass().getSimpleName();
                }
            } catch (RuntimeException ex) {
                presence[i] = Presence.MISSING;
                detail[i] = "";
            }
            if (e.kind == Kind.LIMELIGHT && presence[i] == Presence.FOUND) limelight = (Limelight3A) device[i];
        }
        try {
            unused.addAll(hardwareMap.getAllNames(HardwareDevice.class));
            for (Entry e : ENTRIES) unused.remove(e.name);
        } catch (RuntimeException ex) {
            unused.add("(could not list: " + ex.getMessage() + ")");
        }
    }

    @Override
    public void init_loop() { run(); }

    @Override
    public void loop() { run(); }

    @Override
    public void stop() {
        if (limelight != null && limelightStarted) {
            try {
                limelight.stop();
            } catch (RuntimeException ignored) {
                // nothing else to do on exit
            }
            limelightStarted = false;
        }
    }

    private void run() {
        boolean tri = gamepad1.triangle, sq = gamepad1.square;
        if (limelight != null && tri && !lTri && !limelightStarted) {
            try {
                limelight.start();
                limelightStarted = true;
            } catch (RuntimeException ex) {
                limelightStatus = "start failed: " + ex.getMessage();
            }
        }
        if (limelight != null && sq && !lSquare) {
            try {
                LLStatus s = limelight.getStatus();
                limelightStatus = String.format(Locale.US, "name %s, pipeline %d (%s), fps %.0f, temp %.0f, cpu %.0f",
                        s.getName(), s.getPipelineIndex(), s.getPipelineType(), s.getFps(), s.getTemp(), s.getCpu());
            } catch (RuntimeException ex) {
                limelightStatus = "status failed: " + ex.getMessage();
            }
        }
        lTri = tri;
        lSquare = sq;

        telemetry.addLine("══ V2 CONFIG CHECK (TUNING ONLY) ══  no actuator commands");
        BringUpLogic.Tally found = new BringUpLogic.Tally();
        BringUpLogic.Tally expected = new BringUpLogic.Tally();
        for (int i = 0; i < ENTRIES.length; i++) {
            Entry e = ENTRIES[i];
            expected.add(e.kind);
            if (presence[i] == Presence.FOUND) found.add(e.kind);
            String reading = presence[i] == Presence.FOUND ? reading(e, device[i]) : detail[i];
            telemetry.addData(e.name, String.format("%s %s  %s", presence[i], e.type.getSimpleName(), reading));
        }
        telemetry.addData("Found / expected", found.total() + " / " + expected.total());
        telemetry.addData("Motors / servos / I2C / analog / digital / Limelight / webcam",
                String.format(Locale.US, "%d/%d  %d/%d  %d/%d  %d/%d  %d/%d  %d/%d  %d/%d",
                found.motors(), expected.motors(), found.servos(), expected.servos(), found.i2c(), expected.i2c(),
                found.analog(), expected.analog(), found.digital(), expected.digital(),
                found.limelight(), expected.limelight(), found.webcam(), expected.webcam()));
        telemetry.addLine("Exit sensors: fit 1 to 4; MISSING exitSensorN is fine if that sensor is not fitted");
        telemetry.addData("R503 (8 motors, 8 servos)", expected.r503Ok() ? "OK by the code's names" : "OVER LIMIT");
        StringBuilder u = new StringBuilder();
        for (String n : unused) u.append(u.length() == 0 ? "" : ", ").append(n);
        telemetry.addData("Configured but not used by code", unused.isEmpty() ? "none" : u.toString());
        telemetry.addLine("(that list can include hubs and built-in devices)");
        telemetry.addData("Limelight", limelight == null ? "not found"
                : (limelightStarted ? "started, connected=" + limelight.isConnected() : "not started (Triangle)")
                + " | " + limelightStatus);
        telemetry.update();
    }

    private static String reading(Entry e, HardwareDevice d) {
        try {
            switch (e.kind) {
                case MOTOR:
                    return "enc " + ((DcMotor) d).getCurrentPosition();
                case DIGITAL: {
                    DigitalChannel c = (DigitalChannel) d;
                    boolean high = c.getState(); // read only
                    String info = c.getConnectionInfo();
                    if (e.name.equals(BallSensors.ENTRY_NAME)) {
                        return "pin " + (high ? "HIGH" : "LOW") + " = " + (BallCounter.detected(high, BallSensors.ENTRY_ACTIVE_LOW)
                                ? "BLOCKED (object within 5 cm)" : "clear") + " | " + info;
                    }
                    return "pin " + (high ? "HIGH" : "LOW") + " = " + (BallCounter.detected(high, BallSensors.EXIT_ACTIVE_LOW)
                            ? "BALL" : "no ball") + " | " + BallSensors.pin0ChannelCheck(info, BallSensors.EXIT_PIN0_CHANNEL);
                }
                case ANALOG: {
                    AnalogInput a = (AnalogInput) d;
                    double v = a.getVoltage(), max = a.getMaxVoltage();
                    return String.format(Locale.US, "%.3f V / %.3f V = %.1f° raw", v, max,
                            AnalogTurretEncoder.voltsToDegrees(v, max));
                }
                case PINPOINT: {
                    GoBildaPinpointDriver p = (GoBildaPinpointDriver) d;
                    p.update(); // reads the device; no actuator
                    return String.format(Locale.US, "%s, enc X %d, Y %d", p.getDeviceStatus(), p.getEncoderX(), p.getEncoderY());
                }
                default:
                    return "";
            }
        } catch (RuntimeException ex) {
            return "read failed: " + ex.getMessage();
        }
    }
}
