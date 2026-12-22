// ════════════════════════════════════════════════════════════════════════
// CONFIG CHECK: is every name in the robot config, and what really answers? Moves nothing.
// Motors, servos, digital and analog parts can't report that they are plugged in, so they are never called OK.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Utils.BrushlandColorSensor;
import org.firstinspires.ftc.teamcode.Utils.DistanceSensor;
import org.firstinspires.ftc.teamcode.Utils.Leds.PrismLeds;
import org.firstinspires.ftc.teamcode.Vision.Vision.ThriftyCam;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Flywheel;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Hood;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretServos;
import org.firstinspires.ftc.teamcode.robot.Transfer;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Tune: V2 Config Check", group = "Tuning")
public class V2ConfigCheck extends OpMode {
    // ════════════════════════════════════════════════════════════════════════
    // NAMES
    // ════════════════════════════════════════════════════════════════════════

    // Copies of names inside protected files. HardwareNamesSyncTest checks they match.
    /** Same order as robot/Drivetrain.java. */
    public static final String[] DRIVE_NAMES = { "fl", "bl", "fr", "br" };
    public static final String PINPOINT_NAME = "pinpoint";
    public static final String INTAKE_NAME = "intake";
    public static final String LIMELIGHT_NAME = "limelight";

    public enum Kind { MOTOR, CRSERVO, SERVO, PINPOINT, ANALOG, LIMELIGHT, DIGITAL, PRISM, WEBCAM }

    /** Change LATER to WIRED when that part is on the robot. */
    public enum Need {
        /** Missing = problem. */
        WIRED,
        /** At least one exit sensor must be there. */
        ONE_OF,
        /** Missing is fine. */
        LATER
    }

    public static final class Entry {
        public final String name;
        public final Kind kind;
        public final Class<? extends HardwareDevice> type;
        public final Need need;

        Entry(String name, Kind kind, Class<? extends HardwareDevice> type, Need need) {
            this.name = name;
            this.kind = kind;
            this.type = type;
            this.need = need;
        }
    }

    public static final Entry[] ENTRIES = {
            new Entry(DRIVE_NAMES[0], Kind.MOTOR, DcMotor.class, Need.WIRED),
            new Entry(DRIVE_NAMES[1], Kind.MOTOR, DcMotor.class, Need.WIRED),
            new Entry(DRIVE_NAMES[2], Kind.MOTOR, DcMotor.class, Need.WIRED),
            new Entry(DRIVE_NAMES[3], Kind.MOTOR, DcMotor.class, Need.WIRED),
            new Entry(INTAKE_NAME, Kind.MOTOR, DcMotor.class, Need.WIRED),
            new Entry(Transfer.NAME, Kind.MOTOR, DcMotor.class, Need.WIRED),
            new Entry(Gate.NAME, Kind.SERVO, Servo.class, Need.WIRED),
            new Entry(FlowerWedge.LEFT_NAME, Kind.SERVO, Servo.class, Need.WIRED),
            new Entry(FlowerWedge.RIGHT_NAME, Kind.SERVO, Servo.class, Need.WIRED),
            new Entry(DistanceSensor.NAME, Kind.DIGITAL, DigitalChannel.class, Need.WIRED),
            new Entry(BrushlandColorSensor.NAMES[0], Kind.DIGITAL, DigitalChannel.class, Need.ONE_OF),
            new Entry(BrushlandColorSensor.NAMES[1], Kind.DIGITAL, DigitalChannel.class, Need.ONE_OF),
            new Entry(BrushlandColorSensor.NAMES[2], Kind.DIGITAL, DigitalChannel.class, Need.ONE_OF),
            new Entry(BrushlandColorSensor.NAMES[3], Kind.DIGITAL, DigitalChannel.class, Need.ONE_OF),
            new Entry(PINPOINT_NAME, Kind.PINPOINT, GoBildaPinpointDriver.class, Need.LATER),
            new Entry(PrismLeds.NAME, Kind.PRISM, GoBildaPrismDriver.class, Need.LATER),
            new Entry(LIMELIGHT_NAME, Kind.LIMELIGHT, Limelight3A.class, Need.LATER),
            new Entry(ThriftyCam.WEBCAM_NAME, Kind.WEBCAM, WebcamName.class, Need.LATER),
            new Entry(Flywheel.MOTOR1_NAME, Kind.MOTOR, DcMotor.class, Need.LATER),
            new Entry(Flywheel.MOTOR2_NAME, Kind.MOTOR, DcMotor.class, Need.LATER),
            new Entry(Hood.NAME, Kind.SERVO, Servo.class, Need.LATER),
            new Entry(TurretServos.SERVO_NAMES[0], Kind.CRSERVO, CRServo.class, Need.LATER),
            new Entry(TurretServos.SERVO_NAMES[1], Kind.CRSERVO, CRServo.class, Need.LATER),
            new Entry(TurretServos.ENCODER_NAME, Kind.ANALOG, AnalogInput.class, Need.LATER),
    };

    // ════════════════════════════════════════════════════════════════════════
    // RULES (unit-tested)
    // ════════════════════════════════════════════════════════════════════════

    public enum Lookup { FOUND, WRONG_TYPE, INIT_FAILED, NOT_IN_CONFIG }

    public static final String CANNOT_VERIFY = "found in config, cannot verify";

    public static boolean isProblem(Lookup result, Need need, boolean exitFound) {
        switch (result) {
            case FOUND: return false;
            case NOT_IN_CONFIG: return need == Need.WIRED || (need == Need.ONE_OF && !exitFound);
            default: return true;
        }
    }

    public static String lookupText(Lookup result, Need need, String detail) {
        switch (result) {
            case WRONG_TYPE: return "WRONG TYPE in the config: it is a " + detail;
            case INIT_FAILED: return "in the config, but starting it FAILED: " + detail;
            case NOT_IN_CONFIG:
                return need == Need.WIRED ? "MISSING from the config"
                        : need == Need.ONE_OF ? "not in the config (fine if this one is not fitted)"
                        : "not in the config (fine until it is wired)";
            default: return "found";
        }
    }

    public static String idText(int id, int expectedId) {
        return id == expectedId ? "RESPONDING (ID " + id + ")"
                : "NOT RESPONDING (ID " + id + ", expected " + expectedId + "): check cable, port and power";
    }

    public static final class Tally {
        private final EnumMap<Kind, Integer> counts = new EnumMap<>(Kind.class);

        public Tally() {
            for (Kind k : Kind.values()) counts.put(k, 0);
        }

        public void add(Kind k) {
            if (k == null) throw new IllegalArgumentException("null kind");
            counts.put(k, counts.get(k) + 1);
        }

        public int get(Kind k) { return counts.get(k); }
        public int motors() { return get(Kind.MOTOR); }
        public int servos() { return get(Kind.SERVO) + get(Kind.CRSERVO); }
        /** R503: at most 8 motors and 8 servos. */
        public boolean r503Ok() { return motors() <= 8 && servos() <= 8; }
    }

    // ════════════════════════════════════════════════════════════════════════
    // OPMODE
    // ════════════════════════════════════════════════════════════════════════

    private static final double SLOW_READ_SEC = 1.0;       // hubs and I2C IDs are read this often
    private static final double LIMELIGHT_GRACE_SEC = 10.0; // seconds to connect before it is a problem
    /** The ID each device reports when it works. */
    private static final int PINPOINT_ID = 1, PRISM_ID = 3;

    private final HardwareDevice[] device = new HardwareDevice[ENTRIES.length];
    private final Lookup[] lookup = new Lookup[ENTRIES.length];
    private final String[] detail = new String[ENTRIES.length];
    private final int[] firstEncoder = new int[ENTRIES.length];
    private final boolean[] firstPin = new boolean[ENTRIES.length];
    private final boolean[] haveFirst = new boolean[ENTRIES.length];
    private final boolean[] changed = new boolean[ENTRIES.length];
    private final boolean[] liveProblem = new boolean[ENTRIES.length];
    private final String[] live = new String[ENTRIES.length];
    private final List<String> hubLines = new ArrayList<>(), hubProblems = new ArrayList<>();
    private List<LynxModule> hubs = new ArrayList<>();
    private Limelight3A limelight = null;
    private double nextSlowRead = 0.0, limelightStart = Double.NaN;

    @Override
    public void init() {
        for (int i = 0; i < ENTRIES.length; i++) {
            find(i);
            live[i] = "";
        }
        try {
            hubs = hardwareMap.getAll(LynxModule.class);
        } catch (RuntimeException e) {
            hubProblems.add("hub list failed: " + e.getMessage());
        }
    }

    /** Looks up BY TYPE: by name alone returns only the first device sharing that name. */
    private void find(int i) {
        Entry e = ENTRIES[i];
        detail[i] = "";
        try {
            device[i] = hardwareMap.tryGet(e.type, e.name);
        } catch (RuntimeException ex) {
            lookup[i] = Lookup.INIT_FAILED;
            detail[i] = String.valueOf(ex.getMessage());
            return;
        }
        if (device[i] != null) {
            lookup[i] = Lookup.FOUND;
            return;
        }
        lookup[i] = Lookup.NOT_IN_CONFIG;
        try {
            if (hardwareMap.getAllNames(HardwareDevice.class).contains(e.name)) {
                lookup[i] = Lookup.WRONG_TYPE;
                HardwareDevice other = hardwareMap.tryGet(HardwareDevice.class, e.name);
                detail[i] = other == null ? "different device" : other.getClass().getSimpleName();
            }
        } catch (RuntimeException ex) {
            detail[i] = "different device (" + ex.getMessage() + ")";
        }
    }

    @Override
    public void init_loop() { run(); }

    @Override
    public void loop() { run(); }

    @Override
    public void stop() {
        if (limelight == null) return;
        try {
            limelight.stop();
        } catch (RuntimeException e) {
        }
    }

    private void run() {
        double now = getRuntime();
        boolean slow = now >= nextSlowRead;
        if (slow) {
            nextSlowRead = now + SLOW_READ_SEC;
            readHubs();
        }
        for (int i = 0; i < ENTRIES.length; i++) {
            if (lookup[i] != Lookup.FOUND) continue;
            try {
                read(i, slow, now);
            } catch (RuntimeException ex) {
                live[i] = "in the config, but reading it FAILED: " + ex.getMessage();
                liveProblem[i] = true;
            }
        }
        show();
    }

    /** A hub answers commands, so this is a real check. */
    private void readHubs() {
        hubLines.clear();
        hubProblems.clear();
        if (hubs.isEmpty()) hubProblems.add("NO HUB found");
        for (LynxModule h : hubs) {
            String name = "hub " + h.getModuleAddress();
            try {
                for (String n : hardwareMap.getNamesOf(h)) name = n;
                double volts = h.getInputVoltage(VoltageUnit.VOLTS); // also tests the link
                if (h.isNotResponding()) {
                    hubProblems.add(name + ": NOT RESPONDING. Check its power and its cable to the Control Hub");
                } else {
                    // 0.0 means the hub could not report it.
                    hubLines.add(name + ": responding, " + (volts > 0 ? String.format(Locale.US, "%.2f V", volts)
                            : "voltage not available"));
                }
            } catch (RuntimeException ex) {
                hubProblems.add(name + ": read failed: " + ex.getMessage());
            }
        }
    }

    private void read(int i, boolean slow, double now) {
        HardwareDevice d = device[i];
        switch (ENTRIES[i].kind) {
            case MOTOR: {
                int enc = ((DcMotor) d).getCurrentPosition();
                if (!haveFirst[i]) {
                    firstEncoder[i] = enc;
                    haveFirst[i] = true;
                }
                if (enc != firstEncoder[i]) changed[i] = true;
                live[i] = CANNOT_VERIFY + ". encoder " + enc
                        + (changed[i] ? " (moved: encoder works)" : " (turn it by hand)");
                break;
            }
            case SERVO:
            case CRSERVO:
                live[i] = CANNOT_VERIFY;
                break;
            case DIGITAL: {
                boolean high = ((DigitalChannel) d).getState();
                if (!haveFirst[i]) {
                    firstPin[i] = high;
                    haveFirst[i] = true;
                }
                if (high != firstPin[i]) changed[i] = true;
                live[i] = CANNOT_VERIFY + ". pin " + (high ? "HIGH" : "LOW")
                        + (changed[i] ? " (has changed: something is connected)" : " (put a ball there: must change)");
                if (ENTRIES[i].need == Need.ONE_OF) {
                    live[i] += " | " + BrushlandColorSensor.pin0ChannelCheck(d.getConnectionInfo(),
                            BrushlandColorSensor.PIN0_CHANNEL);
                }
                break;
            }
            case ANALOG:
                live[i] = CANNOT_VERIFY + String.format(Locale.US, ". %.3f V (turn it by hand: must change)",
                        ((AnalogInput) d).getVoltage());
                break;
            case PINPOINT:
                if (!slow) break;
                GoBildaPinpointDriver p = (GoBildaPinpointDriver) d;
                p.update();
                int id = p.getDeviceID();
                live[i] = idText(id, PINPOINT_ID);
                liveProblem[i] = id != PINPOINT_ID;
                if (id == PINPOINT_ID) live[i] += ", status " + p.getDeviceStatus();
                break;
            case PRISM:
                if (!slow) break;
                int prismId = ((GoBildaPrismDriver) d).getDeviceID();
                live[i] = idText(prismId, PRISM_ID);
                liveProblem[i] = prismId != PRISM_ID;
                break;
            case WEBCAM:
                if (!slow) break;
                boolean attached = ((WebcamName) d).isAttached();
                live[i] = attached ? "PLUGGED IN (USB)" : "NOT PLUGGED IN (USB)";
                liveProblem[i] = !attached;
                break;
            case LIMELIGHT:
                if (limelight == null) {
                    limelight = (Limelight3A) d;
                    limelight.start();
                    limelightStart = now;
                }
                boolean waiting = now - limelightStart < LIMELIGHT_GRACE_SEC;
                boolean connected = limelight.isConnected();
                live[i] = connected ? "CONNECTED" : waiting ? "connecting..." : "NOT CONNECTED: check USB and power";
                liveProblem[i] = !connected && !waiting;
                break;
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // SCREEN: problems first
    // ════════════════════════════════════════════════════════════════════════

    private void show() {
        boolean exitFound = false;
        for (int i = 0; i < ENTRIES.length; i++) {
            if (ENTRIES[i].need == Need.ONE_OF && lookup[i] == Lookup.FOUND) exitFound = true;
        }
        List<String> problems = new ArrayList<>(hubProblems), rest = new ArrayList<>(hubLines);
        for (int i = 0; i < ENTRIES.length; i++) {
            boolean found = lookup[i] == Lookup.FOUND;
            String line = ENTRIES[i].name + ": "
                    + (found ? live[i] : lookupText(lookup[i], ENTRIES[i].need, detail[i]));
            boolean bad = found ? liveProblem[i] : isProblem(lookup[i], ENTRIES[i].need, exitFound);
            (bad ? problems : rest).add(line);
        }
        telemetry.addLine("== V2 CONFIG CHECK (TUNING ONLY) ==  Buttons: none. Moves nothing.");
        telemetry.addLine(problems.isEmpty() ? "NO PROBLEMS FOUND (parts marked 'cannot verify' still need a test)"
                : "PROBLEMS: " + problems.size());
        for (String s : problems) telemetry.addLine("!! " + s);
        telemetry.addLine("-- Everything else --");
        for (String s : rest) telemetry.addLine(s);
        telemetry.addLine("To test motors and servos, run 'Tune: V2 Lower Body'.");
        telemetry.update();
    }
}
