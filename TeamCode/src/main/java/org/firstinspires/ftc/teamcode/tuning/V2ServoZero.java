// ════════════════════════════════════════════════════════════════════════
// SERVO ZERO: drive, plus step any servo to find its position.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge.WedgeLogic;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Shooter.ShooterHardware.Hood;
import org.firstinspires.ftc.teamcode.robot.V2Turret.TurretServos;

import java.util.Locale;

/**
 * TUNING ONLY. Nothing moves until Square. A servo JUMPS to its first value, so set the number close first.
 * The number is after the servo's direction, so paste it as is. Turret servos are continuous: they only spin.
 */
@TeleOp(name = "Tune: V2 Servo Zero", group = "Tuning")
public class V2ServoZero extends OpMode {
    public static final String[] BUTTONS = {
            "Sticks = drive   Dpad left / right = pick servo",
            "Square = send the value (first move!)   Dpad up / down = value + / -   Circle = step size",
            "Turret servos only: hold RB = spin +, hold LB = spin -",
    };

    private static final double[] STEPS = { 0.002, 0.01, 0.05 };
    /** UNVERIFIED: a slow starting choice. */
    public static final double SPIN_POWER = 0.1;

    static final class Item {
        final String name;
        /** "" for a continuous servo. */
        final String paste;
        /** From the code if known, else 0.5 (a guess). */
        final double start;
        final boolean continuous;

        Item(String name, String paste, double start, boolean continuous) {
            this.name = name;
            this.paste = paste;
            this.start = start;
            this.continuous = continuous;
        }
    }

    static final Item[] ITEMS = {
            new Item(Gate.NAME, "Gate.OPEN_POS or CLOSED_POS", Gate.CLOSED_POS, false),
            new Item(FlowerWedge.LEFT_NAME, "FlowerWedge.LEFT_UP or LEFT_DOWN", FlowerWedge.LEFT_UP, false),
            new Item(FlowerWedge.RIGHT_NAME, "FlowerWedge.RIGHT_UP or RIGHT_DOWN", FlowerWedge.RIGHT_UP, false),
            new Item(Hood.NAME, "Shooter Hood.MIN_POS or MAX_POS", 0.5, false),
            new Item(TurretServos.SERVO_NAMES[0], "", Double.NaN, true),
            new Item(TurretServos.SERVO_NAMES[1], "", Double.NaN, true),
    };

    private final Servo[] servo = new Servo[ITEMS.length];
    private final CRServo[] spin = new CRServo[ITEMS.length];
    private final double[] value = new double[ITEMS.length];
    private final boolean[] armed = new boolean[ITEMS.length];
    private int selected = 0, stepIndex = 1;
    private double spinSent = 0.0;
    private boolean driveOk = false, started = false;
    private String driveError = "";
    private boolean lUp, lDown, lLeft, lRight, lSquare, lCircle;

    @Override
    public void init() {
        try {
            Drivetrain.getInstance().init(hardwareMap);
            driveOk = true;
        } catch (RuntimeException e) {
            driveError = String.valueOf(e.getMessage());
        }
        for (int i = 0; i < ITEMS.length; i++) {
            value[i] = ITEMS[i].start;
            try {
                if (ITEMS[i].continuous) {
                    CRServo s = hardwareMap.get(CRServo.class, ITEMS[i].name);
                    s.setDirection(TurretServos.SERVO_DIRECTIONS[ITEMS[i].name.equals(TurretServos.SERVO_NAMES[0]) ? 0 : 1]);
                    spin[i] = s;
                } else {
                    Servo s = hardwareMap.get(Servo.class, ITEMS[i].name);
                    if (ITEMS[i].name.equals(FlowerWedge.LEFT_NAME)) s.setDirection(FlowerWedge.LEFT_DIRECTION);
                    if (ITEMS[i].name.equals(FlowerWedge.RIGHT_NAME)) s.setDirection(FlowerWedge.RIGHT_DIRECTION);
                    servo[i] = s;
                }
            } catch (RuntimeException e) {
                // stays null: not in the config
            }
        }
    }

    @Override
    public void init_loop() {
        edges(); // tracked only, so a press held through Start does nothing
        show();
    }

    @Override
    public void start() {
        started = true;
    }

    @Override
    public void loop() {
        if (driveOk) Drivetrain.getInstance().drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        boolean[] e = edges();
        if (e[2] != e[3]) {
            stopSpin(); // never leave the old one spinning
            selected = (selected + (e[3] ? 1 : ITEMS.length - 1)) % ITEMS.length;
        }
        if (e[5]) stepIndex = (stepIndex + 1) % STEPS.length;

        if (ITEMS[selected].continuous) spinStep();
        else positionStep(e[0], e[1], e[4]);
        show();
    }

    private void positionStep(boolean up, boolean down, boolean send) {
        int i = selected;
        if (up != down) value[i] = WedgeLogic.step(value[i], STEPS[stepIndex], up ? 1 : -1);
        if (servo[i] == null) return;
        if (send) armed[i] = true;
        if (send || (armed[i] && up != down)) servo[i].setPosition(value[i]);
    }

    private void spinStep() {
        boolean plus = gamepad1.right_bumper, minus = gamepad1.left_bumper;
        spinSent = plus == minus ? 0.0 : plus ? SPIN_POWER : -SPIN_POWER;
        if (spin[selected] != null) spin[selected].setPower(spinSent);
    }

    private void stopSpin() {
        spinSent = 0.0;
        if (spin[selected] != null) spin[selected].setPower(0.0);
    }

    @Override
    public void stop() {
        if (driveOk) Drivetrain.getInstance().drive(0, 0, 0);
        if (started) stopSpin();
    }

    /** Dpad up, Dpad down, Dpad left, Dpad right, Square, Circle. */
    private boolean[] edges() {
        boolean u = gamepad1.dpad_up, d = gamepad1.dpad_down, l = gamepad1.dpad_left, r = gamepad1.dpad_right;
        boolean s = gamepad1.square, c = gamepad1.circle;
        boolean[] e = { u && !lUp, d && !lDown, l && !lLeft, r && !lRight, s && !lSquare, c && !lCircle };
        lUp = u; lDown = d; lLeft = l; lRight = r; lSquare = s; lCircle = c;
        return e;
    }

    private void show() {
        telemetry.addLine("== V2 SERVO ZERO (TUNING ONLY) ==" + (started ? "" : "  INIT: nothing moves"));
        for (String b : BUTTONS) telemetry.addLine(b);
        telemetry.addLine("Never push a servo into its stop. Driver Station STOP = real stop.");
        if (!driveOk) telemetry.addLine("DRIVE: not configured (" + driveError + ")");
        Item s = ITEMS[selected];
        if (s.continuous) {
            telemetry.addData("SELECTED", s.name + ": CONTINUOUS ROTATION, CANNOT BE ZEROED (no position). Hold RB / LB to spin.");
            telemetry.addData("Spin power", String.format(Locale.US, "%.2f (UNVERIFIED). Watch the turret cable and hard stops.", spinSent));
        } else {
            telemetry.addData("SELECTED", s.name + (armed[selected] ? ": LIVE, steps move it" : ": not moving yet, Square sends the value"));
            telemetry.addData("Paste into " + s.paste, String.format(Locale.US, "%.3f", value[selected]));
            telemetry.addData("Step", String.format(Locale.US, "%.3f", STEPS[stepIndex]));
        }
        for (int i = 0; i < ITEMS.length; i++) {
            boolean found = ITEMS[i].continuous ? spin[i] != null : servo[i] != null;
            telemetry.addData((i == selected ? "> " : "  ") + ITEMS[i].name, !found ? "not in the config"
                    : ITEMS[i].continuous ? "continuous (spin only)"
                    : String.format(Locale.US, "%.3f%s", value[i], armed[i] ? " sent" : " (not sent)"));
        }
        telemetry.update();
    }
}
