package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.acmerobotics.dashboard.config.Config;

@Config
public class Drivetrain {

    private static Drivetrain INSTANCE;

    // V2 starting guess: left side reversed, right side forward.
    // Flip a wheel here if it spins the wrong way (see the test below).
    private static final DcMotor.Direction FL_DIR = DcMotor.Direction.REVERSE;
    private static final DcMotor.Direction BL_DIR = DcMotor.Direction.REVERSE;
    private static final DcMotor.Direction FR_DIR = DcMotor.Direction.FORWARD;
    private static final DcMotor.Direction BR_DIR = DcMotor.Direction.FORWARD;

    private DcMotorEx frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private double turnSpeed = 1;

    private Drivetrain() {}

    public static Drivetrain getInstance() {
        if (INSTANCE == null) INSTANCE = new Drivetrain();
        return INSTANCE;
    }

    public void init(HardwareMap hardwareMap) {
        frontLeftMotor  = hardwareMap.get(DcMotorEx.class, "fl");
        backLeftMotor   = hardwareMap.get(DcMotorEx.class, "bl");
        frontRightMotor = hardwareMap.get(DcMotorEx.class, "fr");
        backRightMotor  = hardwareMap.get(DcMotorEx.class, "br");

        frontLeftMotor.setDirection(FL_DIR);
        backLeftMotor.setDirection(BL_DIR);
        frontRightMotor.setDirection(FR_DIR);
        backRightMotor.setDirection(BR_DIR);

        for (DcMotorEx m : new DcMotorEx[]{frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /** Robot-centric mecanum. y = forward, x = strafe right, rx = turn right. */
    public void drive(double y, double x, double rx) {
        double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        frontLeftMotor.setPower((y + x + rx) / d);
        backLeftMotor.setPower((y - x + rx) / d);
        frontRightMotor.setPower((y - x - rx) / d);
        backRightMotor.setPower((y + x - rx) / d);
    }

    public void setTurnSpeed(double speed) { this.turnSpeed = speed; }
    public double getTurnSpeed() { return turnSpeed; }
}