package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.ProtectedNames;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic.PushTest;
import org.firstinspires.ftc.teamcode.robot.Pinpoint;

import java.util.Locale;

/**
 * TUNING ONLY. V2 Pinpoint check (Stage J), READ-ONLY: no actuator is used. Compiles; NOT verified
 * on hardware. Uses FTC Dashboard for the two thresholds.
 *
 * Pinpoint.INSTANCE.init() configures the device exactly as every OpMode does (unchanged code; it
 * resets position and IMU, so the robot must be still). The same "pinpoint" device is then fetched
 * to read raw encoder counts, status and loop time. robot/Pinpoint.java is NOT edited.
 *
 * Push tests: Dpad up = PUSH FORWARD (x should rise), Dpad left = PUSH LEFT (y should rise),
 * Triangle = ROTATE CCW from above (heading should rise; x / y drift shows offset error).
 * Each press restarts that test from the current values.
 */
@Config
@TeleOp(name = "Tune: V2 Pinpoint Check", group = "Tuning")
public class V2PinpointCheck extends OpMode {

    /** Push distance needed for a verdict, inches. NaN = show changes only. */
    public static double MIN_MOVE_IN = Double.NaN;
    /** Turn needed for a verdict, degrees. NaN = show changes only. */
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
            Pinpoint.INSTANCE.init(hardwareMap); // unchanged robot code; robot must be still
            driver = hardwareMap.get(GoBildaPinpointDriver.class, ProtectedNames.PINPOINT); // read-only use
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
        telemetry.addData("MIN_MOVE_IN / MIN_TURN_DEG", BringUpLogic.num3(MIN_MOVE_IN) + " / " + BringUpLogic.num3(MIN_TURN_DEG));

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
}
