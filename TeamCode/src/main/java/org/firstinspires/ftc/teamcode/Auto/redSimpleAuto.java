package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.PoseFactory;
import static com.pedropathing.api.Paths.*;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Shoot and Path Auto", group = "Autonomous")
public class redSimpleAuto extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Defined poses
    private final Pose startShootPos = poseFactory.of(56, 8, 90);
    private final Pose autoPathPos = poseFactory.of(5.7274, 105.3415, 90);

    @Override
    public void runOpMode() throws InterruptedException {
        // 1. Initialize the follower
        follower = Constants.create(hardwareMap);
        if (follower == null) {
            telemetry.addData("Status", "PEDRO NOT CONFIGURED (pedro/Constants): nothing will move");
            telemetry.update();
            waitForStart();
            while (opModeIsActive()) idle();
            return;
        }

        // 2. Set the robot's initial starting position on the field
        follower.setPose(startShootPos);

        // 3. Build the movement path
        Path path = line(startShootPos, autoPathPos).linear(startShootPos, autoPathPos);

        telemetry.addData("Status", "Initialized and Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Shooting is not wired yet: wait 2.5 s at the start position instead.
        long shootTimer = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - shootTimer < 2500)) {
            follower.update();
        }

        // ── FOLLOW THE PATH TO THE ENDING POSITION ───────────────────────
        follower.follow(path);

        while (opModeIsActive() && follower.isBusy()) {
            follower.update();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
        telemetry.addData("Status", "Autonomous Complete!");
        telemetry.update();
    }
}
