package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.PoseFactory;
import static com.pedropathing.api.Paths.*;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "redSoloAuto", group = "Autonomous")
public class redSoloAuto extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Starting pose + path poses
    private final Pose startPos       = poseFactory.of(55.8789, 7.8712, 90);
    private final Pose shootPos       = poseFactory.of(55.6187, 22.7544, 90);
    private final Pose shootPollen1   = poseFactory.of(10.7715, 46.8977, 180);
    private final Pose pollenReturn   = poseFactory.of(58.6221, 35.1401, 166.1951);
    private final Pose returnShoot2   = poseFactory.of(58.8611, 130.9615, 89.8571);
    private final Pose shoot2Return2  = poseFactory.of(46.7363, 118.5288, 90);
    private final Pose return2Pollen2 = poseFactory.of(46.8219, 131.8587, 90);
    private final Pose pollen2Shoot3  = poseFactory.of(53.4818, 119.0773, 90);
    private final Pose shoot3Return   = poseFactory.of(14.0004, 91.6068, 34.8295);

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

        // 2. Set the robot's initial starting position
        follower.setPose(startPos);

        // 3. Build all movement paths
        Path startShoot     = line(startPos, shootPos).linear(startPos, shootPos);
        Path pShootPollen1  = line(shootPos, shootPollen1).linear(shootPos, shootPollen1);
        Path pPollenReturn  = line(shootPollen1, pollenReturn).reverseTangent();
        Path pReturnShoot2  = line(pollenReturn, returnShoot2).tangent();
        Path pShoot2Return2 = line(returnShoot2, shoot2Return2).constant(shoot2Return2);
        Path pReturn2Pollen2 = line(shoot2Return2, return2Pollen2).constant(return2Pollen2);
        Path pPollen2Shoot3 = line(return2Pollen2, pollen2Shoot3).constant(pollen2Shoot3);
        Path pShoot3Return  = line(pollen2Shoot3, shoot3Return).reverseTangent();

        telemetry.addData("Status", "Initialized and Ready");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // ── AUTONOMOUS SEQUENCE ──────────────────────────────────────────

        // 1. Drive from start to shoot position (startShoot) and shoot (2.5s)
        followPath(startShoot, "1. startShoot");
        shootFor(2500);

        // 2. Move to shootPollen1 and wait
        followPath(pShootPollen1, "2. shootPollen1");
        waitMs(2000, "Waiting at shootPollen1");

        // 3. Move to pollenReturn and wait
        followPath(pPollenReturn, "3. pollenReturn");
        waitMs(2000, "Waiting at pollenReturn");

        // 4. Move to returnShoot2 and shoot (2.5s)
        followPath(pReturnShoot2, "4. returnShoot2");
        shootFor(2500);

        // 5. Move to shoot2Return2 and wait
        followPath(pShoot2Return2, "5. shoot2Return2");
        waitMs(2000, "Waiting at shoot2Return2");

        // 6. Move to return2Pollen2 and wait
        followPath(pReturn2Pollen2, "6. return2Pollen2");
        waitMs(2000, "Waiting at return2Pollen2");

        // 7. Move to pollen2Shoot3 and shoot (2.5s)
        followPath(pPollen2Shoot3, "7. pollen2Shoot3");
        shootFor(2500);

        // 8. Final return path
        followPath(pShoot3Return, "8. shoot3Return");

        telemetry.addData("Status", "Autonomous Complete!");
        telemetry.update();
    }

    /**
     * Follows a single path and keeps telemetry updated until finished.
     */
    private void followPath(Path path, String stepName) {
        if (!opModeIsActive()) return;

        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();

            telemetry.addData("Step", stepName);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
    }

    /**
     * Waits for the specified time while keeping the follower updated to hold pose.
     */
    private void waitMs(long durationMs, String status) {
        long startTime = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - startTime < durationMs)) {
            follower.update();
            telemetry.addData("Status", status);
            telemetry.update();
        }
    }

    /** Placeholder: shooting is not wired yet, so this only holds pose for the duration. */
    private void shootFor(long durationMs) {
        waitMs(durationMs, "Shooting skipped (not wired)");
    }
}
