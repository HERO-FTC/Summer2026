package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.BioBuzzConstants;

@Autonomous(name = "Low Blue - 6 Inch Path Test", group = "Pedro Pathing")
public class LowBlueSixInchPath extends OpMode {
    private static final double APPROACH_POWER = 0.40;
    private static final double END_TIMEOUT_MS = 500;

    private final Pose start = new Pose(83, 8.625, Math.toRadians(90));
    private final Pose score = new Pose(83, 14.625, Math.toRadians(90));
    private Follower follower;
    private PathChain approach;

    @Override
    public void init() {
        follower = BioBuzzConstants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        approach = follower.pathBuilder()
                .addPath(new BezierLine(start, score))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
    }

    @Override
    public void start() {
        follower.followPath(approach, APPROACH_POWER, true);
    }

    @Override
    public void loop() {
        follower.update();
        telemetry.addData("Path leg", follower.isBusy() ? "Preload approach" : "Finished");
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.breakFollowing();
        }
    }
}
