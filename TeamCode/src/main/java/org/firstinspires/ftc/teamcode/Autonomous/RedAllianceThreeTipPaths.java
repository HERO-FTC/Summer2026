package org.firstinspires.ftc.teamcode.Autonomous;

import org.firstinspires.ftc.teamcode.config.RoboInit;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Red 3 Tip - Path Test", group = "Pedro Pathing")
public class RedAllianceThreeTipPaths extends OpMode {
    private static final double APPROACH_POWER = 0.40;
    private static final double TRANSIT_POWER = 0.80;
    private static final double PICKUP_POWER = 0.40;
    private static final double END_TIMEOUT_MS = 500;

    private final Pose start = pose(61, 8.625, 90);
    private final Pose redScore = pose(61, 14.625, 90);
    // private final Pose gardenEntry = pose(28, 10.5, 270);
    // private final Pose gardenExit = pose(14, 10.5, 270);
    // private final Pose westFlower = pose(18, 48.6, 180);
    // private final Pose park = pose(14.5, 108, 180);

    private Follower follower;
    private Leg[] legs;
    private int legIndex;

    @Override
    public void init() {
        RoboInit.getFlowerBar(hardwareMap).setPosition(RoboInit.FLOWER_BAR_AUTO_INIT_POSITION);
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);

        // Enable the poses and legs in route order for drive-only testing.
        legs = new Leg[] {
                new Leg("Preload scoring pose", line(start, redScore), APPROACH_POWER),
                // new Leg("Red garden entry",
                //         curve(redScore, new Pose(41, 25), gardenEntry), TRANSIT_POWER),
                // new Leg("Collect garden four", line(gardenEntry, gardenExit), PICKUP_POWER),
                // new Leg("Return to Red scoring pose for alliance wait", line(gardenExit, redScore), TRANSIT_POWER),

                // In scoring auto, wait here for the partner's low-side tip,
                // then feed the garden four before leaving for the flower.
                // new Leg("West flower pickup",
                //         curve(redScore, new Pose(39, 35), new Pose(24, 37), westFlower),
                //         PICKUP_POWER),
                // new Leg("Return to Red scoring pose with flower four",
                //         curve(westFlower, new Pose(24, 37), new Pose(39, 35), redScore),
                //         TRANSIT_POWER),
                // new Leg("Red loading zone",
                //         curve(redScore, new Pose(17, 34), new Pose(29, 95), park),
                //         TRANSIT_POWER),
        };
    }

    private static Pose pose(double x, double y, double headingDegrees) {
        return new Pose(x, y, Math.toRadians(headingDegrees));
    }

    private PathChain line(Pose from, Pose to) {
        return follower.pathBuilder()
                .addPath(new BezierLine(from, to))
                .setLinearHeadingInterpolation(from.getHeading(), to.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
    }

    private PathChain curve(Pose... points) {
        return follower.pathBuilder()
                .addPath(new BezierCurve(points))
                .setLinearHeadingInterpolation(points[0].getHeading(),
                        points[points.length - 1].getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
    }

    @Override
    public void start() {
        legIndex = 0;
        followCurrentLeg();
    }

    private void followCurrentLeg() {
        Leg leg = legs[legIndex];
        follower.followPath(leg.path, leg.power, true);
    }

    @Override
    public void loop() {
        follower.update();
        if (legIndex < legs.length && !follower.isBusy()) {
            legIndex++;
            if (legIndex < legs.length) {
                followCurrentLeg();
            }
        }

        telemetry.addData("Path leg", legIndex < legs.length ? legs[legIndex].name : "Finished");
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.breakFollowing();
        }
    }

    private static final class Leg {
        private final String name;
        private final PathChain path;
        private final double power;

        private Leg(String name, PathChain path, double power) {
            this.name = name;
            this.path = path;
            this.power = power;
        }
    }
}
