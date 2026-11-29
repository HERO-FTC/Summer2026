package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "High Blue 3 Tip - Path Test", group = "Pedro Pathing")
public class HighBlueTwoAndHalfTipPaths extends OpMode {
    private static final double TRANSIT_POWER = 0.80;
    private static final double PICKUP_POWER = 0.40;
    private static final double END_TIMEOUT_MS = 500;

    private final Pose start = pose(83, 135.375, 270);
    private final Pose highScore = pose(85, 108, 270);
    // private final Pose gardenEntry = pose(116, 133.5, 90);
    // private final Pose gardenExit = pose(130, 133.5, 90);
    // private final Pose eastFlower = pose(126, 95.4, 0);
    // private final Pose park = pose(129.5, 36, 0);

    private Follower follower;
    private Leg[] legs;
    private int legIndex;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);

        // Enable the poses and legs in route order for drive-only testing.
        legs = new Leg[] {
                new Leg("Preload scoring pose", line(start, highScore), TRANSIT_POWER),
                // new Leg("Blue garden entry",
                //         curve(highScore, new Pose(103, 119), gardenEntry), TRANSIT_POWER),
                // new Leg("Collect garden four", line(gardenEntry, gardenExit), PICKUP_POWER),
                // new Leg("Return high for alliance wait", line(gardenExit, highScore), TRANSIT_POWER),

                // In scoring auto, wait here for the partner's low-side tip,
                // then feed the garden four before leaving for the flower.
                // new Leg("East flower pickup",
                //         curve(highScore, new Pose(105, 109), new Pose(120, 107), eastFlower),
                //         PICKUP_POWER),
                // new Leg("Return high with flower four",
                //         curve(eastFlower, new Pose(120, 107), new Pose(105, 109), highScore),
                //         TRANSIT_POWER),
                // new Leg("Blue loading zone",
                //         curve(highScore, new Pose(127, 110), new Pose(115, 49), park),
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
