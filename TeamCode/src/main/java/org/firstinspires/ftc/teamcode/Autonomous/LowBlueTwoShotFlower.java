package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathBuilder;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.config.RoboInit;
import org.firstinspires.ftc.teamcode.pedroPathing.BioBuzzConstants;

@Autonomous(name = "Low Blue - Two Shot Flower", group = "Pedro Pathing")
public class LowBlueTwoShotFlower extends OpMode {
    private static final double DRIVE_POWER = 0.40;
    private static final double END_TIMEOUT_MS = 500;
    private static final double OPENING_SPINUP_SECONDS = 5.0;
    private static final double PICKUP_HOLD_SECONDS = 1.0;
    private static final double FEED_SECONDS = 1.5;
    private static final double FOLLOW_THROUGH_SECONDS = 1.5;

    // Use the garden auto's low-side shooting pose and fixed wall-facing heading.
    private final Pose start = new Pose(113.61887647337832, 8.5, 0);
    private final Pose score = new Pose(113.61887647337832, 12.95504961175434, 0);
    private final Pose flowerLineup = new Pose(117.9848, 96.1804, 0);
    private final Pose flowerPickup = new Pose(125, 96.1804, 0);
    private final Pose park = new Pose(129.5, 36, 0);

    private final ElapsedTime timer = new ElapsedTime();
    private Follower follower;
    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    private PathChain opening;
    private PathChain toFlower;
    private PathChain toScore;
    private PathChain toPark;
    private Phase phase = Phase.READY;

    @Override
    public void init() {
        RoboInit robot = new RoboInit(hardwareMap);
        intake = new IntakeSubsystemV2(robot, hardwareMap);
        outtake = new ShooterTurretSubsystemV2(robot);
        outtake.setBrake(false);
        stopMechanisms();

        follower = BioBuzzConstants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        opening = buildPath(start, score);
        toFlower = buildPath(score, flowerLineup, flowerPickup);
        toScore = buildPath(flowerPickup, flowerLineup, score);
        toPark = buildPath(score, park);
    }

    private PathChain buildPath(Pose... poses) {
        PathBuilder builder = follower.pathBuilder();
        for (int i = 1; i < poses.length; i++) {
            builder.addPath(new BezierLine(poses[i - 1], poses[i]))
                    .setConstantHeadingInterpolation(start.getHeading())
                    .setTimeoutConstraint(END_TIMEOUT_MS);
        }
        return builder.build();
    }

    @Override
    public void start() {
        outtake.startFlywheel();
        intake.run(1.0);
        intake.updateIntake2(false, 1.0);
        follow(opening, Phase.OPENING);
    }

    @Override
    public void loop() {
        follower.update();
        double elapsed = timer.seconds();
        switch (phase) {
            case OPENING:
                if (!follower.isBusy() && elapsed >= OPENING_SPINUP_SECONDS) {
                    beginFeed(Phase.PRELOAD_FEED);
                }
                break;
            case PRELOAD_FEED:
                if (elapsed >= FEED_SECONDS) {
                    outtake.setStopper(false);
                    intake.updateIntake2(false, 1.0);
                    follow(toFlower, Phase.TO_FLOWER);
                }
                break;
            case TO_FLOWER:
                if (!follower.isBusy()) {
                    enter(Phase.COLLECTING);
                }
                break;
            case COLLECTING:
                if (elapsed >= PICKUP_HOLD_SECONDS) {
                    follow(toScore, Phase.RETURNING);
                }
                break;
            case RETURNING:
                if (!follower.isBusy()) {
                    beginFeed(Phase.FINAL_FEED);
                }
                break;
            case FINAL_FEED:
                if (elapsed >= FEED_SECONDS) {
                    outtake.setStopper(false);
                    intake.stop();
                    follow(toPark, Phase.PARKING);
                }
                break;
            case PARKING:
                if (elapsed >= FOLLOW_THROUGH_SECONDS) {
                    outtake.stopFlywheel();
                    if (!follower.isBusy()) {
                        enter(Phase.FINISHED);
                    }
                }
                break;
            default:
                break;
        }

        telemetry.addData("Low Blue", phase);
        telemetry.addData("Outtake RPM", "%.0f / %.0f",
                outtake.getOuttakeRPM(), outtake.getTargetRPM());
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    private void enter(Phase next) {
        phase = next;
        timer.reset();
    }

    private void follow(PathChain path, Phase next) {
        follower.followPath(path, DRIVE_POWER, true);
        enter(next);
    }

    private void beginFeed(Phase next) {
        outtake.setStopper(true);
        intake.updateIntake2(true, 1.0);
        enter(next);
    }

    @Override
    public void stop() {
        stopMechanisms();
        if (follower != null) {
            follower.breakFollowing();
        }
    }

    private void stopMechanisms() {
        if (outtake != null) {
            outtake.setStopper(false);
            outtake.stopFlywheel();
        }
        if (intake != null) {
            intake.stop();
        }
    }

    private enum Phase {
        READY, OPENING, PRELOAD_FEED, TO_FLOWER, COLLECTING, RETURNING, FINAL_FEED, PARKING, FINISHED
    }
}
