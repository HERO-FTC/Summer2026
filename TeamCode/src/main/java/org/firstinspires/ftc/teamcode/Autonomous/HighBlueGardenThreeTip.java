package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.config.RoboInit;
import org.firstinspires.ftc.teamcode.pedroPathing.BioBuzzConstants;

@Autonomous(name = "High Blue - Garden and Two Flowers", group = "Pedro Pathing")
public class HighBlueGardenThreeTip extends OpMode {
    private static final double SWEEP_POWER = 0.40;
    private static final double TRANSIT_POWER = 0.65;
    private static final double FLOWER_HOLD_SECONDS = 1.0;
    private static final double END_TIMEOUT_MS = 500;
    private static final double OPENING_SPINUP_SECONDS = 5.0;
    private static final double GARDEN_HOLD_SECONDS = 1.0;
    private static final double FEED_SECONDS = 1.5;
    private static final double FOLLOW_THROUGH_SECONDS = 1.5;

    private final Pose start = new Pose(107, 130, 0);
    private final Pose gardenExit = new Pose(133, 130, 0);
    private final Pose lowScore = new Pose(113.61887647337832, 12.95504961175434, 0);

    // Candidate pickup poses. Verify intake reach and clearance on the field.
    private final Pose southFlower = new Pose(95.4, 18, Math.toRadians(270));
    private final Pose eastFlower = new Pose(125, 96.1804, 0);
    private Follower follower;
    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    private GardenShotTagCheck tagCheck;
    private PathChain sweep;
    private PathChain crossToLowSide;
    private PathChain toSouthFlower;
    private PathChain southToOpeningShot;
    private PathChain toEastFlower;
    private PathChain toHighShot;
    private int shotNumber = 1;
    private final ElapsedTime shotTimer = new ElapsedTime();
    private Phase phase = Phase.READY;

    @Override
    public void init() {
        RoboInit robot = new RoboInit(hardwareMap);
        intake = new IntakeSubsystemV2(robot, hardwareMap);
        outtake = new ShooterTurretSubsystemV2(robot);
        outtake.setBrake(false);
        stopMechanisms();
        tagCheck = new GardenShotTagCheck(hardwareMap, true);
        follower = BioBuzzConstants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        sweep = follower.pathBuilder()
                .addPath(new BezierLine(start, gardenExit))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        crossToLowSide = follower.pathBuilder()
                .addPath(new BezierCurve(gardenExit, new Pose(113, 117), lowScore))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();

        toSouthFlower = follower.pathBuilder()
                .addPath(new BezierLine(lowScore, southFlower))
                .setLinearHeadingInterpolation(lowScore.getHeading(), southFlower.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        southToOpeningShot = follower.pathBuilder()
                .addPath(new BezierCurve(southFlower, new Pose(128, 46), new Pose(120, 102), start))
                .setLinearHeadingInterpolation(southFlower.getHeading(), start.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        toEastFlower = follower.pathBuilder()
                .addPath(new BezierCurve(start, new Pose(110, 122), new Pose(115, 96.1804), eastFlower))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        toHighShot = follower.pathBuilder()
                .addPath(new BezierCurve(eastFlower, new Pose(115, 96.1804), new Pose(110, 122), start))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
    }

    @Override
    public void start() {
        shotNumber = 1;
        phase = Phase.OPENING_SPINUP;
        outtake.startFlywheel();
        intake.run(1.0);
        intake.updateIntake2(false, 1.0);
        shotTimer.reset();
    }

    @Override
    public void loop() {
        follower.update();
        if (phase == Phase.OPENING_SPINUP && shotTimer.seconds() >= OPENING_SPINUP_SECONDS) {
            beginFeed(Phase.OPENING_FEED);
        } else if (phase == Phase.OPENING_FEED && shotTimer.seconds() >= FEED_SECONDS) {
            outtake.setStopper(false);
            intake.updateIntake2(false, 1.0);
            follower.followPath(sweep, SWEEP_POWER, true);
            phase = Phase.SWEEPING;
        } else if (phase == Phase.SWEEPING && !follower.isBusy()) {
            shotTimer.reset();
            phase = Phase.HOLDING_AT_GARDEN;
        } else if (phase == Phase.HOLDING_AT_GARDEN
                && shotTimer.seconds() >= GARDEN_HOLD_SECONDS) {
            follower.followPath(crossToLowSide, SWEEP_POWER, true);
            phase = Phase.CROSSING_TO_LOW_SIDE;
        } else if ((phase == Phase.CROSSING_TO_LOW_SIDE || phase == Phase.TO_SHOT)
                && !follower.isBusy()) {
            if (phase == Phase.CROSSING_TO_LOW_SIDE) {
                shotNumber = 2;
            }
            tagCheck.begin();
            phase = Phase.WAITING_FOR_TAG;
        } else if (phase == Phase.TO_FLOWER && !follower.isBusy()) {
            shotTimer.reset();
            phase = Phase.HOLDING_AT_FLOWER;
        } else if (phase == Phase.HOLDING_AT_FLOWER
                && shotTimer.seconds() >= FLOWER_HOLD_SECONDS) {
            follower.followPath(shotNumber == 3 ? southToOpeningShot : toHighShot, TRANSIT_POWER, true);
            phase = Phase.TO_SHOT;
        } else if (phase == Phase.WAITING_FOR_TAG && tagCheck.readyToShoot()) {
            beginFeed(Phase.FINAL_FEED);
        } else if (phase == Phase.FINAL_FEED && shotTimer.seconds() >= FEED_SECONDS) {
            outtake.setStopper(false);
            if (shotNumber < 4) {
                shotNumber++;
                intake.updateIntake2(false, 1.0);
                follower.followPath(shotNumber == 3 ? toSouthFlower : toEastFlower, SWEEP_POWER, true);
                phase = Phase.TO_FLOWER;
            } else {
                intake.stop();
                shotTimer.reset();
                phase = Phase.FOLLOW_THROUGH;
            }
        } else if (phase == Phase.FOLLOW_THROUGH && shotTimer.seconds() >= FOLLOW_THROUGH_SECONDS) {
            outtake.stopFlywheel();
            phase = Phase.FINISHED;
        }
        telemetry.addData("Blue auto", phase);
        telemetry.addData("Volley", shotNumber);
        if (phase == Phase.WAITING_FOR_TAG) {
            telemetry.addData("Scoring camera", tagCheck.status());
        }
        telemetry.addData("Outtake RPM", "%.0f / %.0f",
                outtake.getOuttakeRPM(), outtake.getTargetRPM());
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void stop() {
        stopMechanisms();
        if (tagCheck != null) {
            tagCheck.close();
        }
        if (follower != null) {
            follower.breakFollowing();
        }
    }

    private void beginFeed(Phase feedPhase) {
        outtake.setStopper(true);
        intake.updateIntake2(true, 1.0);
        shotTimer.reset();
        phase = feedPhase;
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
        READY, OPENING_SPINUP, OPENING_FEED,
        SWEEPING, HOLDING_AT_GARDEN, CROSSING_TO_LOW_SIDE, TO_FLOWER, HOLDING_AT_FLOWER, TO_SHOT,
        WAITING_FOR_TAG, FINAL_FEED, FOLLOW_THROUGH, FINISHED
    }
}
