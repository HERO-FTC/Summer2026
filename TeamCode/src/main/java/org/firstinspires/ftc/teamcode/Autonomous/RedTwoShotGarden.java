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

@Autonomous(name = "Red - Two Shot Garden", group = "Pedro Pathing")
public class RedTwoShotGarden extends OpMode {
    private static final double SWEEP_POWER = 0.40;
    private static final double END_TIMEOUT_MS = 500;
    private static final double OPENING_SPINUP_SECONDS = 5.0;
    private static final double GARDEN_HOLD_SECONDS = 1.0;
    private static final double FEED_SECONDS = 1.5;
    private static final double FOLLOW_THROUGH_SECONDS = 1.5;

    private final Pose start = new Pose(37, 14, Math.PI);
    private final Pose gardenExit = new Pose(11, 14, Math.PI);

    private Follower follower;
    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    private GardenShotTagCheck tagCheck;
    private PathChain sweep;
    private PathChain returnToScore;
    private final ElapsedTime shotTimer = new ElapsedTime();
    private Phase phase = Phase.READY;

    @Override
    public void init() {
        RoboInit robot = new RoboInit(hardwareMap);
        intake = new IntakeSubsystemV2(robot, hardwareMap);
        outtake = new ShooterTurretSubsystemV2(robot);
        outtake.setBrake(false);
        stopMechanisms();
        tagCheck = new GardenShotTagCheck(hardwareMap, false);
        follower = BioBuzzConstants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        sweep = follower.pathBuilder()
                .addPath(new BezierLine(start, gardenExit))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        returnToScore = follower.pathBuilder()
                .addPath(new BezierCurve(gardenExit, new Pose(22, 22), new Pose(33, 22), start))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
    }

    @Override
    public void start() {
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
            follower.followPath(returnToScore, SWEEP_POWER, true);
            phase = Phase.RETURNING;
        } else if (phase == Phase.RETURNING && !follower.isBusy()) {
            tagCheck.begin();
            phase = Phase.WAITING_FOR_TAG;
        } else if (phase == Phase.WAITING_FOR_TAG && tagCheck.readyToShoot()) {
            beginFeed(Phase.FINAL_FEED);
        } else if (phase == Phase.FINAL_FEED && shotTimer.seconds() >= FEED_SECONDS) {
            outtake.setStopper(false);
            intake.stop();
            shotTimer.reset();
            phase = Phase.FOLLOW_THROUGH;
        } else if (phase == Phase.FOLLOW_THROUGH && shotTimer.seconds() >= FOLLOW_THROUGH_SECONDS) {
            outtake.stopFlywheel();
            phase = Phase.FINISHED;
        }
        telemetry.addData("Garden sweep", phase);
        if (phase == Phase.WAITING_FOR_TAG) {
            telemetry.addData("Second shot camera", tagCheck.status());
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
        SWEEPING, HOLDING_AT_GARDEN, RETURNING, WAITING_FOR_TAG, FINAL_FEED, FOLLOW_THROUGH, FINISHED
    }
}
