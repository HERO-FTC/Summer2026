package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.config.RoboInit;
import org.firstinspires.ftc.teamcode.pedroPathing.BioBuzzConstants;

@Autonomous(name = "2 Tip Blue", group = "Pedro Pathing")
public class highBLue2TIp extends OpMode {
    private static final double AUTO_LIMIT_SECONDS = 30.0;
    private static final double TURRET_ZERO_POSITION = 0.95;
    private static final double SWEEP_POWER = 0.42;
    private static final double CROSSING_POWER = 1.0;
    private static final double LOW_SCORE_APPROACH_POWER = 0.57;
    private static final double LOW_SCORE_SLOWDOWN_INCHES = 14.0;
    private static final double PATH_TIMEOUT_MS = 850.0;
    private static final double GARDEN_HOLD_SECONDS = 1.0;
    private static final double FLOWER_UP_POSITION = RoboInit.FLOWER_BAR_AUTO_INIT_POSITION;
    private static final double FLOWER_ENGAGED_POSITION = 0.40;
    private static final double FLOWER_DEPLOY_SECONDS = 0.4;
    private static final double FLOWER_APPROACH_INCHES = 7.0;
    private static final double SECOND_SHOT_POSITION_TOLERANCE_INCHES = 3.0;
    private static final double SECOND_SHOT_HEADING_TOLERANCE_DEGREES = 4.0;
    private static final double SECOND_SHOT_SETTLE_SECONDS = 0.20;
    private static final double SECOND_SHOT_TIMEOUT_SECONDS = 2.5;
    private static final double FEED_SECONDS = 1.0;
    private static final double FOLLOW_THROUGH_SECONDS = 2.0;

    private final Pose pose1 = new Pose(120.66408726723328, 131.00771577421918, 0.0);
    private final Pose pose2 = new Pose(131.152524817945, pose1.getY(), pose1.getHeading());
    private final Pose pose3 = new Pose(
            119.80729624114763,
            29.26367381910867,
            Math.toRadians(270.0)
    );

    private final Pose pose4 = new Pose(pose3.getX() - 16.0, pose3.getY(), pose3.getHeading());
    private final Pose flowerPickup = new Pose(
            pose4.getX(), pose4.getY() - FLOWER_APPROACH_INCHES, pose4.getHeading()
    );

    private Follower follower;
    private RoboInit robot;
    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    private PathChain sweep;
    private PathChain crossToPose3;
    private PathChain moveToPose4;
    private PathChain moveIntoFlower;
    private PathChain backOutOfFlower;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime flywheelTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime followThroughTimer = new ElapsedTime();
    private boolean followingThrough;
    private Phase phase = Phase.READY;

    @Override
    public void init() {
        robot = new RoboInit(hardwareMap);
        intake = new IntakeSubsystemV2(robot, hardwareMap);
        outtake = new ShooterTurretSubsystemV2(robot, RoboInit.AUTO_OUTTAKE_SPEED_PERCENT);
        robot.flowerBar.setPosition(FLOWER_UP_POSITION);
        robot.turret.setPosition(TURRET_ZERO_POSITION);
        robot.outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setBrake(false);
        stopMechanisms();

        follower = BioBuzzConstants.createFollower(hardwareMap);
        follower.setStartingPose(pose1);
        sweep = follower.pathBuilder()
                .addPath(new BezierLine(pose1, pose2))
                .setConstantHeadingInterpolation(pose1.getHeading())
                .setTimeoutConstraint(500.0)
                .build();
        crossToPose3 = follower.pathBuilder()
                .addPath(new BezierCurve(pose2, new Pose(105.0, 30.0), pose3))
                .setLinearHeadingInterpolation(pose2.getHeading(), pose3.getHeading())
                .setTimeoutConstraint(PATH_TIMEOUT_MS)
                .build();
        moveToPose4 = flowerPath(pose3, pose4);
        moveIntoFlower = flowerPath(pose4, flowerPickup);
        backOutOfFlower = flowerPath(flowerPickup, pose4);
    }

    private PathChain flowerPath(Pose from, Pose to) {
        return follower.pathBuilder()
                .addPath(new BezierLine(from, to))
                .setConstantHeadingInterpolation(from.getHeading())
                .setTimeoutConstraint(PATH_TIMEOUT_MS)
                .build();
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("2 Tip Blue", "Ready");
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        phase = Phase.OPENING_SPINUP;
        outtake.startFlywheelWithBoost();
        flywheelTimer.reset();
        shotTimer.reset();
    }

    @Override
    public void loop() {
        outtake.updateFlywheelSpinup();
        double elapsed = autoTimer.seconds();
        if (elapsed >= AUTO_LIMIT_SECONDS) {
            stopMechanisms();
            follower.breakFollowing();
            phase = Phase.TIMED_OUT;
            telemetry.addData("2 Tip Blue", "30-second cutoff");
            telemetry.update();
            return;
        }

        if (phase == Phase.CROSSING_TO_POSE_3) {
            slowDownForPose3();
        }
        follower.update();

        if (followingThrough && followThroughTimer.seconds() >= FOLLOW_THROUGH_SECONDS) {
            stopOuttake();
        }

        if (phase == Phase.OPENING_SPINUP && flywheelTimer.seconds() >= RoboInit.AUTO_INTAKE_START_SECONDS) {
            intake.run(1.0);
            intake.updateIntake2(false, 1.0);
        }
        if (phase == Phase.OPENING_SPINUP && flywheelReady()) {
            beginFeed(Phase.OPENING_FEED);
        } else if (phase == Phase.OPENING_FEED && shotTimer.seconds() >= FEED_SECONDS) {
            beginFollowThrough();
            robot.flowerBar.setPosition(FLOWER_ENGAGED_POSITION);
            follower.followPath(sweep, RoboInit.AUTO_GARDEN_PICKUP_POWER, true);
            phase = Phase.SWEEPING;
        } else if (phase == Phase.SWEEPING && !follower.isBusy()) {
            robot.flowerBar.setPosition(FLOWER_UP_POSITION);
            shotTimer.reset();
            phase = Phase.HOLDING_AT_GARDEN;
        } else if (phase == Phase.HOLDING_AT_GARDEN
                && shotTimer.seconds() >= GARDEN_HOLD_SECONDS) {
            followingThrough = false;
            outtake.setSpeedPercent(RoboInit.AUTO_SECOND_SHOT_SPEED_PERCENT);
            outtake.startFlywheel();
            flywheelTimer.reset();
            follower.followPath(crossToPose3, CROSSING_POWER, true);
            phase = Phase.CROSSING_TO_POSE_3;
        } else if (phase == Phase.CROSSING_TO_POSE_3 && !follower.isBusy()) {
            follower.setMaxPowerScaling(CROSSING_POWER);
            follower.holdPoint(pose3, false);
            shotTimer.reset();
            settleTimer.reset();
            phase = Phase.SECOND_SHOT_DELAY;
        } else if (phase == Phase.SECOND_SHOT_DELAY) {
            if (!atPose3()) {
                settleTimer.reset();
            }
            if (flywheelReady() && (settleTimer.seconds() >= SECOND_SHOT_SETTLE_SECONDS
                    || shotTimer.seconds() >= SECOND_SHOT_TIMEOUT_SECONDS)) {
                beginFeed(Phase.POSE_3_FEED);
            }
        } else if (phase == Phase.POSE_3_FEED && shotTimer.seconds() >= FEED_SECONDS) {
            closeGateForCollection();
            outtake.setSpeedPercent(RoboInit.AUTO_OUTTAKE_SPEED_PERCENT);
            outtake.startFlywheel();
            robot.flowerBar.setPosition(FLOWER_ENGAGED_POSITION);
            shotTimer.reset();
            phase = Phase.DEPLOYING_FLOWER_BAR;
        } else if (phase == Phase.DEPLOYING_FLOWER_BAR
                && shotTimer.seconds() >= FLOWER_DEPLOY_SECONDS) {
            follower.followPath(moveToPose4, SWEEP_POWER, true);
            phase = Phase.MOVING_TO_POSE_4;
        } else if (phase == Phase.MOVING_TO_POSE_4 && !follower.isBusy()) {
            follower.followPath(moveIntoFlower, SWEEP_POWER, true);
            phase = Phase.MOVING_INTO_FLOWER;
        } else if (phase == Phase.MOVING_INTO_FLOWER && !follower.isBusy() && flywheelReady()) {
            beginFeed(Phase.FLOWER_FEED);
        } else if (phase == Phase.FLOWER_FEED && shotTimer.seconds() >= FEED_SECONDS) {
            closeGateForCollection();
            follower.followPath(backOutOfFlower, SWEEP_POWER, true);
            phase = Phase.BACKING_OUT;
        } else if (phase == Phase.BACKING_OUT && !follower.isBusy()) {
            stopMechanisms();
            follower.breakFollowing();
            phase = Phase.FINISHED;
        }

        telemetry.addData("2 Tip Blue", phase);
        telemetry.addData("Follower busy", follower.isBusy());
        telemetry.addData("Auto seconds", "%.1f", elapsed);
        telemetry.addData("Outtake RPM", "%.0f / %.0f",
                outtake.getOuttakeRPM(), outtake.getTargetRPM());
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    private boolean atPose3() {
        Pose current = follower.getPose();
        double distance = Math.hypot(pose3.getX() - current.getX(), pose3.getY() - current.getY());
        double delta = pose3.getHeading() - current.getHeading();
        double headingError = Math.toDegrees(Math.atan2(Math.sin(delta), Math.cos(delta)));
        telemetry.addData("Pose 3 error", "%.1f in / %+.1f deg", distance, headingError);
        return distance <= SECOND_SHOT_POSITION_TOLERANCE_INCHES
                && Math.abs(headingError) <= SECOND_SHOT_HEADING_TOLERANCE_DEGREES;
    }

    private void slowDownForPose3() {
        Pose current = follower.getPose();
        double remaining = Math.hypot(pose3.getX() - current.getX(), pose3.getY() - current.getY());
        if (Double.isFinite(remaining)) {
            double fraction = Math.min(1.0, remaining / LOW_SCORE_SLOWDOWN_INCHES);
            double cap = LOW_SCORE_APPROACH_POWER
                    + fraction * (CROSSING_POWER - LOW_SCORE_APPROACH_POWER);
            follower.setMaxPowerScaling(Math.min(follower.getMaxPowerScaling(), cap));
        }
    }

    private void beginFeed(Phase feedPhase) {
        outtake.setStopper(true);
        intake.updateIntake2(true, 1.0);
        shotTimer.reset();
        phase = feedPhase;
    }

    private boolean flywheelReady() {
        return flywheelTimer.seconds() >= RoboInit.AUTO_OUTTAKE_SPINUP_SECONDS;
    }

    private void closeGateForCollection() {
        outtake.setStopper(false);
        intake.updateIntake2(false, 1.0);
    }

    private void beginFollowThrough() {
        closeGateForCollection();
        followThroughTimer.reset();
        followingThrough = true;
    }

    private void stopOuttake() {
        followingThrough = false;
        outtake.stopFlywheel();
        outtake.stop();
    }

    private void stopIntake() {
        intake.stop();
        robot.intake.setPower(0.0);
    }

    private void stopMechanisms() {
        if (outtake != null) {
            stopOuttake();
        }
        if (intake != null) {
            stopIntake();
        }
    }

    @Override
    public void stop() {
        stopMechanisms();
        if (follower != null) {
            follower.breakFollowing();
        }
    }

    private enum Phase {
        READY,
        OPENING_SPINUP,
        OPENING_FEED,
        SWEEPING,
        HOLDING_AT_GARDEN,
        CROSSING_TO_POSE_3,
        SECOND_SHOT_DELAY,
        POSE_3_FEED,
        DEPLOYING_FLOWER_BAR,
        MOVING_TO_POSE_4,
        MOVING_INTO_FLOWER,
        FLOWER_FEED,
        BACKING_OUT,
        FINISHED,
        TIMED_OUT
    }
}