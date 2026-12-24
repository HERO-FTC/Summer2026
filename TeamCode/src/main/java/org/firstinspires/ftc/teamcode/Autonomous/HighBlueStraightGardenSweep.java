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
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.components.aprilTagCameraDetectT;
import org.firstinspires.ftc.teamcode.config.RoboInit;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.teamcode.pedroPathing.BioBuzzConstants;

@Autonomous(name = "High Blue - East Flower and Park", group = "Pedro Pathing")
public class HighBlueStraightGardenSweep extends OpMode {
    private static final double AUTO_LIMIT_SECONDS = 30.0;
    private static final double PARK_DEADLINE_SECONDS = 27.0;
    private static final double FLOWER_BAR_DOWN = 0.40;
    private static final double SWEEP_POWER = 0.42;
    private static final double CROSSING_POWER = 1.0;
    private static final double LOW_SCORE_APPROACH_POWER = 0.57;
    private static final double LOW_SCORE_SLOWDOWN_INCHES = 14.0;
    private static final double LOW_SCORE_SETTLE_TIMEOUT_MS = 850;
    private static final double END_TIMEOUT_MS = 500;
    private static final double GARDEN_HOLD_SECONDS = 1.0;
    private static final double LOW_SIDE_TURRET_POSITION = 0.52;
    private static final double HIGH_SIDE_TURRET_POSITION = 0.98;
    private static final double SECOND_SHOT_POSITION_TOLERANCE_INCHES = 3.0;
    private static final double SECOND_SHOT_HEADING_TOLERANCE_DEGREES = 4.0;
    private static final double SECOND_SHOT_SETTLE_SECONDS = 0.20;
    private static final double SECOND_SHOT_TIMEOUT_SECONDS = 2.5;
    private static final double FEED_SECONDS = 1.;
    private static final double FOLLOW_THROUGH_SECONDS = 2;

    private final Pose start = new Pose(106.66408726723328, 131.00771577421918, 0);
    private final Pose gardenExit = new Pose(131.152524817945, 131.0077157742192, 0);
    private final Pose lowScore = new Pose(94.61600836235975, 22.122259677694533, Math.toRadians(270));

    private Follower follower;
    private RoboInit robot;
    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    private final aprilTagCameraDetectT tagCamera = new aprilTagCameraDetectT();
    private PathChain sweep;
    private PathChain crossToLowSide;
    private PathChain moveToFinalPose;
    private PathChain returnHigh;
    private PathChain collectEastFlower;
    private PathChain returnWithFlower;
    private PathChain park;
    private Pose parkPose;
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
        robot.flowerBar.setPosition(RoboInit.FLOWER_BAR_AUTO_INIT_POSITION);
        robot.outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setBrake(false);
        stopMechanisms();
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
        if (webcam != null) {
            tagCamera.init(webcam);
        }
        follower = BioBuzzConstants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        sweep = follower.pathBuilder()
                .addPath(new BezierLine(start, gardenExit))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        crossToLowSide = follower.pathBuilder()
                .addPath(new BezierCurve(gardenExit, new Pose(123, 30), lowScore))
                .setLinearHeadingInterpolation(start.getHeading(), lowScore.getHeading())
                .setTimeoutConstraint(LOW_SCORE_SETTLE_TIMEOUT_MS)
                .build();

        Pose finalPose = new Pose(94.67380406514306, 12.846415714211313, lowScore.getHeading());
        moveToFinalPose = follower.pathBuilder()
                .addPath(new BezierLine(lowScore, finalPose))
                .setConstantHeadingInterpolation(lowScore.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();

        Pose highScore = new Pose(101.28878904967664, 121.71603432315703, 0);
        Pose flowerEntry = new Pose(127.39238236545879, 94.2596465075947, 0);
        Pose flowerPickup = new Pose(131.5537772261411, 94.06856719107935, 0);
        Pose finalShot = new Pose(101.52092811628809, 121.48058759798525, 0);
        parkPose = new Pose(131.02602809443192, 45.60131611246081, 0);

        returnHigh = follower.pathBuilder()
                .addPath(new BezierCurve(finalPose, new Pose(130, 46.90086448834525, 0), highScore))
                .setLinearHeadingInterpolation(finalPose.getHeading(), highScore.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        collectEastFlower = follower.pathBuilder()
                .addPath(new BezierLine(highScore, flowerEntry))
                .setConstantHeadingInterpolation(0)
                .addPath(new BezierLine(flowerEntry, flowerPickup))
                .setConstantHeadingInterpolation(0)
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        returnWithFlower = follower.pathBuilder()
                .addPath(new BezierLine(flowerPickup, finalShot))
                .setConstantHeadingInterpolation(0)
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        park = follower.pathBuilder()
                .addPath(new BezierLine(finalShot, parkPose))
                .setConstantHeadingInterpolation(0)
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("Garden sweep", "Ready");
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        robot.turret.setPosition(0.20);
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
            if (phase != Phase.TIMED_OUT) {
                stopMechanisms();
                follower.breakFollowing();
                phase = Phase.TIMED_OUT;
                telemetry.addData("Auto result", "30-second cutoff");
                telemetry.update();
            }
            return;
        }
        if (parksAfterFinalShot() && elapsed >= PARK_DEADLINE_SECONDS
                && phase != Phase.PARKING && phase != Phase.FINISHED) {
            startDeadlinePark();
        }
        if (phase == Phase.CROSSING_TO_LOW_SIDE) {
            slowDownForLowScore();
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
            stopOuttake();
            robot.flowerBar.setPosition(FLOWER_BAR_DOWN);
            startCollection();
            follower.followPath(sweep, RoboInit.AUTO_GARDEN_PICKUP_POWER, true);
            phase = Phase.SWEEPING;
        } else if (phase == Phase.SWEEPING && !follower.isBusy()) {
            stopIntake();
            shotTimer.reset();
            phase = Phase.HOLDING_AT_GARDEN;
        } else if (phase == Phase.HOLDING_AT_GARDEN
                && shotTimer.seconds() >= GARDEN_HOLD_SECONDS) {
            robot.turret.setPosition(LOW_SIDE_TURRET_POSITION);
            outtake.setSpeedPercent(RoboInit.AUTO_SECOND_SHOT_SPEED_PERCENT);
            outtake.startFlywheel();
            flywheelTimer.reset();
            robot.flowerBar.setPosition(FLOWER_BAR_DOWN);
            follower.followPath(crossToLowSide, CROSSING_POWER, true);
            phase = Phase.CROSSING_TO_LOW_SIDE;
        } else if (phase == Phase.CROSSING_TO_LOW_SIDE && !follower.isBusy()) {
            follower.setMaxPowerScaling(CROSSING_POWER);
            follower.holdPoint(lowScore, false);

            shotTimer.reset();
            settleTimer.reset();
            phase = Phase.SECOND_SHOT_DELAY;
        } else if (phase == Phase.SECOND_SHOT_DELAY) {
            if (!atLowScorePose()) {
                settleTimer.reset();
            }
            boolean tagSeen = seesBlueTag();
            telemetry.addData("Blue tag seen", tagSeen);
            if (tagSeen && settleTimer.seconds() >= SECOND_SHOT_SETTLE_SECONDS && flywheelReady()) {
                beginFeed(Phase.FINAL_FEED);
            } else if (shotTimer.seconds() >= SECOND_SHOT_TIMEOUT_SECONDS && flywheelReady()) {
                stopMechanisms();
                startFinalMove();
                telemetry.log().add("Second shot skipped: blue tag or settled pose unavailable");
            }
        } else if (phase == Phase.FINAL_FEED && shotTimer.seconds() >= FEED_SECONDS) {
            beginFollowThrough();
            startFinalMove();
        }
        if (phase == Phase.MOVING_TO_FINAL_POSE && !follower.isBusy()) {
            robot.flowerBar.setPosition(RoboInit.FLOWER_BAR_AUTO_INIT_POSITION);
            robot.turret.setPosition(HIGH_SIDE_TURRET_POSITION);
            followingThrough = false;
            outtake.setSpeedPercent(RoboInit.AUTO_OUTTAKE_SPEED_PERCENT);
            outtake.startFlywheel();
            flywheelTimer.reset();
            shotTimer.reset();
            follower.followPath(returnHigh, CROSSING_POWER, true);
            phase = Phase.RETURNING_HIGH;
        } else if (phase == Phase.RETURNING_HIGH && !follower.isBusy() && flywheelReady()) {
            beginFeed(Phase.HIGH_FEED);
        } else if (phase == Phase.HIGH_FEED && shotTimer.seconds() >= FEED_SECONDS) {
            stopOuttake();
            startCollection();
            robot.flowerBar.setPosition(FLOWER_BAR_DOWN);
            follower.followPath(collectEastFlower, SWEEP_POWER, true);
            phase = Phase.COLLECTING_EAST_FLOWER;
        } else if (phase == Phase.COLLECTING_EAST_FLOWER && !follower.isBusy()) {
            stopIntake();
            robot.flowerBar.setPosition(RoboInit.FLOWER_BAR_AUTO_INIT_POSITION);
            robot.turret.setPosition(HIGH_SIDE_TURRET_POSITION);
            outtake.startFlywheel();
            flywheelTimer.reset();
            shotTimer.reset();
            follower.followPath(returnWithFlower, CROSSING_POWER, true);
            phase = Phase.RETURNING_WITH_FLOWER;
        } else if (phase == Phase.RETURNING_WITH_FLOWER && !follower.isBusy() && flywheelReady()) {
            beginFeed(Phase.LAST_HIGH_FEED);
        } else if (phase == Phase.LAST_HIGH_FEED && shotTimer.seconds() >= FEED_SECONDS) {
            beginFollowThrough();
            if (parksAfterFinalShot()) {
                follower.followPath(park, CROSSING_POWER, true);
                phase = Phase.PARKING;
            } else {
                phase = Phase.TEST_FINAL_FOLLOW_THROUGH;
            }
        } else if (phase == Phase.TEST_FINAL_FOLLOW_THROUGH && !followingThrough) {
            follower.breakFollowing();
            phase = Phase.FINISHED;
        } else if (phase == Phase.PARKING && !follower.isBusy()) {
            phase = Phase.FINISHED;
        }
        telemetry.addData("Garden sweep", phase);
        telemetry.addData("Follower busy", follower.isBusy());
        telemetry.addData("Auto seconds left", "%.1f", AUTO_LIMIT_SECONDS - elapsed);
        if (phase == Phase.CROSSING_TO_LOW_SIDE) {
            telemetry.addData("Drive power cap", "%.0f%%", follower.getMaxPowerScaling() * 100);
        }
        telemetry.addData("Outtake RPM", "%.0f / %.0f",
                outtake.getOuttakeRPM(), outtake.getTargetRPM());
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void stop() {
        stopMechanisms();
        tagCamera.close();
        if (follower != null) {
            follower.breakFollowing();
        }
    }

    private boolean seesBlueTag() {
        if (!tagCamera.isStreaming()) {
            return false;
        }
        for (AprilTagClusterDetection cluster : tagCamera.getClusterDetections()) {
            if (cluster.metadata != null && cluster.metadata.name != null
                    && cluster.metadata.name.startsWith("B")) {
                return true;
            }
        }
        return false;
    }

    private boolean atLowScorePose() {
        Pose current = follower.getPose();
        double distance = Math.hypot(lowScore.getX() - current.getX(),
                lowScore.getY() - current.getY());
        double delta = lowScore.getHeading() - current.getHeading();
        double headingError = Math.toDegrees(Math.atan2(Math.sin(delta), Math.cos(delta)));
        telemetry.addData("Low pose error", "%.1f in / %+.1f deg", distance, headingError);
        return distance <= SECOND_SHOT_POSITION_TOLERANCE_INCHES
                && Math.abs(headingError) <= SECOND_SHOT_HEADING_TOLERANCE_DEGREES;
    }

    private void slowDownForLowScore() {
        Pose current = follower.getPose();
        double remaining = Math.hypot(lowScore.getX() - current.getX(),
                lowScore.getY() - current.getY());
        if (Double.isFinite(remaining)) {
            double fraction = Math.min(1.0, remaining / LOW_SCORE_SLOWDOWN_INCHES);
            double cap = LOW_SCORE_APPROACH_POWER
                    + fraction * (CROSSING_POWER - LOW_SCORE_APPROACH_POWER);
            // Keep the cap from climbing again if the chassis overshoots.
            follower.setMaxPowerScaling(Math.min(follower.getMaxPowerScaling(), cap));
        }
    }

    private void startDeadlinePark() {
        stopMechanisms();
        robot.flowerBar.setPosition(RoboInit.FLOWER_BAR_AUTO_INIT_POSITION);
        Pose current = follower.getPose();
        double distance = Math.hypot(current.getX() - parkPose.getX(), current.getY() - parkPose.getY());
        if (distance <= SECOND_SHOT_POSITION_TOLERANCE_INCHES) {
            follower.breakFollowing();
            phase = Phase.FINISHED;
            return;
        }

        PathChain directPark = follower.pathBuilder()
                .addPath(new BezierLine(current, parkPose))
                .setConstantHeadingInterpolation(current.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        follower.followPath(directPark, CROSSING_POWER, true);
        phase = Phase.PARKING;
        telemetry.log().add("Parking deadline reached");
    }

    private void startFinalMove() {
        follower.followPath(moveToFinalPose, LOW_SCORE_APPROACH_POWER, true);
        phase = Phase.MOVING_TO_FINAL_POSE;
    }

    private void startCollection() {
        intake.run(1.0);
        intake.updateIntake2(false, 1.0);
    }

    private void beginFeed(Phase feedPhase) {
        intake.run(1.0);
        outtake.setStopper(true);
        intake.updateIntake2(true, 1.0);
        shotTimer.reset();
        phase = feedPhase;
    }

    protected boolean parksAfterFinalShot() {
        return true;
    }

    private boolean flywheelReady() {
        return flywheelTimer.seconds() >= RoboInit.AUTO_OUTTAKE_SPINUP_SECONDS;
    }

    private void beginFollowThrough() {
        outtake.setStopper(false);
        stopIntake();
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

    private enum Phase {
        READY, OPENING_SPINUP, OPENING_FEED,
        SWEEPING, HOLDING_AT_GARDEN, CROSSING_TO_LOW_SIDE, SECOND_SHOT_DELAY, FINAL_FEED, MOVING_TO_FINAL_POSE,
        RETURNING_HIGH, HIGH_FEED, COLLECTING_EAST_FLOWER, RETURNING_WITH_FLOWER,
        LAST_HIGH_FEED, TEST_FINAL_FOLLOW_THROUGH, PARKING, FINISHED, TIMED_OUT
    }
}
