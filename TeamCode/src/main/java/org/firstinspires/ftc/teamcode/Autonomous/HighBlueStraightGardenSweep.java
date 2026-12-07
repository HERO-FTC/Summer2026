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

@Autonomous(name = "High Blue - Two Shot Garden", group = "Pedro Pathing")
public class HighBlueStraightGardenSweep extends OpMode {
    private static final double SWEEP_POWER = 0.40;
    private static final double CROSSING_POWER = 1.0;
    private static final double LOW_SCORE_APPROACH_POWER = 0.55;
    private static final double LOW_SCORE_SLOWDOWN_INCHES = 14.0;
    private static final double LOW_SCORE_SETTLE_TIMEOUT_MS = 850;
    private static final double END_TIMEOUT_MS = 500;
    private static final double OPENING_SPINUP_SECONDS = 5.0;
    private static final double GARDEN_HOLD_SECONDS = 1.0;
    private static final double LOW_SIDE_TURRET_POSITION = 0.65;
    private static final double SECOND_SHOT_POSITION_TOLERANCE_INCHES = 3.0;
    private static final double SECOND_SHOT_HEADING_TOLERANCE_DEGREES = 4.0;
    private static final double SECOND_SHOT_SETTLE_SECONDS = 0.20;
    private static final double SECOND_SHOT_TIMEOUT_SECONDS = 2.5;
    private static final double FEED_SECONDS = 1.5;
    private static final double FOLLOW_THROUGH_SECONDS = 1.5;

    private final Pose start = new Pose(107, 130, 0);
    private final Pose gardenExit = new Pose(133, 130, 0);
    private final Pose sideLane = new Pose(123, 115, 0);
    private final Pose lowScore = new Pose(129.61887647337832, 12.95504961175434, Math.PI);

    // Previous flower route, staged for the full autonomous:
    // private final Pose highScore = pose(83, 129.375, 270);
    // private final Pose eastFlower = pose(117.9848, 96.1804, 0);
    // new Leg("East flower pickup",
    //         curve(highScore, new Pose(98.2445, 115.2565), new Pose(110.1279, 109.9609), eastFlower),
    //         PICKUP_POWER),
    // new Leg("Return high with flower four",
    //         curve(eastFlower, new Pose(110.1279, 109.9609), new Pose(98.2445, 115.2565), highScore),
    //         TRANSIT_POWER),

    private Follower follower;
    private RoboInit robot;
    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    // private GardenShotTagCheck tagCheck;
    private PathChain sweep;
    private PathChain crossToLowSide;
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private Phase phase = Phase.READY;

    @Override
    public void init() {
        robot = new RoboInit(hardwareMap);
        intake = new IntakeSubsystemV2(robot, hardwareMap);
        outtake = new ShooterTurretSubsystemV2(robot);
        outtake.setBrake(false);
        stopMechanisms();
        // tagCheck = new GardenShotTagCheck(hardwareMap, true);
        follower = BioBuzzConstants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        sweep = follower.pathBuilder()
                .addPath(new BezierLine(start, gardenExit))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(END_TIMEOUT_MS)
                .build();
        crossToLowSide = follower.pathBuilder()
                .addPath(new BezierCurve(gardenExit, new Pose(123, 130), sideLane))
                .setConstantHeadingInterpolation(start.getHeading())
                .addPath(new BezierLine(sideLane, lowScore))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(LOW_SCORE_SETTLE_TIMEOUT_MS)
                .build();
    }

    @Override
    public void start() {
        robot.turret.setPosition(0.20);
        phase = Phase.OPENING_SPINUP;
        outtake.startFlywheel();
        intake.run(1.0);
        intake.updateIntake2(false, 1.0);
        shotTimer.reset();
    }

    @Override
    public void loop() {
        if (phase == Phase.CROSSING_TO_LOW_SIDE) {
            slowDownForLowScore();
        }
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
            robot.turret.setPosition(LOW_SIDE_TURRET_POSITION);
            follower.followPath(crossToLowSide, CROSSING_POWER, true);
            phase = Phase.CROSSING_TO_LOW_SIDE;
        } else if (phase == Phase.CROSSING_TO_LOW_SIDE && !follower.isBusy()) {
            follower.setMaxPowerScaling(CROSSING_POWER);
            follower.holdPoint(lowScore, false);
            // tagCheck.begin();
            // phase = Phase.WAITING_FOR_TAG;
            shotTimer.reset();
            settleTimer.reset();
            phase = Phase.SECOND_SHOT_DELAY;
        // } else if (phase == Phase.WAITING_FOR_TAG && tagCheck.readyToShoot()) {
        //     beginFeed(Phase.FINAL_FEED);
        } else if (phase == Phase.SECOND_SHOT_DELAY) {
            if (!atLowScorePose()) {
                settleTimer.reset();
            }
            if (settleTimer.seconds() >= SECOND_SHOT_SETTLE_SECONDS) {
                beginFeed(Phase.FINAL_FEED);
            } else if (shotTimer.seconds() >= SECOND_SHOT_TIMEOUT_SECONDS) {
                stopMechanisms();
                phase = Phase.FINISHED;
                telemetry.log().add("Second shot skipped: low pose did not settle");
            }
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
        if (phase == Phase.CROSSING_TO_LOW_SIDE) {
            telemetry.addData("Drive power cap", "%.0f%%", follower.getMaxPowerScaling() * 100);
        }
        // if (phase == Phase.WAITING_FOR_TAG) {
        //     telemetry.addData("Second shot camera", tagCheck.status());
        // }
        telemetry.addData("Outtake RPM", "%.0f / %.0f",
                outtake.getOuttakeRPM(), outtake.getTargetRPM());
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void stop() {
        stopMechanisms();
        // if (tagCheck != null) {
        //     tagCheck.close();
        // }
        if (follower != null) {
            follower.breakFollowing();
        }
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
        SWEEPING, HOLDING_AT_GARDEN, CROSSING_TO_LOW_SIDE, SECOND_SHOT_DELAY, FINAL_FEED, FOLLOW_THROUGH, FINISHED
        // WAITING_FOR_TAG
    }
}
