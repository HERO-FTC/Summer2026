package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.config.RoboInit;
import org.firstinspires.ftc.teamcode.pedroPathing.BioBuzzConstants;

@Autonomous(name = "2HB - Pose 3 Shot", group = "Pedro Pathing")
public class TwoHBPose3Shot extends OpMode {
    private static final double AUTO_LIMIT_SECONDS = 30.0;
    private static final double TURRET_POSITION = 0.93;
    private static final double POSE_3_TURRET_POSITION = 0.89;
    private static final double POSE_3_TARGET_RPM = 3234.0;
    private static final double FLOWER_BAR_UP = 1;
    private static final int POSE_1_OUTTAKE_SPEED_PERCENT = 56;
    private static final double INTAKE_START_SECONDS = 5.5;
    private static final double SPINUP_TIMEOUT_SECONDS = 7;
    private static final double FEED_SECONDS = 1.0;
    private static final double GARDEN_HOLD_SECONDS = 1.5;
    private static final double SWEEP_POWER = 0.40;
    private static final double CROSSING_POWER = 0.77; //.75
    private static final double POSE_3_APPROACH_POWER = CROSSING_POWER * 0.85;
    private static final double POSE_3_SLOWDOWN_INCHES = 14.0;
    private static final double TURN_START_PROGRESS = 0.15;
    private static final double TURN_END_PROGRESS = 0.75;
    private static final double POSITION_TOLERANCE_INCHES = 3.0;
    private static final double HEADING_TOLERANCE_DEGREES = 4.0;
    private static final double SETTLE_SECONDS = 0.20;
    private static final double SECOND_SHOT_TIMEOUT_SECONDS = 2.5;
    private static final double WALL_APPROACH_X = 160.5;
    private static final double WALL_APPROACH_POWER = 0.35;
    private static final double WALL_APPROACH_TIMEOUT_SECONDS = 2.5;

    // Drive legs from the attached 2HB.pp.
    private final Pose start = new Pose(120.66408726723328, 131.00771577421918, Math.toRadians(0.0));
    private final Pose gardenEnd = new Pose(132.875, 131.00771577421918, Math.toRadians(0.0));
    private final Pose end = new Pose(121.0, 22.710419652831556, Math.toRadians(270.0));
    private final Pose pose4 = new Pose(WALL_APPROACH_X, end.getY(), end.getHeading());

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private Follower follower;
    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    private Servo turret;
    private double shotTargetRPM;
    private PathChain sweep;
    private PathChain crossing;
    private PathChain wallApproach;
    private Phase phase = Phase.READY;

    @Override
    public void init() {
        RoboInit robot = new RoboInit(hardwareMap);
        intake = new IntakeSubsystemV2(robot, hardwareMap);
        outtake = new ShooterTurretSubsystemV2(robot, POSE_1_OUTTAKE_SPEED_PERCENT);
        turret = robot.turret;
        turret.setPosition(TURRET_POSITION);
        robot.flowerBar.setPosition(FLOWER_BAR_UP);
        robot.outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setBrake(false);
        stopMechanisms();

        follower = BioBuzzConstants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        sweep = follower.pathBuilder()
                .addPath(new BezierLine(start, gardenEnd))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(500.0)
                .build();
        crossing = follower.pathBuilder()
                .addPath(new BezierCurve(gardenEnd, new Pose(110.82407517030728, 108.11463829788282), end))
                .setLinearHeadingInterpolation(gardenEnd.getHeading(), end.getHeading(),
                        TURN_END_PROGRESS, TURN_START_PROGRESS)
                .setTimeoutConstraint(850.0)
                .build();
        wallApproach = follower.pathBuilder()
                .addPath(new BezierLine(end, pose4))
                .setConstantHeadingInterpolation(end.getHeading())
                .setTimeoutConstraint(500.0)
                .build();
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("2HB pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        phaseTimer.reset();
        shotTargetRPM = outtake.getTargetRPM();
        outtake.startFlywheel(shotTargetRPM);
        phase = Phase.SPINUP;
    }

    @Override
    public void loop() {
        if (phase == Phase.FINISHED || phase == Phase.TIMED_OUT
                || phase == Phase.POSE_3_NOT_SETTLED) {
            return;
        }

        if (autoTimer.seconds() >= AUTO_LIMIT_SECONDS) {
            finish(Phase.TIMED_OUT);
        } else {
            if (phase == Phase.CROSSING) {
                slowDownForPose3();
            }
            follower.update();
            advancePhase();
        }

        telemetry.addData("2HB", phase);
        telemetry.addData("Pose", follower.getPose());
        if (phase == Phase.CROSSING || phase == Phase.SETTLING_AT_POSE_3) {
            double targetHeading = phase == Phase.CROSSING
                    ? follower.getCurrentPath().getHeadingGoal(follower.getCurrentTValue())
                    : end.getHeading();
            telemetry.addData("Heading actual / target", "%.1f / %.1f deg",
                    Math.toDegrees(follower.getPose().getHeading()), Math.toDegrees(targetHeading));
        }
        telemetry.addData("Outtake RPM", "%.0f / %.0f",
                outtake.getOuttakeRPM(), shotTargetRPM);
        telemetry.update();
    }

    private void advancePhase() {
        switch (phase) {
            case SPINUP:
                if (phaseTimer.seconds() >= INTAKE_START_SECONDS) {
                    intake.run(1.0);
                    intake.updateIntake2(false, 1.0);
                    phase = Phase.WAITING_FOR_PRELOAD_RPM;
                }
                break;
            case WAITING_FOR_PRELOAD_RPM:
                if (outtake.getOuttakeRPM() >= 0.95 * shotTargetRPM
                        || phaseTimer.seconds() >= SPINUP_TIMEOUT_SECONDS) {
                    beginFeed(Phase.PRELOAD_FEED);
                }
                break;
            case PRELOAD_FEED:
                if (phaseTimer.seconds() >= FEED_SECONDS) {
                    outtake.setStopper(false);
                    outtake.stopFlywheel();
                    intake.updateIntake2(false, 1.0);
                    follower.followPath(sweep, SWEEP_POWER, true);
                    phase = Phase.SWEEPING;
                }
                break;
            case SWEEPING:
                if (!follower.isBusy()) {
                    phaseTimer.reset();
                    phase = Phase.GARDEN_HOLD;
                }
                break;
            case GARDEN_HOLD:
                if (phaseTimer.seconds() >= GARDEN_HOLD_SECONDS) {
                    turret.setPosition(POSE_3_TURRET_POSITION);
                    shotTargetRPM = POSE_3_TARGET_RPM;
                    outtake.startFlywheel(shotTargetRPM);
                    follower.followPath(crossing, CROSSING_POWER, true);
                    phase = Phase.CROSSING;
                }
                break;
            case CROSSING:
                if (!follower.isBusy()) {
                    follower.holdPoint(end, false);
                    phaseTimer.reset();
                    settleTimer.reset();
                    phase = Phase.SETTLING_AT_POSE_3;
                }
                break;
            case SETTLING_AT_POSE_3:
                if (!atPose3()) {
                    settleTimer.reset();
                }
                boolean shotTimedOut = phaseTimer.seconds() >= SECOND_SHOT_TIMEOUT_SECONDS;
                if (settleTimer.seconds() >= SETTLE_SECONDS
                        && (outtake.getOuttakeRPM() >= 0.95 * shotTargetRPM || shotTimedOut)) {
                    beginFeed(Phase.POSE_3_FEED);
                } else if (shotTimedOut) {
                    finish(Phase.POSE_3_NOT_SETTLED);
                }
                break;
            case POSE_3_FEED:
                if (phaseTimer.seconds() >= FEED_SECONDS) {
                    stopMechanisms();
                    phaseTimer.reset();
                    follower.followPath(wallApproach, WALL_APPROACH_POWER, false);
                    phase = Phase.WALL_APPROACH;
                }
                break;
            case WALL_APPROACH:
                if (!follower.isBusy()) {
                    finish(Phase.FINISHED);
                } else if (phaseTimer.seconds() >= WALL_APPROACH_TIMEOUT_SECONDS) {
                    finish(Phase.TIMED_OUT);
                }
                break;
            default:
                break;
        }
    }

    private void slowDownForPose3() {
        double remaining = distanceToPose3(follower.getPose());
        if (Double.isFinite(remaining)) {
            double fraction = Math.min(1.0, remaining / POSE_3_SLOWDOWN_INCHES);
            double cap = POSE_3_APPROACH_POWER + fraction * (CROSSING_POWER - POSE_3_APPROACH_POWER);
            follower.setMaxPowerScaling(Math.min(follower.getMaxPowerScaling(), cap));
        }
    }

    private double distanceToPose3(Pose current) {
        return Math.hypot(end.getX() - current.getX(), end.getY() - current.getY());
    }

    private boolean atPose3() {
        Pose current = follower.getPose();
        double distance = distanceToPose3(current);
        double delta = end.getHeading() - current.getHeading();
        double headingError = Math.toDegrees(Math.atan2(Math.sin(delta), Math.cos(delta)));
        telemetry.addData("Pose 3 error", "%.1f in / %+.1f deg", distance, headingError);
        return distance <= POSITION_TOLERANCE_INCHES
                && Math.abs(headingError) <= HEADING_TOLERANCE_DEGREES;
    }

    private void beginFeed(Phase feedPhase) {
        outtake.setStopper(true);
        intake.updateIntake2(true, 1.0);
        phaseTimer.reset();
        phase = feedPhase;
    }

    private void finish(Phase finalPhase) {
        stop();
        phase = finalPhase;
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

    @Override
    public void stop() {
        stopMechanisms();
        if (follower != null) {
            follower.breakFollowing();
        }
    }

    private enum Phase {
        READY, SPINUP, WAITING_FOR_PRELOAD_RPM, PRELOAD_FEED, SWEEPING, GARDEN_HOLD, CROSSING,
        SETTLING_AT_POSE_3, POSE_3_FEED, WALL_APPROACH, POSE_3_NOT_SETTLED, FINISHED, TIMED_OUT
    }
}
