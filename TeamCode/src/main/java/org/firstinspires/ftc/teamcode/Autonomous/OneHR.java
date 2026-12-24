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

@Autonomous(name = "1HR", group = "Pedro Pathing")
public class OneHR extends OpMode {
    private static final double AUTO_LIMIT_SECONDS = 30.0;
    private static final double TURRET_POSITION = 0.97;
    private static final double FEED_SECONDS = 1.0;
    private static final double GARDEN_HOLD_SECONDS = 1.0;
    private static final double DRIVE_POWER = 0.90;

    // OneHB route rotated 180 degrees around the center of the field for Red.
    private final Pose start = new Pose(23.33591273276672, 12.99228422578082, Math.toRadians(180.0));
    private final Pose gardenEnd = new Pose(12.847475182055, start.getY(), start.getHeading());
    private final Pose end = new Pose(11.125, 96.41302205, start.getHeading());

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private Follower follower;
    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    private PathChain sweep;
    private PathChain crossing;
    private Phase phase = Phase.READY;

    @Override
    public void init() {
        RoboInit robot = new RoboInit(hardwareMap);
        intake = new IntakeSubsystemV2(robot, hardwareMap);
        outtake = new ShooterTurretSubsystemV2(robot, RoboInit.AUTO_OUTTAKE_SPEED_PERCENT);
        robot.flowerBar.setPosition(RoboInit.FLOWER_BAR_AUTO_INIT_POSITION);
        robot.turret.setPosition(TURRET_POSITION);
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
                .addPath(new BezierCurve(gardenEnd, new Pose(39.0, 114.0), end))
                .setLinearHeadingInterpolation(gardenEnd.getHeading(), end.getHeading())
                .setTimeoutConstraint(850.0)
                .build();
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("1HR pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        phaseTimer.reset();
        outtake.startFlywheelWithBoost();
        phase = Phase.SPINUP;
    }

    @Override
    public void loop() {
        outtake.updateFlywheelSpinup();
        if (phase == Phase.FINISHED || phase == Phase.TIMED_OUT) {
            return;
        }

        if (autoTimer.seconds() >= AUTO_LIMIT_SECONDS) {
            finish(Phase.TIMED_OUT);
        } else {
            follower.update();
            advancePhase();
        }

        telemetry.addData("1HR", phase);
        telemetry.addData("Pose", follower.getPose());
        telemetry.addData("Outtake RPM", "%.0f / %.0f",
                outtake.getOuttakeRPM(), outtake.getTargetRPM());
        telemetry.update();
    }

    private void advancePhase() {
        switch (phase) {
            case SPINUP:
                if (phaseTimer.seconds() >= RoboInit.AUTO_INTAKE_START_SECONDS) {
                    intake.run(1.0);
                    intake.updateIntake2(false, 1.0);
                }
                if (phaseTimer.seconds() >= RoboInit.AUTO_OUTTAKE_SPINUP_SECONDS) {
                    outtake.setStopper(true);
                    intake.updateIntake2(true, 1.0);
                    phaseTimer.reset();
                    phase = Phase.PRELOAD_FEED;
                }
                break;
            case PRELOAD_FEED:
                if (phaseTimer.seconds() >= FEED_SECONDS) {
                    outtake.setStopper(false);
                    outtake.stopFlywheel();
                    intake.updateIntake2(false, 1.0);
                    follower.followPath(sweep, RoboInit.AUTO_GARDEN_PICKUP_POWER, true);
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
                    follower.followPath(crossing, DRIVE_POWER, true);
                    phase = Phase.CROSSING;
                }
                break;
            case CROSSING:
                if (!follower.isBusy()) {
                    finish(Phase.FINISHED);
                }
                break;
            default:
                break;
        }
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
        READY, SPINUP, PRELOAD_FEED, SWEEPING, GARDEN_HOLD, CROSSING, FINISHED, TIMED_OUT
    }
}
