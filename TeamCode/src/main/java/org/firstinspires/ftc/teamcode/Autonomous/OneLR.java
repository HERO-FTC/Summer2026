package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.components.aprilTagCameraDetectT;
import org.firstinspires.ftc.teamcode.config.RoboInit;
import org.firstinspires.ftc.teamcode.pedroPathing.BioBuzzConstants;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

@Autonomous(name = "1LR", group = "Pedro Pathing")
public class OneLR extends OpMode {
    private static final double AUTO_LIMIT_SECONDS = 30.0;
    private static final double TAG_DELAY_SECONDS = 1.5;
    private static final double SPINUP_TIMEOUT_SECONDS = 4.5;
    private static final double FEED_SECONDS = 1.0;
    private static final double DRIVE_POWER = 0.90;
    private static final double LOW_SIDE_TURRET_POSITION = 0.52;

    private final Pose startPose = new Pose(63.14303439448777, 134.99228742922095,
            Math.toRadians(270));
    private final Pose parkPose = new Pose(16.11631534927326, 121.94006447268523,
            Math.toRadians(270));
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final aprilTagCameraDetectT tagCamera = new aprilTagCameraDetectT();

    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    private Follower follower;
    private PathChain route;
    private Phase phase = Phase.READY;
    private String scoringTag;

    @Override
    public void init() {
        RoboInit robot = new RoboInit(hardwareMap);
        intake = new IntakeSubsystemV2(robot, hardwareMap);
        outtake = new ShooterTurretSubsystemV2(robot);
        robot.turret.setPosition(LOW_SIDE_TURRET_POSITION);
        robot.flowerBar.setPosition(0.12);
        robot.outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setBrake(false);
        stopMechanisms();

        follower = BioBuzzConstants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);
        route = follower.pathBuilder()
                .addPath(new BezierCurve(startPose,
                        new Pose(64.5730721467371, 100.75195790492954), parkPose))
                .setConstantHeadingInterpolation(startPose.getHeading())
                .setTimeoutConstraint(850.0)
                .build();

        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
        if (webcam != null) {
            tagCamera.init(webcam);
        }
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("1LR camera streaming", tagCamera.isStreaming());
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        phaseTimer.reset();
        phase = Phase.WAITING_FOR_TAG;
    }

    @Override
    public void loop() {
        if (phase == Phase.FINISHED || phase == Phase.TIMED_OUT) {
            return;
        }

        if (autoTimer.seconds() >= AUTO_LIMIT_SECONDS) {
            finish(Phase.TIMED_OUT);
        } else {
            follower.update();
            advancePhase();
        }

        telemetry.addData("1LR", phase);
        telemetry.addData("Camera streaming", tagCamera.isStreaming());
        telemetry.addData("Scoring tag", scoringTag == null ? "Waiting" : scoringTag);
        telemetry.addData("Outtake RPM", "%.0f / %.0f",
                outtake.getOuttakeRPM(), outtake.getTargetRPM());
        telemetry.update();
    }

    private void advancePhase() {
        switch (phase) {
            case PARKING:
                if (!follower.isBusy()) {
                    finish(Phase.FINISHED);
                }
                break;
            case WAITING_FOR_TAG:
                scoringTag = tagCamera.isStreaming() ? findRedScoringTag() : null;
                if (scoringTag != null) {
                    phaseTimer.reset();
                    intake.run(1.0);
                    intake.updateIntake2(false, 1.0);
                    outtake.startFlywheel();
                    phase = Phase.SPINUP;
                } else if (phaseTimer.seconds() >= 4.0) {
                    beginParking();
                }
                break;
            case SPINUP:
                if (phaseTimer.seconds() >= TAG_DELAY_SECONDS
                        && (outtake.getOuttakeRPM() >= 0.95 * outtake.getTargetRPM()
                        || phaseTimer.seconds() >= SPINUP_TIMEOUT_SECONDS)) {
                    outtake.setStopper(true);
                    intake.updateIntake2(true, 1.0);
                    phaseTimer.reset();
                    phase = Phase.FEEDING;
                }
                break;
            case FEEDING:
                if (phaseTimer.seconds() >= FEED_SECONDS) {
                    beginParking();
                }
                break;
            default:
                break;
        }
    }

    private void beginParking() {
        stopMechanisms();
        follower.followPath(route, DRIVE_POWER, true);
        phase = Phase.PARKING;
    }

    private String findRedScoringTag() {
        List<AprilTagDetection> detections = tagCamera.getFreshDetections();
        if (detections == null) {
            return null;
        }

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata != null && cluster.metadata.name != null
                    && cluster.metadata.name.startsWith("R")
                    && cluster.ftcPose != null && Math.abs(cluster.ftcPose.roll) < 90) {
                return cluster.metadata.name;
            }
        }

        return null;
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
        tagCamera.close();
    }

    private enum Phase {
        READY, PARKING, WAITING_FOR_TAG, SPINUP, FEEDING, FINISHED, TIMED_OUT
    }
}
