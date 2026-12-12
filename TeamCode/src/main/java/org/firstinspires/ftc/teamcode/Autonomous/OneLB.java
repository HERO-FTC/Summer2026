package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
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
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@Autonomous(name = "1LB", group = "Pedro Pathing")
public class OneLB extends OpMode {
    private static final double AUTO_LIMIT_SECONDS = 30.0;
    private static final double TAG_DELAY_SECONDS = 1.5;
    private static final double SPINUP_TIMEOUT_SECONDS = 4.5;
    private static final double FEED_SECONDS = 1.0;
    private static final double DRIVE_POWER = 0.90;
    private static final double SHOT_TARGET_RPM = 3000.98;

    private final Pose startPose = new Pose(80.85696560551223, 9.007712570779047,
            Math.toRadians(270));

    // Move toward field-right and upfield while holding the shooting heading.
    private final Pose postShotPose = new Pose(startPose.getX() + 15.0, startPose.getY() + 10.0,
            startPose.getHeading());
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime tagTimer = new ElapsedTime();
    private final aprilTagCameraDetectT tagCamera = new aprilTagCameraDetectT();

    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    private Follower follower;
    private PathChain postShotRoute;
    private Phase phase = Phase.READY;
    private String scoringTag;

    @Override
    public void init() {
        RoboInit robot = new RoboInit(hardwareMap);
        intake = new IntakeSubsystemV2(robot, hardwareMap);
        outtake = new ShooterTurretSubsystemV2(robot);
        outtake.flowerServoUp();
        robot.outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setBrake(false);
        stopMechanisms();

        follower = BioBuzzConstants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);
        postShotRoute = follower.pathBuilder()
                .addPath(new BezierLine(startPose, postShotPose))
                .setConstantHeadingInterpolation(startPose.getHeading())
                .setTimeoutConstraint(850.0)
                .build();

        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
        if (webcam != null) {
            tagCamera.init(webcam);
            tagCamera.enableDriverStationPreview();
        }
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("Webcam 1", tagCamera.isStreaming() ? "Menu > Camera Stream" : "Waiting for stream");
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        phaseTimer.reset();
        scoringTag = null;
        tagCamera.getFreshDetections();
        outtake.startFlywheel(SHOT_TARGET_RPM);
        phase = Phase.SPINUP;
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

        telemetry.addData("1LB", phase);
        telemetry.addData("Camera streaming", tagCamera.isStreaming());
        telemetry.addData("Scoring tag", scoringTag == null ? "Waiting" : scoringTag);
        telemetry.addData("Outtake RPM", "%.0f / %.0f",
                outtake.getOuttakeRPM(), SHOT_TARGET_RPM);
        telemetry.update();
    }

    private void advancePhase() {
        switch (phase) {
            case SPINUP:
                if (scoringTag == null) {
                    scoringTag = findAprilTag();
                    if (scoringTag == null) {
                        break;
                    }
                    tagTimer.reset();
                    intake.run(1.0);
                    intake.updateIntake2(false, 1.0);
                }
                if (tagTimer.seconds() >= TAG_DELAY_SECONDS
                        && (outtake.getOuttakeRPM() >= 0.95 * SHOT_TARGET_RPM
                        || phaseTimer.seconds() >= SPINUP_TIMEOUT_SECONDS)) {
                    outtake.setStopper(true);
                    intake.updateIntake2(true, 1.0);
                    phaseTimer.reset();
                    phase = Phase.FEEDING;
                }
                break;
            case FEEDING:
                if (phaseTimer.seconds() >= FEED_SECONDS) {
                    stopMechanisms();
                    follower.followPath(postShotRoute, DRIVE_POWER, true);
                    phase = Phase.MOVING_AFTER_SHOT;
                }
                break;
            case MOVING_AFTER_SHOT:
                if (!follower.isBusy()) {
                    finish(Phase.FINISHED);
                }
                break;
            default:
                break;
        }
    }

    private String findAprilTag() {
        List<AprilTagDetection> detections = tagCamera.getFreshDetections();
        if (detections == null || detections.isEmpty()) {
            return null;
        }

        AprilTagDetection detection = detections.get(0);
        if (detection instanceof AprilTagSingleDetection) {
            return "Tag " + ((AprilTagSingleDetection) detection).id;
        }
        if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata != null && cluster.metadata.name != null) {
                return cluster.metadata.name;
            }
        }
        return "AprilTag detected";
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
        READY, SPINUP, FEEDING, MOVING_AFTER_SHOT, FINISHED, TIMED_OUT
    }
}