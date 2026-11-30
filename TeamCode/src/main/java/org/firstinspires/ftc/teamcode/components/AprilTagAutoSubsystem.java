//package org.firstinspires.ftc.teamcode.components;
//
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.teamcode.config.RobotInit;
//
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
//import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
//import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
//
//import java.util.List;
//
//public class AprilTagAutoSubsystem {
//
//    // Hardware and subsystems
//    private final RobotInit robot;
//    private final intakeSubsystem intake;
//    private final ShooterTurretSubsystem shooter;
//
//    // Alliance
//    private final boolean isBlue;
//
//    // Timers
//    private final ElapsedTime driveTimer = new ElapsedTime();
//    private final ElapsedTime flywheelTimer = new ElapsedTime();
//    private final ElapsedTime feedTimer = new ElapsedTime();
//    private final ElapsedTime cooldownTimer = new ElapsedTime();
//
//    // Drive settings
//    private static final double DRIVE_POWER = 0.4;
//    private static final double DRIVE_TIME = 0.5;
//
//    // Flywheel delay
//    private static final double FLYWHEEL_DELAY = 4.0;
//
//    // Shooting settings
//    private static final double BALL_FEED_TIME = 0.4;
//    private static final double BALL_INTERVAL = 0.7;
//
//    // State variables
//    private boolean driveFinished = false;
//    private boolean shootingEnabled = false;
//    private boolean flywheelTimerStarted = false;
//    private boolean flywheelReady = false;
//    private boolean hasFed = false;
//    private boolean feeding = false;
//
//    // AprilTag vision
//    private AprilTagProcessor aprilTag;
//    private VisionPortal visionPortal;
//
//    public AprilTagAutoSubsystem(
//            HardwareMap hardwareMap,
//            intakeSubsystem intake,
//            ShooterTurretSubsystem shooter,
//            boolean isBlue,
//            RobotInit robot) {
//
//        this.intake = intake;
//        this.shooter = shooter;
//        this.isBlue = isBlue;
//        this.robot = robot;
//
//        aprilTag = new AprilTagProcessor.Builder()
//                .setTagLibrary(
//                        AprilTagGameDatabase.getCurrentGameTagLibrary()
//                )
//                .build();
//
//        visionPortal = new VisionPortal.Builder()
//                .setCamera(
//                        hardwareMap.get(WebcamName.class, "Webcam 1")
//                )
//                .addProcessor(aprilTag)
//                .build();
//    }
//
//    // Starts autonomous
//    public void startAuto() {
//
//        stopDrive();
//
//        shooter.startFlywheel();
//
//        intake.runOuterAndMiddle(1.0);
//        intake.runInner(0.0);
//
//        driveFinished = false;
//        shootingEnabled = false;
//
//        flywheelTimerStarted = false;
//        flywheelReady = false;
//
//        hasFed = false;
//        feeding = false;
//
//        driveTimer.reset();
//    }
//
//    // Main autonomous loop
//    public void update() {
//
//        // Keep outer and middle intake running
//        intake.runOuterAndMiddle(1.0);
//
//        // STEP 1: Drive forward using only the two back wheels
//        if (!driveFinished) {
//
//            if (driveTimer.seconds() < DRIVE_TIME) {
//
//                robot.backLeft.setPower(DRIVE_POWER);
//                robot.backRight.setPower(DRIVE_POWER);
//
//            } else {
//
//                stopDrive();
//                driveFinished = true;
//
//                // Start the flywheel delay
//                flywheelTimer.reset();
//                flywheelTimerStarted = true;
//            }
//
//            return;
//        }
//
//        // STEP 2: Wait 4 seconds for flywheel spin-up
//        if (!flywheelReady) {
//
//            if (flywheelTimerStarted &&
//                    flywheelTimer.seconds() >= FLYWHEEL_DELAY) {
//
//                flywheelReady = true;
//
//            } else {
//                return;
//            }
//        }
//
//        // STEP 3: Wait until shooting is enabled
//        if (!shootingEnabled) {
//            return;
//        }
//
//        // STEP 4: Check for the correct alliance AprilTag
//        boolean targetVisible = isCorrectAllianceTargetVisible();
//
//        // STEP 5: Feed while the target is visible
//        if (feeding) {
//
//            if (!targetVisible ||
//                    feedTimer.seconds() >= BALL_FEED_TIME) {
//
//                intake.runInner(0.0);
//                feeding = false;
//                cooldownTimer.reset();
//
//            } else {
//
//                intake.runInner(1.0);
//            }
//
//        } else if (targetVisible &&
//                (!hasFed || cooldownTimer.seconds() >= BALL_INTERVAL)) {
//
//            intake.runInner(1.0);
//
//            feeding = true;
//            hasFed = true;
//
//            feedTimer.reset();
//        }
//    }
//
//    // Detect the correct alliance AprilTag cluster
//    private boolean isCorrectAllianceTargetVisible() {
//
//        List<AprilTagDetection> detections = aprilTag.getDetections();
//
//        for (AprilTagDetection detection : detections) {
//
//            if (detection instanceof AprilTagClusterDetection) {
//
//                AprilTagClusterDetection cluster =
//                        (AprilTagClusterDetection) detection;
//
//                if (cluster.metadata != null &&
//                        cluster.metadata.name != null) {
//
//                    String name = cluster.metadata.name;
//
//                    boolean correctAlliance = isBlue
//                            ? name.startsWith("B")
//                            : name.startsWith("R");
//
//                    if (correctAlliance) {
//                        return true;
//                    }
//                }
//            }
//        }
//
//        return false;
//    }
//
//    // Stop all drivetrain motors
//    private void stopDrive() {
//
//        robot.frontLeft.setPower(0);
//        robot.frontRight.setPower(0);
//        robot.backLeft.setPower(0);
//        robot.backRight.setPower(0);
//    }
//
//    public boolean isDriveFinished() {
//        return driveFinished;
//    }
//
//    public void setShootingEnabled(boolean enabled) {
//        shootingEnabled = enabled;
//    }
//
//    // Stop autonomous
//    public void stop() {
//
//        stopDrive();
//
//        intake.stop();
//        shooter.stop();
//
//        feeding = false;
//        shootingEnabled = false;
//
//        if (visionPortal != null) {
//            visionPortal.close();
//        }
//    }
//}
package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotInit;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;

import java.util.List;
import java.util.Set;
import java.util.HashSet;
import java.util.Locale;

public class AprilTagAutoSubsystem {

    private final boolean isBlue;

    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;

    public static final String BLUE_SCORING = "BLUE SCORING";
    public static final String BLUE_AUDIENCE = "BLUE AUDIENCE";
    public static final String RED_SCORING = "RED SCORING";
    public static final String RED_AUDIENCE = "RED AUDIENCE";

    private static final double FRAME_TIMEOUT_MS = 500.0;
    private static final double TELEMETRY_INTERVAL_MS = 250.0;

    private final ElapsedTime frameTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();

    private final Set<String> visibleClusters = new HashSet<>();

    private boolean receivedFrame = false;
    private boolean firstTelemetry = true;
    private boolean closed = false;

    private boolean driveFinished = false;
    private boolean shootingEnabled = false;

    private int totalFrames = 0;
    private int clusterCount = 0;

    public AprilTagAutoSubsystem(
            HardwareMap hardwareMap,
            intakeSubsystem intake,
            ShooterTurretSubsystem shooter,
            boolean isBlue,
            RobotInit robot) {

        this.isBlue = isBlue;

        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(
                        AprilTagGameDatabase.getCurrentGameTagLibrary()
                )
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(
                        hardwareMap.get(WebcamName.class, "Webcam 1")
                )
                .addProcessor(aprilTag)
                .build();
    }

    public boolean isCameraReady() {

        return !closed &&
                visionPortal.getCameraState()
                        == VisionPortal.CameraState.STREAMING;
    }

    public void startAuto() {

        totalFrames = 0;
        clusterCount = 0;

        receivedFrame = false;
        firstTelemetry = true;

        driveFinished = false;
        shootingEnabled = false;

        visibleClusters.clear();

        frameTimer.reset();
        telemetryTimer.reset();
    }

    public void update() {

        if (!isCameraReady()) {

            receivedFrame = false;
            visibleClusters.clear();
            clusterCount = 0;

            return;
        }

        List<AprilTagDetection> detections =
                aprilTag.getFreshDetections();

        if (detections == null) {
            return;
        }

        receivedFrame = true;
        totalFrames++;

        frameTimer.reset();

        visibleClusters.clear();
        clusterCount = 0;

        for (AprilTagDetection detection : detections) {

            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }

            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) detection;

            if (cluster.metadata == null ||
                    cluster.metadata.name == null) {
                continue;
            }

            String name = cluster.metadata.name
                    .trim()
                    .toUpperCase(Locale.ROOT);

            visibleClusters.add(name);
            clusterCount++;
        }
    }

    public boolean isDriveFinished() {
        return driveFinished;
    }

    public void setDriveFinished(boolean finished) {
        driveFinished = finished;
    }

    public void setShootingEnabled(boolean enabled) {
        shootingEnabled = enabled;
    }

    private boolean isVisionDataCurrent() {

        return isCameraReady()
                && receivedFrame
                && frameTimer.milliseconds() < FRAME_TIMEOUT_MS;
    }

    private String getVisibilityLabel(String clusterName) {

        if (!isCameraReady() || !receivedFrame) {
            return "UNKNOWN";
        }

        if (!isVisionDataCurrent()) {
            return "STALE DATA";
        }

        return visibleClusters.contains(clusterName)
                ? "VISIBLE"
                : "NOT VISIBLE";
    }

    private String getVisionStatus() {

        if (closed) {
            return "CLOSED";
        }

        if (!isCameraReady()) {
            return "CAMERA NOT READY";
        }

        if (!receivedFrame) {
            return "WAITING FOR FRAME";
        }

        if (!isVisionDataCurrent()) {
            return "STALE DATA";
        }

        return "ACTIVE";
    }

    public void addVisionTelemetry(Telemetry telemetry) {

        if (!firstTelemetry &&
                telemetryTimer.milliseconds()
                        < TELEMETRY_INTERVAL_MS) {
            return;
        }

        firstTelemetry = false;
        telemetryTimer.reset();

        telemetry.addData(
                "Alliance",
                isBlue ? "BLUE" : "RED"
        );

        telemetry.addData(
                "Drive Finished",
                driveFinished
        );

        telemetry.addData(
                "Shooting Requested",
                shootingEnabled
        );

        telemetry.addData(
                "Camera Ready",
                isCameraReady()
        );

        if (!closed) {

            telemetry.addData(
                    "Camera State",
                    visionPortal.getCameraState()
            );

            telemetry.addData(
                    "Camera FPS",
                    "%.1f",
                    visionPortal.getFps()
            );
        }

        telemetry.addData(
                "Vision Status",
                getVisionStatus()
        );

        telemetry.addData(
                "Total Fresh Observations",
                totalFrames
        );

        telemetry.addData(
                "Frame Age (ms)",
                receivedFrame
                        ? String.format(
                        Locale.ROOT,
                        "%.1f",
                        frameTimer.milliseconds()
                )
                        : "Unavailable"
        );

        telemetry.addData(
                "Visible Clusters",
                isVisionDataCurrent()
                        ? String.valueOf(clusterCount)
                        : "UNKNOWN"
        );

        telemetry.addData(
                "Detected Cluster Names",
                isVisionDataCurrent()
                        ? visibleClusters.toString()
                        : "UNKNOWN"
        );

        telemetry.addData(
                "Blue Scoring",
                getVisibilityLabel(BLUE_SCORING)
        );

        telemetry.addData(
                "Blue Audience",
                getVisibilityLabel(BLUE_AUDIENCE)
        );

        telemetry.addData(
                "Red Scoring",
                getVisibilityLabel(RED_SCORING)
        );

        telemetry.addData(
                "Red Audience",
                getVisibilityLabel(RED_AUDIENCE)
        );
    }

    public void stop() {

        shootingEnabled = false;
        driveFinished = false;

        if (!closed) {

            closed = true;
            visionPortal.close();
        }

        receivedFrame = false;
        visibleClusters.clear();
        clusterCount = 0;
    }
}