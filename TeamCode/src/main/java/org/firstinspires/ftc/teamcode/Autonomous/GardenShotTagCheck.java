package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.components.aprilTagCameraDetectT;
import org.firstinspires.ftc.teamcode.config.robotHardwareT;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

final class GardenShotTagCheck {
    private static final double VISIBLE_SECONDS = 1.0;
    private static final double MAX_FRAME_GAP_SECONDS = 0.35;

    private final aprilTagCameraDetectT camera = new aprilTagCameraDetectT();
    private final ElapsedTime visibleTime = new ElapsedTime();
    private final ElapsedTime frameAge = new ElapsedTime();
    private final String clusterPrefix;
    private final int firstTagId;
    private boolean visible;
    private boolean cameraPresent;

    GardenShotTagCheck(HardwareMap hardwareMap, boolean blueAlliance) {
        clusterPrefix = blueAlliance ? "BLUE " : "RED ";
        firstTagId = blueAlliance ? 38 : 30;
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, robotHardwareT.WEBCAM_NAME);
        cameraPresent = webcam != null;
        if (cameraPresent) {
            camera.init(webcam);
        }
    }

    void begin() {
        visible = false;
        camera.getFreshDetections();
    }

    boolean readyToShoot() {
        if (!camera.isStreaming()) {
            visible = false;
            return false;
        }
        List<AprilTagDetection> detections = camera.getFreshDetections();
        if (detections != null) {
            boolean found = false;
            for (AprilTagDetection detection : detections) {
                if (matchesAlliance(detection)) {
                    found = true;
                    break;
                }
            }
            if (found && (!visible || frameAge.seconds() > MAX_FRAME_GAP_SECONDS)) {
                visibleTime.reset();
            }
            visible = found;
            frameAge.reset();
            return visible && visibleTime.seconds() >= VISIBLE_SECONDS;
        }
        if (frameAge.seconds() > MAX_FRAME_GAP_SECONDS) {
            visible = false;
        }
        return false;
    }

    private boolean matchesAlliance(AprilTagDetection detection) {
        if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            return cluster.metadata != null && cluster.metadata.name.startsWith(clusterPrefix);
        }
        if (detection instanceof AprilTagSingleDetection) {
            int id = ((AprilTagSingleDetection) detection).id;
            return id >= firstTagId && id < firstTagId + 8;
        }
        return false;
    }

    String status() {
        if (!cameraPresent) {
            return "Webcam 1 missing";
        }
        if (!camera.isStreaming()) {
            return "Camera not streaming";
        }
        return visible ? "Alliance tag visible" : "Looking for alliance tag";
    }

    void close() {
        camera.close();
    }
}
