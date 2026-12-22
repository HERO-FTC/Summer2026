package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.components.DriveSystemV2;
import org.firstinspires.ftc.teamcode.config.RoboInit;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvWebcam;

public abstract class BallApproachAuto extends LinearOpMode {
    private static final double STOP_DISTANCE_CM = 30.0;
    private static final double TURN_KP = 0.025;
    private static final double MAX_TURN = 0.35;
    private static final double MAX_FORWARD = 0.35;
    private static final double CENTERING_DEGREES = 6.0;
    private static final double SEARCH_DELAY_SECONDS = 0.4;
    private static final double SEARCH_LIMIT_SECONDS = 3.0;
    private static final double AUTO_LIMIT_SECONDS = 15.0;

    private volatile boolean cameraReady;
    private volatile boolean closingCamera;
    private volatile Integer cameraError;

    protected abstract BallVisionPipeline.Color targetColor();

    @Override
    public final void runOpMode() {
        RoboInit robot = new RoboInit(hardwareMap);
        robot.flowerBar.setPosition(RoboInit.FLOWER_BAR_AUTO_INIT_POSITION);
        DriveSystemV2 drive = new DriveSystemV2(robot);
        robot.backRight.setDirection(DcMotor.Direction.FORWARD);
        robot.frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        drive.stop();

        BallVisionPipeline pipeline = new BallVisionPipeline(targetColor());
        int monitor = hardwareMap.appContext.getResources().getIdentifier(
                "cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        WebcamName camera = hardwareMap.get(WebcamName.class, "Webcam 1");
        OpenCvWebcam webcam = OpenCvCameraFactory.getInstance().createWebcam(camera, monitor);

        try {
            webcam.setPipeline(pipeline);
            webcam.setMillisecondsPermissionTimeout(5000);
            webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
                @Override
                public void onOpened() {
                    if (closingCamera) return;
                    webcam.startStreaming(640, 480, OpenCvCameraRotation.UPRIGHT,
                            OpenCvWebcam.StreamFormat.MJPEG);
                    cameraReady = true;
                }

                @Override
                public void onError(int errorCode) {
                    cameraError = errorCode;
                }
            });

            telemetry.addData("Target color", targetColor());
            telemetry.addLine("Press Start to approach a ball.");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;

            ElapsedTime autoTimer = new ElapsedTime();
            ElapsedTime lostTimer = new ElapsedTime();
            long lastConfirmedFrame = 0;
            int closeFrames = 0;

            while (opModeIsActive() && autoTimer.seconds() < AUTO_LIMIT_SECONDS) {
                BallVisionPipeline.Detection detection = pipeline.getLatest();
                if (cameraError != null) {
                    telemetry.addData("Camera error", cameraError);
                    telemetry.update();
                    break;
                }

                if (!cameraReady || !detection.isFresh(System.nanoTime())) {
                    drive.stop();
                    lostTimer.reset();
                    closeFrames = 0;
                    telemetry.addLine("Waiting for a fresh camera frame.");
                } else if (detection.color == null) {
                    closeFrames = 0;
                    if (lostTimer.seconds() >= SEARCH_LIMIT_SECONDS) {
                        telemetry.addLine("Ball search ended.");
                        telemetry.update();
                        break;
                    }
                    double turn = lostTimer.seconds() >= SEARCH_DELAY_SECONDS ? 0.20 : 0.0;
                    drive.drive(0.0, 0.0, turn);
                    telemetry.addLine("Searching for ball.");
                } else {
                    lostTimer.reset();
                    double angle = detection.angleDegrees;
                    double distance = detection.distanceCm;
                    telemetry.addData("Ball", detection.color);
                    telemetry.addData("Angle", "%.1f deg", angle);
                    telemetry.addData("Distance (estimate)", "%.1f cm", distance);

                    boolean centered = Math.abs(angle) <= CENTERING_DEGREES;
                    if (centered && distance <= STOP_DISTANCE_CM) {
                        drive.stop();
                        if (lastConfirmedFrame != detection.timestampNanos) {
                            lastConfirmedFrame = detection.timestampNanos;
                            closeFrames++;
                        }
                        if (closeFrames >= 3) {
                            telemetry.addLine("Ball reached.");
                            telemetry.update();
                            break;
                        }
                    } else {
                        closeFrames = 0;
                        double turn = centered ? 0.0 : Range.clip(angle * TURN_KP, -MAX_TURN, MAX_TURN);
                        double forward = centered
                                ? Range.clip((distance - STOP_DISTANCE_CM) * 0.012, 0.12, MAX_FORWARD)
                                : 0.0;
                        drive.drive(forward, 0.0, turn);
                    }
                }
                telemetry.update();
                idle();
            }
        } finally {
            drive.stop();
            closingCamera = true;
            webcam.closeCameraDevice();
        }
    }
}