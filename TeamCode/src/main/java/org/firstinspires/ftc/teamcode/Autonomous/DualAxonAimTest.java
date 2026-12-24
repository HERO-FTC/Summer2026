package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.components.PinpointPose;

@TeleOp(name = "Dual Axon Aim Test", group = "Vision")
public class DualAxonAimTest extends LinearOpMode {

    private static final boolean CALIBRATED = false;
    private static final String SECOND_SERVO = "turreetLeft";
    private static final double FIRST_ZERO = 0.320, SECOND_ZERO = 0.320;
    private static final double FIRST_PER_DEG = 1.0 / 355, SECOND_PER_DEG = -1.0 / 355;
    private static final double MAX_ANGLE = 95;
    private static final double START_X = 72, START_Y = 72, START_HEADING = 0;
    private static final double GOAL_X = 110, GOAL_Y = 110;
    private static final int TARGET_TAG = -1; // Set to the actual goal AprilTag ID.
    private static final int PIPELINE = 0;

    @Override public void runOpMode() {
        PinpointPose pose = new PinpointPose(hardwareMap);
        Limelight3A camera = hardwareMap.get(Limelight3A.class, "limelight");
        Servo first = hardwareMap.tryGet(Servo.class, "turretRight");
        Servo second = hardwareMap.tryGet(Servo.class, SECOND_SERVO);
        boolean enabled = CALIBRATED && first != null && second != null && TARGET_TAG >= 0;
        camera.pipelineSwitch(PIPELINE);
        camera.start();
        try {
            boolean ready = pose.calibrate(3000);
            telemetry.addData("Pinpoint ready", ready);
            telemetry.addData("Mode", enabled ? "Hold A to aim" : "Telemetry only - calibrate both servos");
            telemetry.update();
            waitForStart();
            if (isStopRequested() || !ready) return;
            pose.reset(START_X, START_Y, START_HEADING);
            double command = 0, trim = 0;
            long lastFrame = -1, alignedSince = 0, previous = System.nanoTime();
            boolean aligned = false;
            while (opModeIsActive()) {
                long now = System.nanoTime();
                double dt = Math.min(.05, (now - previous) / 1e9);
                previous = now;
                boolean poseValid = pose.update();
                double h = Math.toRadians(pose.getHeadingDeg());
                double x = pose.getX() + 2*Math.cos(h) - 3.5*Math.sin(h);
                double y = pose.getY() + 2*Math.sin(h) + 3.5*Math.cos(h);
                double predicted = wrap(Math.toDegrees(Math.atan2(GOAL_Y-y, GOAL_X-x))-pose.getHeadingDeg());
                LLResult result = camera.getLatestResult();
                double tx = Double.NaN;
                if (result != null && result.isValid() && result.getStaleness() < 150) {
                    for (com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                        if (tag.getFiducialId() == TARGET_TAG) { tx = tag.getTargetXDegrees(); break; }
                    }
                }
                boolean reachable = Math.abs(predicted) <= MAX_ANGLE;
                boolean active = enabled && gamepad1.a && poseValid && reachable;
                // Commanded angle is an estimate. Limelight verifies the physical aim.
                boolean agrees = Double.isFinite(tx) && Math.abs(wrap(command-tx-predicted)) <= 8;
                if (active) {
                    if (agrees && result.getControlHubTimeStampNanos() != lastFrame) {
                        trim = clip(trim - .12*tx, -6, 6);
                        lastFrame = result.getControlHubTimeStampNanos();
                    } else if (!agrees) trim *= Math.pow(.95, dt/.02);
                    double wanted = clip(predicted+trim, -MAX_ANGLE, MAX_ANGLE);
                    command += clip(wanted-command,-45*dt,45*dt);
                    double a=FIRST_ZERO+command*FIRST_PER_DEG;
                    double b=SECOND_ZERO+command*SECOND_PER_DEG;
                    if (a>=0 && a<=1 && b>=0 && b<=1) {
                        first.setPosition(a);
                        second.setPosition(b);
                    } else active=false;
                } else {
                    trim=0;
                }
                boolean good = active && agrees && Math.abs(tx)<=1 && Math.abs(wrap(predicted+trim-command))<=1;
                if (!good) alignedSince=0;
                else if (alignedSince==0) alignedSince=now;
                boolean next = good && now-alignedSince>=200_000_000L;
                if (next && !aligned) gamepad1.rumbleBlips(2);
                if (!next && aligned) gamepad1.rumble(350);
                aligned=next;
                telemetry.addData("Pinpoint angle", "%.2f", predicted);
                telemetry.addData("Limelight tx", "%.2f", tx);
                telemetry.addData("Commanded angle", "%.2f", command);
                telemetry.addData("Alignment", aligned ? "ALIGNED" : "WAITING");
                telemetry.addData("Motion enabled", active);
                telemetry.update();
                sleep(20);
            }
        } finally {
            camera.stop();
            gamepad1.stopRumble();
        }
    }
    private static double wrap(double a) { return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(a)),Math.cos(Math.toRadians(a)))); }
    private static double clip(double a,double lo,double hi) { return Math.max(lo,Math.min(hi,a)); }
}


