package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

public class M3TurretAutoAim {

    private static final String TEST_LABEL = "Test 28 - M3 red hive / Pinpoint + 3D Limelight";

    // Red hive pivot in Pedro field inches, 323.75 mm left of field center.
    private static final double TARGET_X = 72.0 - 323.75 / 25.4;
    private static final double TARGET_Y = 72.0;

    private static final double TURRET_OFFSET_X = 2.0;
    private static final double TURRET_OFFSET_Y = 3.5;

    private static final int PWM_MIN = 500;
    private static final int PWM_MAX = 2500;
    private static final double DEGREES_PER_SERVO_TRAVEL = 355.0; // Estimated mounted travel.

    // Lower commands move right. Chassis forward is the servo angle reference.
    private static final double FORWARD_SERVO_POSITION = 0.210; // Current chassis-front preset.
    private static final double FRONT_LOCK_SERVO_POSITION = FORWARD_SERVO_POSITION;
    private static final double MIN_CHASSIS_ANGLE = -FORWARD_SERVO_POSITION * DEGREES_PER_SERVO_TRAVEL;
    private static final double MAX_CHASSIS_ANGLE = MIN_CHASSIS_ANGLE + DEGREES_PER_SERVO_TRAVEL;

    private static final double TRANSLATION_LEAD_SECONDS = 0.070;
    private static final double ROTATION_LEAD_SECONDS = 0.040;
    private static final double MAX_SAMPLE_GAP_SECONDS = 0.100;
    private static final double MAX_POSITION_LEAD_INCHES = 4.0;
    private static final double MAX_HEADING_LEAD_DEGREES = 8.0;

    private static final double TRIM_DEGREES_PER_SECOND = 44.0;
    private static final double TRIM_STICK_DEADBAND = 0.35;
    private static final double MAX_TRIM_DEGREES = 45.0;

    private static final int RED_PIPELINE = 1;
    private static final double CAMERA_PITCH_DEG = 25.0;
    // Lens position relative to the turret pivot, height measured from the field.
    private static final double CAMERA_HEIGHT_M = 0.254;
    private static final double CAMERA_FORWARD_M = 0.0;
    private static final double CAMERA_LEFT_M = 0.0;
    private static final double CAMERA_YAW_LEFT_DEG = 0.0;
    private static final double MAX_VISION_DEG = 15.0;
    // X offsets from the red hive pivot, ordered by tag ID 30 through 37.
    private static final double[] TAG_X_MM = {165, 70, -70, -165, -165, -70, 70, 165};
    private final Limelight3A limelight;
    private boolean cameraRunning;
    private double lastFrame = Double.NaN;
    private long lastSeenNs;
    private long ignoreUntilNs;
    private double visionDegrees;
    private int lastTag;

    private boolean enabled = true;
    private double aimTrimDegrees;
    private double previousLimitedAngle;
    private boolean wrapping;

    private final GoBildaPinpointDriver pinpoint;
    private final ServoImplEx turretServo;
    private final ServoImplEx secondTurretServo;

    private double lastServoPosition = -1.0;
    private GoBildaPinpointDriver.DeviceStatus lastPinpointInterruption;

    private long previousPoseTimeNs;
    private double previousRobotX;
    private double previousRobotY;
    private double previousRobotHeading;

    public M3TurretAutoAim(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        turretServo = hardwareMap.get(ServoImplEx.class, "turretAim");
        secondTurretServo = hardwareMap.get(ServoImplEx.class, "turretAim2");
        if (secondTurretServo == turretServo) {
            throw new IllegalArgumentException("Each turret Axon needs a separate servo port");
        }
        PwmControl.PwmRange range = new PwmControl.PwmRange(PWM_MIN, PWM_MAX);
        turretServo.setPwmRange(range);
        secondTurretServo.setPwmRange(range);

        // Same forward pod Y and strafe pod X as Pedro Pathing.
        pinpoint.setOffsets(-4.75, 2.5, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        // Autonomous has already established the field pose. Keep it through INIT and PLAY.
    }

    public void start() {
        if (limelight != null) {
            limelight.pipelineSwitch(RED_PIPELINE);
            limelight.start();
            cameraRunning = true;
        }
        previousPoseTimeNs = 0;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public void setEnabled(boolean enabled) {
        if (this.enabled == enabled) {
            return;
        }
        if (!enabled) {
            lockToChassisAngle(0.0);
            return;
        }
        this.enabled = true;
        ignoreUntilNs = System.nanoTime() + 900_000_000L;
        previousPoseTimeNs = 0;
        previousLimitedAngle = (lastServoPosition - FORWARD_SERVO_POSITION) * DEGREES_PER_SERVO_TRAVEL;
        wrapping = false;
    }

    // Positive chassis angles point left.
    public void lockToChassisAngle(double angleDegrees) {
        enabled = false;
        visionDegrees = 0;
        lastSeenNs = 0;
        previousPoseTimeNs = 0;
        wrapping = false;
        previousLimitedAngle = Range.clip(angleDegrees, MIN_CHASSIS_ANGLE, MAX_CHASSIS_ANGLE);
        double position = FRONT_LOCK_SERVO_POSITION + previousLimitedAngle / DEGREES_PER_SERVO_TRAVEL;
        sendServo(Range.clip(position, 0.0, 1.0));
    }

    public void adjustAimTrim(double stickX, double elapsedSeconds) {
        if (enabled && Math.abs(stickX) > TRIM_STICK_DEADBAND) {
            // Positive stick X moves right, a negative chassis angle.
            aimTrimDegrees = Range.clip(
                    aimTrimDegrees - stickX * TRIM_DEGREES_PER_SECOND * elapsedSeconds,
                    -MAX_TRIM_DEGREES,
                    MAX_TRIM_DEGREES
            );
        }
    }

    public void update(Telemetry telemetry) {
        telemetry.addLine(TEST_LABEL);
        telemetry.addData("Turret Auto Aim", enabled ? "ON" : "LOCKED");
        if (!enabled) {
            telemetry.addData("Turret Lock Angle (left positive)", "%+.1f deg", previousLimitedAngle);
            telemetry.addData("Turret Servo Command", "%.3f", lastServoPosition);
        }

        telemetry.addData("Turret Trim (right positive)", "%+.1f deg", -aimTrimDegrees);

        if (!enabled) {
            return;
        }

        telemetry.addData("Red hive X / Y", "%.2f / %.2f", TARGET_X, TARGET_Y);

        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        telemetry.addData("Pinpoint Status", status);

        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            lastPinpointInterruption = status;
            previousPoseTimeNs = 0;
            telemetry.addData("Last Pinpoint Interruption", lastPinpointInterruption);
            telemetry.addLine("AIM HOLDING LAST COMMAND");
            telemetry.addData("Servo Position", "%.3f", lastServoPosition);
            return;
        }

        if (lastPinpointInterruption != null) {
            telemetry.addData("Last Pinpoint Interruption", lastPinpointInterruption);
        }

        Pose2D pose = pinpoint.getPosition();
        double robotX = pose.getX(DistanceUnit.INCH);
        double robotY = pose.getY(DistanceUnit.INCH);
        double robotHeading = pose.getHeading(AngleUnit.DEGREES);

        long nowNs = System.nanoTime();
        double aimX = robotX;
        double aimY = robotY;
        double aimHeading = robotHeading;

        if (previousPoseTimeNs != 0) {
            double dt = (nowNs - previousPoseTimeNs) * 1e-9;

            if (dt > 0.0 && dt <= MAX_SAMPLE_GAP_SECONDS) {
                double translationScale = TRANSLATION_LEAD_SECONDS / dt;
                double rotationScale = ROTATION_LEAD_SECONDS / dt;
                double headingChange = AngleUnit.normalizeDegrees(
                        robotHeading - previousRobotHeading
                );

                aimX += Range.clip(
                        (robotX - previousRobotX) * translationScale,
                        -MAX_POSITION_LEAD_INCHES,
                        MAX_POSITION_LEAD_INCHES
                );
                aimY += Range.clip(
                        (robotY - previousRobotY) * translationScale,
                        -MAX_POSITION_LEAD_INCHES,
                        MAX_POSITION_LEAD_INCHES
                );
                aimHeading += Range.clip(
                        headingChange * rotationScale,
                        -MAX_HEADING_LEAD_DEGREES,
                        MAX_HEADING_LEAD_DEGREES
                );
            }
        }

        double commandSeconds = previousPoseTimeNs == 0 ? 0.02
                : Math.min((nowNs - previousPoseTimeNs) * 1e-9, 0.05);
        previousPoseTimeNs = nowNs;
        previousRobotX = robotX;
        previousRobotY = robotY;
        previousRobotHeading = robotHeading;

        updateVision(robotX, robotY, robotHeading, nowNs, commandSeconds, telemetry);
        double requestedAngle = calculateChassisAimAngle(aimX, aimY, aimHeading);
        double requestedPosition = limitedAngleToServoPosition(requestedAngle);

        boolean withinChassisLimits = requestedAngle >= MIN_CHASSIS_ANGLE
                && requestedAngle <= MAX_CHASSIS_ANGLE;
        boolean withinServoLimits = requestedPosition >= 0.0
                && requestedPosition <= 1.0;

        boolean targetReachable = withinChassisLimits && withinServoLimits;
        double servoPosition = Range.clip(requestedPosition, 0.0, 1.0);
        if (lastServoPosition >= 0.0) {
            double error = servoPosition - lastServoPosition;
            // Ramp large endpoint changes. Keep following the live target during recovery.
            if (Math.abs(error) > 0.5) {
                wrapping = true;
            }
            if (wrapping) {
                double maxStep = 2.5 * commandSeconds;
                servoPosition = lastServoPosition + Range.clip(error, -maxStep, maxStep);
                wrapping = Math.abs(error) > maxStep;
            }
        }
        if (wrapping || !targetReachable || Math.abs(servoPosition - lastServoPosition) > 0.06) {
            ignoreUntilNs = nowNs + 850_000_000L;
        }
        sendServo(servoPosition);

        telemetry.addData("Aim State", wrapping ? (targetReachable ? "REACQUIRING" : "WRAPPING")
                : (targetReachable ? "TRACKING" : "AT LIMIT"));
        telemetry.addData("Pinpoint X / Y", "%.2f / %.2f", robotX, robotY);
        telemetry.addData("Robot Heading", "%.1f", robotHeading);
        telemetry.addData(
                "Goal Field Bearing",
                "%.1f deg",
                calculateFieldBearing(robotX, robotY, robotHeading)
        );
        telemetry.addData("Requested Chassis Aim", "%.1f deg", requestedAngle);
        telemetry.addData("Limited Chassis Aim", "%.1f deg", previousLimitedAngle);
        telemetry.addData("Servo Position", "%.3f", lastServoPosition);
        telemetry.addData("Target Reachable", withinChassisLimits && withinServoLimits);

        if (!withinChassisLimits) {
            telemetry.addLine("CHASSIS ANGLE LIMIT");
        }
        if (!withinServoLimits) {
            telemetry.addLine("SERVO COMMAND LIMIT");
        }
    }

    private void updateVision(double x, double y, double heading, long now, double dt, Telemetry telemetry) {
        if (!cameraRunning) {
            telemetry.addData("Limelight", limelight == null ? "Missing - Pinpoint only" : "Starts on PLAY");
            return;
        }
        LLResult frame = limelight.getLatestResult();
        if (frame != null && frame.isValid() && frame.getPipelineIndex() == RED_PIPELINE
                && frame.getStaleness() <= 150 && frame.getTimestamp() != lastFrame) {
            lastFrame = frame.getTimestamp();
            if (!wrapping && now >= ignoreUntilNs && lastServoPosition >= 0) {
                correctFromTags(frame, x, y, heading, now);
            }
        }
        double age = (now - lastSeenNs) * 1e-9;
        if (lastSeenNs == 0 || age > 0.5) {
            visionDegrees += Range.clip(-visionDegrees, -6 * dt, 6 * dt);
        }
        telemetry.addData("Limelight P1", lastSeenNs != 0 && age < 0.2
                ? "Red tag " + lastTag : "Pinpoint / waiting for red tags");
        telemetry.addData("Vision correction", "%+.2f deg", visionDegrees);
    }

    private void correctFromTags(LLResult frame, double x, double y, double heading, long now) {
        double goalBearing = calculateFieldBearing(x, y, heading);
        double sum = 0;
        int count = 0;
        for (LLResultTypes.FiducialResult tag : frame.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < 30 || id > 37 || tag.getTargetArea() <= 0) continue;

            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.METER);
            if (!(p.z > 0.05 && p.z < 6.0)) continue;

            // Limelight axes are right, down, forward. Level the measured vector.
            double pitch = Math.toRadians(CAMERA_PITCH_DEG);
            double yaw = Math.toRadians(CAMERA_YAW_LEFT_DEG);
            double levelForward = p.z * Math.cos(pitch) + p.y * Math.sin(pitch);
            double height = CAMERA_HEIGHT_M + p.z * Math.sin(pitch) - p.y * Math.cos(pitch);
            double forward = CAMERA_FORWARD_M + levelForward * Math.cos(yaw) + p.x * Math.sin(yaw);
            double left = CAMERA_LEFT_M + levelForward * Math.sin(yaw) - p.x * Math.cos(yaw);
            if (forward <= 0.05) continue;
            double measuredLeft = Math.toDegrees(Math.atan2(left, forward));

            // The hive tips around X. Its tag center is 362.6 mm along the arm
            // and 56 mm below it. Infer the horizontal offset from measured height.
            double dz = height - 1.1165;
            if (Math.abs(dz) > 0.32) continue;
            double along = Math.sqrt(0.3626 * 0.3626 + 0.056 * 0.056 - dz * dz);
            double tagX = TARGET_X + TAG_X_MM[id - 30] / 25.4;
            double tagY = TARGET_Y + (id < 34 ? along : -along) / 0.0254;
            double tagBearing = bearingTo(x, y, heading, tagX, tagY);
            double tagOffset = AngleUnit.normalizeDegrees(tagBearing - goalBearing);
            // The camera rotates with the turret. Preserve the driver's intentional trim.
            double residual = measuredLeft - tagOffset + aimTrimDegrees;
            if (!Double.isFinite(residual) || Math.abs(residual) > 22) continue;
            sum += residual;
            count++;
            lastTag = id;
        }
        if (count == 0) return;
        double error = sum / count;
        double seconds = lastSeenNs == 0 ? 0.02 : Math.min(0.05, (now - lastSeenNs) * 1e-9);
        lastSeenNs = now;
        if (Math.abs(error) < 0.35) return;
        double step = Range.clip(error * 4, -24, 24) * seconds;
        visionDegrees = Range.clip(visionDegrees + step, -MAX_VISION_DEG, MAX_VISION_DEG);
    }

    public void stop() {
        if (cameraRunning) {
            limelight.stop();
            cameraRunning = false;
        }
        previousPoseTimeNs = 0;
    }

    private double calculateChassisAimAngle(double x, double y, double heading) {
        // Convert the live field bearing into a chassis-relative angle.
        double fieldBearing = calculateFieldBearing(x, y, heading);
        double chassisAngle = fieldBearing - heading + aimTrimDegrees + visionDegrees;

        // Select the equivalent angle inside the servo's mechanical sweep.
        double sweepCenter = (MIN_CHASSIS_ANGLE + MAX_CHASSIS_ANGLE) / 2.0;
        return sweepCenter + AngleUnit.normalizeDegrees(chassisAngle - sweepCenter);
    }

    private double limitedAngleToServoPosition(double requestedAngle) {
        double limitedAngle = Range.clip(
                requestedAngle,
                MIN_CHASSIS_ANGLE,
                MAX_CHASSIS_ANGLE
        );

        // Inside the physical gap, keep the previously selected side until a bearing is reachable.
        if (requestedAngle < MIN_CHASSIS_ANGLE || requestedAngle > MAX_CHASSIS_ANGLE) {
            limitedAngle = previousLimitedAngle < (MIN_CHASSIS_ANGLE + MAX_CHASSIS_ANGLE) / 2.0
                    ? MIN_CHASSIS_ANGLE : MAX_CHASSIS_ANGLE;
        }

        previousLimitedAngle = limitedAngle;
        return Range.clip(FORWARD_SERVO_POSITION + limitedAngle / DEGREES_PER_SERVO_TRAVEL, 0.0, 1.0);
    }

    private double calculateFieldBearing(double x, double y, double heading) {
        return bearingTo(x, y, heading, TARGET_X, TARGET_Y);
    }

    private double bearingTo(double x, double y, double heading, double targetX, double targetY) {
        double headingRad = Math.toRadians(heading);
        double cosHeading = Math.cos(headingRad);
        double sinHeading = Math.sin(headingRad);

        double pivotX = x + TURRET_OFFSET_X * cosHeading
                - TURRET_OFFSET_Y * sinHeading;
        double pivotY = y + TURRET_OFFSET_X * sinHeading
                + TURRET_OFFSET_Y * cosHeading;

        return Math.toDegrees(Math.atan2(targetY - pivotY, targetX - pivotX));
    }

    private void sendServo(double position) {
        if (Math.abs(position - lastServoPosition) >= 0.0003) {
            // Both pinions drive the same gear with matching shaft orientation.
            turretServo.setPosition(position);
            secondTurretServo.setPosition(position);
            if (lastServoPosition < 0.0) {
                turretServo.setPwmEnable();
                secondTurretServo.setPwmEnable();
            }
            lastServoPosition = position;
        }
    }
}
