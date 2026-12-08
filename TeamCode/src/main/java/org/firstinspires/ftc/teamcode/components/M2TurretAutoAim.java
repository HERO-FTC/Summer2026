package org.firstinspires.ftc.teamcode.components;

import android.content.SharedPreferences;
import android.content.Context;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class M2TurretAutoAim {

    private static final String TEST_LABEL = "Test 26 - 360 Clockwise Aim (Pos 1.0 Forward)";

    private static final double TARGET_X = 50.75;
    private static final double TARGET_Y = 70.75;

    private static final double START_X = 0.0;
    private static final double START_Y = 0.0;
    private static final double START_HEADING = 0.0;

    private static final double TURRET_OFFSET_X = 2.0;
    private static final double TURRET_OFFSET_Y = 3.5;

    private static final int PWM_MIN = 500;
    private static final int PWM_MAX = 2500;


    private static final double DEGREES_PER_SERVO_TRAVEL = 360.0;


    private static final double FORWARD_SERVO_POSITION = 1.0;
    private static final double MIN_CHASSIS_ANGLE = 0.0;
    private static final double MAX_CHASSIS_ANGLE = 360.0;

    private static final double START_SERVO_POSITION = 1.0;
    private static final String STARTUP_PREF_KEY = "fixedFieldGoalStartupV1";

    private static final double TRANSLATION_LEAD_SECONDS = 0.120;
    private static final double ROTATION_LEAD_SECONDS = 0.040;
    private static final double MAX_SAMPLE_GAP_SECONDS = 0.100;
    private static final double MAX_TRANSLATION_LEAD_DEGREES = 8.0;
    private static final double WRAP_SERVO_UNITS_PER_SECOND = 3.5;
    private static final double MAX_HEADING_LEAD_DEGREES = 8.0;

    private static final double TRIM_DEGREES_PER_SECOND = 44.0;
    private static final double TRIM_STICK_DEADBAND = 0.35;
    private static final double MAX_TRIM_DEGREES = 45.0;

    private final SharedPreferences settings;
    private double startupPosition;
    private boolean startupAdjusted;

    private boolean enabled = true;
    private double aimTrimDegrees;
    private double previousLimitedAngle;
    private double previousRequestedPosition = Double.NaN;
    private boolean wrapping;

    private final GoBildaPinpointDriver pinpoint;
    private final ServoImplEx turretServo;

    private double lastServoPosition = -1.0;
    private GoBildaPinpointDriver.DeviceStatus lastPinpointInterruption;

    private long previousPoseTimeNs;
    private double previousRobotHeading;

    public M2TurretAutoAim(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        turretServo = hardwareMap.get(ServoImplEx.class, "turretAim");

        turretServo.setPwmRange(new PwmControl.PwmRange(PWM_MIN, PWM_MAX));

        pinpoint.setOffsets(-4.75, 2.5, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        pinpoint.resetPosAndIMU();

        settings =
hardwareMap.appContext.getSharedPreferences("m2_pinpoint_mount",
Context.MODE_PRIVATE);
        startupPosition =
Range.clip(settings.getFloat(STARTUP_PREF_KEY, (float)
START_SERVO_POSITION), 0.0, 1.0);
        sendServo(startupPosition);
    }

    public void start() {
        if (startupAdjusted) {
            settings.edit().putFloat(STARTUP_PREF_KEY, (float)
startupPosition).apply();
        }
        lastPinpointInterruption = null;
        resetPosition(START_X, START_Y);
    }

    public boolean isEnabled() {
        return enabled;
    }

    public void setEnabled(boolean enabled) {
        if (this.enabled == enabled) {
            return;
        }

        this.enabled = enabled;
        previousPoseTimeNs = 0;
        previousLimitedAngle = 0.0;
        previousRequestedPosition = Double.NaN;
        wrapping = false;

        if (!enabled) {
            turretServo.setPwmDisable();
            lastServoPosition = -1.0;
        }
    }

    public void adjustAimTrim(double stickX, double elapsedSeconds) {
        if (enabled && Math.abs(stickX) > TRIM_STICK_DEADBAND) {
            aimTrimDegrees = Range.clip(
                    aimTrimDegrees + stickX * TRIM_DEGREES_PER_SECOND
* elapsedSeconds,
                    -MAX_TRIM_DEGREES,
                    MAX_TRIM_DEGREES
            );
        }
    }

    public void adjustStartupAim(double stickX, double elapsedSeconds,
Telemetry telemetry) {
        if (Math.abs(stickX) > TRIM_STICK_DEADBAND) {
            startupPosition = Range.clip(startupPosition + stickX *
TRIM_DEGREES_PER_SECOND
                    * elapsedSeconds / DEGREES_PER_SERVO_TRAVEL, 0.0, 1.0);
            sendServo(startupPosition);
            startupAdjusted = true;
        }
        telemetry.addLine(TEST_LABEL);
        telemetry.addData("Startup Servo Position", "%.3f", lastServoPosition);
    }

    public void resetPosition(double x, double y) {
        if (!enabled) {
            return;
        }
        previousPoseTimeNs = 0;

        previousLimitedAngle = 0.0;
        previousRequestedPosition = Double.NaN;
        wrapping = false;
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH,
                x,
                y,
                AngleUnit.DEGREES,
                START_HEADING
        ));

        double requestedAngle = calculateChassisAimAngle(x, y, START_HEADING, 0.0, 0.0);
        sendServo(Range.clip(limitedAngleToServoPosition(requestedAngle),
0.0, 1.0));
    }

    public void update(Telemetry telemetry) {
        telemetry.addLine(TEST_LABEL);
        telemetry.addData("Turret Auto Aim", enabled ? "ON" : "OFF");
        telemetry.addData("Turret Trim", "%+.1f deg", aimTrimDegrees);

        if (!enabled) {
            return;
        }

        telemetry.addData("Goal X / Y", "%.2f / %.2f", TARGET_X, TARGET_Y);

        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        telemetry.addData("Pinpoint Status", status);

        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            lastPinpointInterruption = status;
            previousPoseTimeNs = 0;
            telemetry.addData("Last Pinpoint Interruption",
lastPinpointInterruption);
            telemetry.addLine("AIM HOLDING LAST COMMAND");
            return;
        }

        if (lastPinpointInterruption != null) {
            telemetry.addData("Last Pinpoint Interruption",
lastPinpointInterruption);
        }

        Pose2D pose = pinpoint.getPosition();
        double robotX = pose.getX(DistanceUnit.INCH);
        double robotY = pose.getY(DistanceUnit.INCH);
        double robotHeading = pose.getHeading(AngleUnit.DEGREES);

        if (!Double.isFinite(robotX) || !Double.isFinite(robotY)
                || !Double.isFinite(robotHeading)) {
            previousPoseTimeNs = 0;
            telemetry.addLine("AIM HOLDING: INVALID PINPOINT POSE");
            return;
        }

        long nowNs = System.nanoTime();
        double velocityX = pinpoint.getVelX(DistanceUnit.INCH);
        double velocityY = pinpoint.getVelY(DistanceUnit.INCH);
        double aimHeading = robotHeading;

        if (previousPoseTimeNs != 0) {
            double dt = (nowNs - previousPoseTimeNs) * 1e-9;

            if (dt > 0.0 && dt <= MAX_SAMPLE_GAP_SECONDS) {
                double rotationScale = ROTATION_LEAD_SECONDS / dt;
                double headingChange = AngleUnit.normalizeDegrees(
                        robotHeading - previousRobotHeading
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
        previousRobotHeading = robotHeading;

        double requestedAngle = calculateChassisAimAngle(robotX, robotY, aimHeading, velocityX, velocityY);
        double requestedPosition = limitedAngleToServoPosition(requestedAngle);

        double servoPosition = requestedPosition;

        if (lastServoPosition >= 0.0) {
            if (Math.abs(requestedPosition - previousRequestedPosition) > 0.5) {
                wrapping = true;
            }
            if (wrapping) {
                double error = requestedPosition - lastServoPosition;
                double maxStep = WRAP_SERVO_UNITS_PER_SECOND * commandSeconds;
                servoPosition = lastServoPosition + Range.clip(error, -maxStep, maxStep);
                wrapping = Math.abs(error) > maxStep;
            }
        }
        sendServo(servoPosition);
        previousRequestedPosition = requestedPosition;

        telemetry.addData("Aim State", wrapping ? "WRAPPING" : "TRACKING");
        telemetry.addData("Pinpoint velocity X / Y", "%.1f / %.1f in/s", velocityX, velocityY);
        telemetry.addData("Startup aim", "%.3f", startupPosition);
        telemetry.addData("Servo target", "%.3f", requestedPosition);
        telemetry.addData("Pinpoint X / Y", "%.2f / %.2f", robotX, robotY);
        telemetry.addData("Robot Heading", "%.1f", robotHeading);
        telemetry.addData(
                "Goal Field Bearing",
                "%.1f deg",
                calculateFieldBearing(robotX, robotY, robotHeading)
        );
        telemetry.addData("Requested Chassis Aim", "%.1f deg", requestedAngle);
        telemetry.addData("Limited Chassis Aim", "%.1f deg",
previousLimitedAngle);
        telemetry.addData("Servo Position", "%.3f", lastServoPosition);
    }

    public void stop() {
        previousPoseTimeNs = 0;
    }

    private double calculateChassisAimAngle(double x, double y, double heading,
                                            double velocityX, double velocityY) {
        double startupClockwiseAngle =
                (FORWARD_SERVO_POSITION - startupPosition) * DEGREES_PER_SERVO_TRAVEL;
        double initialBearing = calculateFieldBearing(START_X, START_Y, START_HEADING);
        return AngleUnit.normalizeDegrees(startupClockwiseAngle + heading
                - calculateFieldBearing(x, y, heading, velocityX, velocityY) + initialBearing + aimTrimDegrees);
    }

    private double limitedAngleToServoPosition(double requestedAngle) {
        double normalizedAngle = requestedAngle;
        while (normalizedAngle < 0.0) {
            normalizedAngle += 360.0;
        }
        while (normalizedAngle >= 360.0) {
            normalizedAngle -= 360.0;
        }

        double limitedAngle = Range.clip(
                normalizedAngle,
                MIN_CHASSIS_ANGLE,
                MAX_CHASSIS_ANGLE
        );

        previousLimitedAngle = limitedAngle;

        // Position 1.0 is forward; sweeping clockwise down towards 0.0
        return FORWARD_SERVO_POSITION - (limitedAngle /
DEGREES_PER_SERVO_TRAVEL);
    }

    private double calculateFieldBearing(double x, double y, double heading) {
        return calculateFieldBearing(x, y, heading, 0.0, 0.0);
    }

    private double calculateFieldBearing(double x, double y, double heading,
                                         double velocityX, double velocityY) {
        double headingRad = Math.toRadians(heading);
        double cosHeading = Math.cos(headingRad);
        double sinHeading = Math.sin(headingRad);

        double pivotX = x + TURRET_OFFSET_X * cosHeading
                - TURRET_OFFSET_Y * sinHeading;
        double pivotY = y + TURRET_OFFSET_X * sinHeading
                + TURRET_OFFSET_Y * cosHeading;

        double dx = TARGET_X - pivotX;
        double dy = TARGET_Y - pivotY;
        return Math.toDegrees(Math.atan2(dy, dx)) + translationBearingLead(dx, dy, velocityX, velocityY);
    }

    private static double translationBearingLead(double dx, double dy, double vx, double vy) {
        double distanceSquared = dx * dx + dy * dy;
        if (distanceSquared < 9.0 || !Double.isFinite(vx) || !Double.isFinite(vy)) {
            return 0.0;
        }
        // Only velocity perpendicular to the sightline changes its angle.
        double radiansPerSecond = (dy * vx - dx * vy) / distanceSquared;
        double predictedDegrees = Math.toDegrees(radiansPerSecond * TRANSLATION_LEAD_SECONDS);
        return Range.clip(predictedDegrees, -MAX_TRANSLATION_LEAD_DEGREES, MAX_TRANSLATION_LEAD_DEGREES);
    }

    private void sendServo(double position) {
        if (Math.abs(position - lastServoPosition) >= 0.0003) {
            turretServo.setPosition(position);
            if (lastServoPosition < 0.0) {
                turretServo.setPwmEnable();
            }
            lastServoPosition = position;
        }
    }
}

