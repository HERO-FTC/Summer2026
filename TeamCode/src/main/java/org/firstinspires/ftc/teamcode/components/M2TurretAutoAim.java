package org.firstinspires.ftc.teamcode.components;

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

    private static final String TEST_LABEL = "Test 1";

    private static final double MIN_ANGLE = -90.0;
    private static final double MAX_ANGLE = 90.0;

    private static final double TARGET_X = 50.75;
    private static final double TARGET_Y = 70.75;

    private static final double START_X = 0.0;
    private static final double START_Y = 0.0;
    private static final double START_HEADING = 0.0;

    // Inches from the Pinpoint tracking point to the turret pivot.
    // Positive X is forward and positive Y is left.
    private static final double TURRET_OFFSET_X = 2.0;
    private static final double TURRET_OFFSET_Y = 3.5;

    private static final double AIM_TRIM = 0.0;

    private static final int PWM_MIN = 500;
    private static final int PWM_MAX = 2500;
    private static final boolean REVERSE_SERVO = true;

    // Set to 0.0 to test without motion lead.
    private static final double AIM_LEAD_SECONDS = 0.040;
    private static final double MAX_SAMPLE_GAP_SECONDS = 0.100;
    private static final double MAX_POSITION_LEAD_INCHES = 3.0;
    private static final double MAX_HEADING_LEAD_DEGREES = 8.0;

    private final GoBildaPinpointDriver pinpoint;
    private final ServoImplEx turretServo;

    private double commandedAngle = 0.0;
    private double lastServoPosition = -1.0;
    private GoBildaPinpointDriver.DeviceStatus lastPinpointInterruption;

    private long previousPoseTimeNs;
    private double previousRobotX;
    private double previousRobotY;
    private double previousRobotHeading;

    public M2TurretAutoAim(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        turretServo = hardwareMap.get(ServoImplEx.class, "turretAim");

        turretServo.setPwmRange(new PwmControl.PwmRange(PWM_MIN, PWM_MAX));

        pinpoint.setOffsets(2.5, -4.75, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );
        pinpoint.resetPosAndIMU();

        sendServo(angleToPosition(commandedAngle));
    }

    public void start() {
        lastPinpointInterruption = null;
        resetPosition(START_X, START_Y);
    }

    // Call when the chassis is aligned to the field's zero heading.
    public void resetPosition(double x, double y) {
        previousPoseTimeNs = 0;

        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH,
                x,
                y,
                AngleUnit.DEGREES,
                START_HEADING
        ));

        commandedAngle = 0.0;
        sendServo(angleToPosition(commandedAngle));
    }

    public void update(Telemetry telemetry) {
        telemetry.addLine(TEST_LABEL);

        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        telemetry.addData("Pinpoint Status", status);

        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            lastPinpointInterruption = status;
            previousPoseTimeNs = 0;
            telemetry.addData("Last Pinpoint Interruption", lastPinpointInterruption);
            telemetry.addLine("AIM HOLDING LAST COMMAND");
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
                double leadScale = AIM_LEAD_SECONDS / dt;
                double headingChange = AngleUnit.normalizeDegrees(
                        robotHeading - previousRobotHeading
                );

                aimX += Range.clip(
                        (robotX - previousRobotX) * leadScale,
                        -MAX_POSITION_LEAD_INCHES,
                        MAX_POSITION_LEAD_INCHES
                );
                aimY += Range.clip(
                        (robotY - previousRobotY) * leadScale,
                        -MAX_POSITION_LEAD_INCHES,
                        MAX_POSITION_LEAD_INCHES
                );
                aimHeading += Range.clip(
                        headingChange * leadScale,
                        -MAX_HEADING_LEAD_DEGREES,
                        MAX_HEADING_LEAD_DEGREES
                );
            }
        }

        previousPoseTimeNs = nowNs;
        previousRobotX = robotX;
        previousRobotY = robotY;
        previousRobotHeading = robotHeading;

        double headingRad = Math.toRadians(aimHeading);
        double cosHeading = Math.cos(headingRad);
        double sinHeading = Math.sin(headingRad);

        double pivotX = aimX + TURRET_OFFSET_X * cosHeading
                - TURRET_OFFSET_Y * sinHeading;
        double pivotY = aimY + TURRET_OFFSET_X * sinHeading
                + TURRET_OFFSET_Y * cosHeading;

        double dx = TARGET_X - pivotX;
        double dy = TARGET_Y - pivotY;
        double fieldAngle = Math.toDegrees(Math.atan2(dy, dx));

        double requiredAngle = AngleUnit.normalizeDegrees(
                fieldAngle - aimHeading + AIM_TRIM
        );

        boolean targetReachable =
                requiredAngle >= MIN_ANGLE && requiredAngle <= MAX_ANGLE;

        commandedAngle = Range.clip(requiredAngle, MIN_ANGLE, MAX_ANGLE);
        double servoPosition = angleToPosition(commandedAngle);
        sendServo(servoPosition);

        telemetry.addData("Robot X", "%.2f", robotX);
        telemetry.addData("Robot Y", "%.2f", robotY);
        telemetry.addData("Robot Heading", "%.1f", robotHeading);
        telemetry.addData("Field Target Angle", "%.1f", fieldAngle);
        telemetry.addData("Required Turret Angle", "%.1f", requiredAngle);
        telemetry.addData("Commanded Turret Angle", "%.1f", commandedAngle);
        telemetry.addData("Servo Position", "%.3f", servoPosition);
        telemetry.addData("Target Reachable", targetReachable);

        if (!targetReachable) {
            telemetry.addLine("TARGET OUTSIDE TURRET RANGE");
        }
    }

    public void stop() {
        sendServo(angleToPosition(commandedAngle));
    }

    private void sendServo(double position) {
        if (Math.abs(position - lastServoPosition) >= 0.001) {
            turretServo.setPosition(position);
            lastServoPosition = position;
        }
    }

    private double angleToPosition(double angle) {
        double clippedAngle = Range.clip(angle, MIN_ANGLE, MAX_ANGLE);
        double position = (clippedAngle - MIN_ANGLE) / (MAX_ANGLE - MIN_ANGLE);

        if (REVERSE_SERVO) {
            position = 1.0 - position;
        }

        return Range.clip(position, 0.0, 1.0);
    }
}