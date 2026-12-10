//THIS IS THE CODE WITH THE FIXED WRAP AROUND CONSTRAINTS
//NIDHIR PUT THIS CODE IN NOTEPAD JUST IN CASE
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

    private static final String TEST_LABEL = "Test 24 - 355 deg Axon tracking";

    private static final double TARGET_X = 50.75;
    private static final double TARGET_Y = 70.75;

    private static final double START_X = 0.0;
    private static final double START_Y = 0.0;
    private static final double START_HEADING = 0.0;

    private static final double TURRET_OFFSET_X = 2.0;
    private static final double TURRET_OFFSET_Y = 3.5;

    private static final int PWM_MIN = 500;
    private static final int PWM_MAX = 2500;
    private static final double DEGREES_PER_SERVO_TRAVEL = 355.0; // Estimated mounted travel; previously 360.0.

    // Lower commands move right. The startup aim and chassis forward are separate.
    private static final double FORWARD_SERVO_POSITION = 0.320;
    private static final double FRONT_LOCK_SERVO_POSITION = FORWARD_SERVO_POSITION; //Just locks the turret forward with powr
    private static final double MIN_CHASSIS_ANGLE = -FORWARD_SERVO_POSITION * DEGREES_PER_SERVO_TRAVEL;
    private static final double MAX_CHASSIS_ANGLE = MIN_CHASSIS_ANGLE + DEGREES_PER_SERVO_TRAVEL;


    private static final double START_AIM_ANGLE = Math.toDegrees(
            Math.atan2(
                    TARGET_Y - START_Y - TURRET_OFFSET_Y,
                    TARGET_X - START_X - TURRET_OFFSET_X
            )
    );

    private static final double START_SERVO_POSITION = 0.300; ///CONTROLS INIT POSITION////
    private static final String STARTUP_PREF_KEY = "goalAtStartMountV2";

    private static final double TRANSLATION_LEAD_SECONDS = 0.070;
    private static final double ROTATION_LEAD_SECONDS = 0.040;
    private static final double MAX_SAMPLE_GAP_SECONDS = 0.100;
    private static final double MAX_POSITION_LEAD_INCHES = 4.0;
    private static final double MAX_HEADING_LEAD_DEGREES = 8.0;

    private static final double TRIM_DEGREES_PER_SECOND = 44.0;
    private static final double TRIM_STICK_DEADBAND = 0.35;
    private static final double MAX_TRIM_DEGREES = 45.0;
    // Test 23: private static final double REAR_WRAP_HYSTERESIS_DEGREES = 8.0;

    private final SharedPreferences settings;
    private double startupPosition;
    private boolean startupAdjusted;

    private boolean enabled = true;
    private double aimTrimDegrees;
    private double previousLimitedAngle;
    private boolean wrapping;

    private final GoBildaPinpointDriver pinpoint;
    private final ServoImplEx turretServo;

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

        settings = hardwareMap.appContext.getSharedPreferences("m2_pinpoint_mount", Context.MODE_PRIVATE);
        startupPosition = Range.clip(settings.getFloat(STARTUP_PREF_KEY, (float) START_SERVO_POSITION), 0.0, 1.0);
        sendServo(startupPosition);
    }

    public void start() {
        if (startupAdjusted) {
            settings.edit().putFloat(STARTUP_PREF_KEY, (float) startupPosition).apply();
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
        if (!enabled) {
            lockToChassisAngle(0.0);
            return;
        }
        this.enabled = true;
        previousPoseTimeNs = 0;
        previousLimitedAngle = (lastServoPosition - FORWARD_SERVO_POSITION) * DEGREES_PER_SERVO_TRAVEL;
        wrapping = false;
    }

    // Positive chassis angles point left.
    public void lockToChassisAngle(double angleDegrees) {
        enabled = false;
        previousPoseTimeNs = 0;
        wrapping = false;
        previousLimitedAngle = Range.clip(angleDegrees, MIN_CHASSIS_ANGLE, MAX_CHASSIS_ANGLE);
        double position = FRONT_LOCK_SERVO_POSITION + previousLimitedAngle / DEGREES_PER_SERVO_TRAVEL;
        turretServo.setPwmEnable();
        lastServoPosition = Range.clip(position, 0.0, 1.0);
        turretServo.setPosition(lastServoPosition);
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

    // Use the D-pad resets when the chassis is aligned to field zero.
    public void adjustStartupAim(double stickX, double elapsedSeconds, Telemetry telemetry) {
        if (Math.abs(stickX) > TRIM_STICK_DEADBAND) {
            startupPosition = Range.clip(startupPosition - stickX * TRIM_DEGREES_PER_SECOND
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

        previousLimitedAngle = (lastServoPosition - FORWARD_SERVO_POSITION) * DEGREES_PER_SERVO_TRAVEL;
        wrapping = false;
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH,
                x,
                y,
                AngleUnit.DEGREES,
                START_HEADING
        ));

        double requestedAngle = calculateChassisAimAngle(x, y, START_HEADING);
        sendServo(Range.clip(limitedAngleToServoPosition(requestedAngle), 0.0, 1.0));
    }

    public void update(Telemetry telemetry) {
        telemetry.addLine(TEST_LABEL);
        telemetry.addData("Turret Auto Aim", enabled ? "ON" : "LOCKED");
        if (!enabled) {
            telemetry.addData("Turret Lock Angle (left positive)", "%+.1f deg", previousLimitedAngle);
            telemetry.addData("Turret Servo Command", "%.3f", lastServoPosition);
        }
        // telemetry.addData("Turret Auto Aim", enabled ? "ON" : "OFF");
        telemetry.addData("Turret Trim (right positive)", "%+.1f deg", -aimTrimDegrees);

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

    public void stop() {
        previousPoseTimeNs = 0;
    }

    private double calculateChassisAimAngle(double x, double y, double heading) {
        double bearingAtStart = calculateFieldBearing(START_X, START_Y, heading);
        double bearingAtRobot = calculateFieldBearing(x, y, heading);

        // Test 6 used the same heading for both bearings.
        double turnCorrection = bearingAtStart - heading - START_AIM_ANGLE;
        double translationCorrection = AngleUnit.normalizeDegrees(
                bearingAtStart - bearingAtRobot
        );

        // Zero is chassis forward. Negative is right, positive is left.
        double sweepCenter = (MIN_CHASSIS_ANGLE + MAX_CHASSIS_ANGLE) / 2.0;
        return sweepCenter + AngleUnit.normalizeDegrees(
                (startupPosition - FORWARD_SERVO_POSITION) * DEGREES_PER_SERVO_TRAVEL
                        + turnCorrection + translationCorrection + aimTrimDegrees - sweepCenter
        );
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
        double headingRad = Math.toRadians(heading);
        double cosHeading = Math.cos(headingRad);
        double sinHeading = Math.sin(headingRad);

        double pivotX = x + TURRET_OFFSET_X * cosHeading
                - TURRET_OFFSET_Y * sinHeading;
        double pivotY = y + TURRET_OFFSET_X * sinHeading
                + TURRET_OFFSET_Y * cosHeading;

        return Math.toDegrees(Math.atan2(TARGET_Y - pivotY, TARGET_X - pivotX));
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


// Previous Test 23 endpoint logic
//         // Hold the nearby endpoint across small bearing fluctuations at the seam.
//         if (lastServoPosition > 0.95 && requestedAngle < MIN_CHASSIS_ANGLE + REAR_WRAP_HYSTERESIS_DEGREES) {
//             limitedAngle = MAX_CHASSIS_ANGLE;
//         } else if (lastServoPosition >= 0 && lastServoPosition < 0.05
//                 && requestedAngle > MAX_CHASSIS_ANGLE - REAR_WRAP_HYSTERESIS_DEGREES) {
//             limitedAngle = MIN_CHASSIS_ANGLE;
//         }
// Previous 160-degree tracking version
// //THIS IS THE CODE WITH THE FIXED WRAP AROUND CONSTRAINTS
// //NIDHIR PUT THIS CODE IN NOTEPAD JUST IN CASE
// package org.firstinspires.ftc.teamcode.components;
// 
// import android.content.SharedPreferences;
// import android.content.Context;
// import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
// import com.qualcomm.robotcore.hardware.HardwareMap;
// import com.qualcomm.robotcore.hardware.PwmControl;
// import com.qualcomm.robotcore.hardware.ServoImplEx;
// import com.qualcomm.robotcore.util.Range;
// 
// import org.firstinspires.ftc.robotcore.external.Telemetry;
// import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
// import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
// import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
// 
// public class M2TurretAutoAim {
// 
//     private static final String TEST_LABEL = "Test 22 - 0.300 Startup Aim";
// 
//     private static final double TARGET_X = 50.75;
//     private static final double TARGET_Y = 70.75;
// 
//     private static final double START_X = 0.0;
//     private static final double START_Y = 0.0;
//     private static final double START_HEADING = 0.0;
// 
//     private static final double TURRET_OFFSET_X = 2.0;
//     private static final double TURRET_OFFSET_Y = 3.5;
// 
//     private static final int PWM_MIN = 500;
//     private static final int PWM_MAX = 2500;
//     private static final double DEGREES_PER_SERVO_TRAVEL = 160.0;
// 
//     // Lower commands move right. The startup aim and chassis forward are separate.
//     private static final double FORWARD_SERVO_POSITION = 1.0;
//     private static final double FRONT_LOCK_SERVO_POSITION = 0.620; //Just locks the turret forward with powr
//     private static final double MIN_CHASSIS_ANGLE = -DEGREES_PER_SERVO_TRAVEL;
//     private static final double MAX_CHASSIS_ANGLE = 0.0;
// 
// 
//     private static final double START_AIM_ANGLE = Math.toDegrees(
//             Math.atan2(
//                     TARGET_Y - START_Y - TURRET_OFFSET_Y,
//                     TARGET_X - START_X - TURRET_OFFSET_X
//             )
//     );
// 
//     private static final double START_SERVO_POSITION = 0.300; ///CONTROLS INIT POSITION////
//     private static final String STARTUP_PREF_KEY = "goalAtStartMountV2";
// 
//     private static final double TRANSLATION_LEAD_SECONDS = 0.070;
//     private static final double ROTATION_LEAD_SECONDS = 0.040;
//     private static final double MAX_SAMPLE_GAP_SECONDS = 0.100;
//     private static final double MAX_POSITION_LEAD_INCHES = 4.0;
//     private static final double MAX_HEADING_LEAD_DEGREES = 8.0;
// 
//     private static final double TRIM_DEGREES_PER_SECOND = 44.0;
//     private static final double TRIM_STICK_DEADBAND = 0.35;
//     private static final double MAX_TRIM_DEGREES = 45.0;
//     private static final double REAR_WRAP_HYSTERESIS_DEGREES = 8.0;
// 
//     private final SharedPreferences settings;
//     private double startupPosition;
//     private boolean startupAdjusted;
// 
//     private boolean enabled = true;
//     private double aimTrimDegrees;
//     private double previousLimitedAngle;
//     private boolean targetWasReachable = true;
//     private boolean wrapping;
// 
//     private final GoBildaPinpointDriver pinpoint;
//     private final ServoImplEx turretServo;
// 
//     private double lastServoPosition = -1.0;
//     private GoBildaPinpointDriver.DeviceStatus lastPinpointInterruption;
// 
//     private long previousPoseTimeNs;
//     private double previousRobotX;
//     private double previousRobotY;
//     private double previousRobotHeading;
// 
//     public M2TurretAutoAim(HardwareMap hardwareMap) {
//         pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
//         turretServo = hardwareMap.get(ServoImplEx.class, "turretAim");
// 
//         turretServo.setPwmRange(new PwmControl.PwmRange(PWM_MIN, PWM_MAX));
// 
//         pinpoint.setOffsets(2.5, -4.75, DistanceUnit.INCH);
//         pinpoint.setEncoderResolution(
//                 GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
//         );
//         pinpoint.setEncoderDirections(
//                 GoBildaPinpointDriver.EncoderDirection.REVERSED,
//                 GoBildaPinpointDriver.EncoderDirection.REVERSED
//         );
//         pinpoint.resetPosAndIMU();
// 
//         settings = hardwareMap.appContext.getSharedPreferences("m2_pinpoint_mount", Context.MODE_PRIVATE);
//         startupPosition = Range.clip(settings.getFloat(STARTUP_PREF_KEY, (float) START_SERVO_POSITION), 0.0, 1.0);
//         sendServo(startupPosition);
//     }
// 
//     public void start() {
//         if (startupAdjusted) {
//             settings.edit().putFloat(STARTUP_PREF_KEY, (float) startupPosition).apply();
//         }
//         lastPinpointInterruption = null;
//         resetPosition(START_X, START_Y);
//     }
// 
//     public boolean isEnabled() {
//         return enabled;
//     }
// 
//     public void setEnabled(boolean enabled) {
//         if (this.enabled == enabled) {
//             return;
//         }
// 
//         this.enabled = enabled;
//         previousPoseTimeNs = 0;
//         previousLimitedAngle = 0.0;
//         targetWasReachable = true;
//         wrapping = false;
// 
//         if (!enabled) {
//             sendServo(FRONT_LOCK_SERVO_POSITION);
//             turretServo.setPwmEnable();
// 
//             // Previous D-pad behavior:
//             // turretServo.setPwmDisable();
//             // lastServoPosition = -1.0;
//         }
//     }
// 
//     public void adjustAimTrim(double stickX, double elapsedSeconds) {
//         if (enabled && Math.abs(stickX) > TRIM_STICK_DEADBAND) {
//             // Positive stick X moves right, a negative chassis angle.
//             aimTrimDegrees = Range.clip(
//                     aimTrimDegrees - stickX * TRIM_DEGREES_PER_SECOND * elapsedSeconds,
//                     -MAX_TRIM_DEGREES,
//                     MAX_TRIM_DEGREES
//             );
//         }
//     }
// 
//     // Use the D-pad resets when the chassis is aligned to field zero.
//     public void adjustStartupAim(double stickX, double elapsedSeconds, Telemetry telemetry) {
//         if (Math.abs(stickX) > TRIM_STICK_DEADBAND) {
//             startupPosition = Range.clip(startupPosition - stickX * TRIM_DEGREES_PER_SECOND
//                     * elapsedSeconds / DEGREES_PER_SERVO_TRAVEL, 0.0, 1.0);
//             sendServo(startupPosition);
//             startupAdjusted = true;
//         }
//         telemetry.addLine(TEST_LABEL);
//         telemetry.addData("Startup Servo Position", "%.3f", lastServoPosition);
//     }
// 
//     public void resetPosition(double x, double y) {
//         if (!enabled) {
//             return;
//         }
//         previousPoseTimeNs = 0;
// 
//         previousLimitedAngle = 0.0;
//         targetWasReachable = true;
//         wrapping = false;
//         pinpoint.setPosition(new Pose2D(
//                 DistanceUnit.INCH,
//                 x,
//                 y,
//                 AngleUnit.DEGREES,
//                 START_HEADING
//         ));
// 
//         double requestedAngle = calculateChassisAimAngle(x, y, START_HEADING);
//         sendServo(Range.clip(limitedAngleToServoPosition(requestedAngle), 0.0, 1.0));
//     }
// 
//     public void update(Telemetry telemetry) {
//         telemetry.addLine(TEST_LABEL);
//         telemetry.addData("Turret Auto Aim", enabled ? "ON" : "LOCKED FORWARD");
//         // telemetry.addData("Turret Auto Aim", enabled ? "ON" : "OFF");
//         telemetry.addData("Turret Trim (right positive)", "%+.1f deg", -aimTrimDegrees);
// 
//         if (!enabled) {
//             return;
//         }
// 
//         telemetry.addData("Goal X / Y", "%.2f / %.2f", TARGET_X, TARGET_Y);
// 
//         pinpoint.update();
//         GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
//         telemetry.addData("Pinpoint Status", status);
// 
//         if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
//             lastPinpointInterruption = status;
//             previousPoseTimeNs = 0;
//             telemetry.addData("Last Pinpoint Interruption", lastPinpointInterruption);
//             telemetry.addLine("AIM HOLDING LAST COMMAND");
//             return;
//         }
// 
//         if (lastPinpointInterruption != null) {
//             telemetry.addData("Last Pinpoint Interruption", lastPinpointInterruption);
//         }
// 
//         Pose2D pose = pinpoint.getPosition();
//         double robotX = pose.getX(DistanceUnit.INCH);
//         double robotY = pose.getY(DistanceUnit.INCH);
//         double robotHeading = pose.getHeading(AngleUnit.DEGREES);
// 
//         long nowNs = System.nanoTime();
//         double aimX = robotX;
//         double aimY = robotY;
//         double aimHeading = robotHeading;
// 
//         if (previousPoseTimeNs != 0) {
//             double dt = (nowNs - previousPoseTimeNs) * 1e-9;
// 
//             if (dt > 0.0 && dt <= MAX_SAMPLE_GAP_SECONDS) {
//                 double translationScale = TRANSLATION_LEAD_SECONDS / dt;
//                 double rotationScale = ROTATION_LEAD_SECONDS / dt;
//                 double headingChange = AngleUnit.normalizeDegrees(
//                         robotHeading - previousRobotHeading
//                 );
// 
//                 aimX += Range.clip(
//                         (robotX - previousRobotX) * translationScale,
//                         -MAX_POSITION_LEAD_INCHES,
//                         MAX_POSITION_LEAD_INCHES
//                 );
//                 aimY += Range.clip(
//                         (robotY - previousRobotY) * translationScale,
//                         -MAX_POSITION_LEAD_INCHES,
//                         MAX_POSITION_LEAD_INCHES
//                 );
//                 aimHeading += Range.clip(
//                         headingChange * rotationScale,
//                         -MAX_HEADING_LEAD_DEGREES,
//                         MAX_HEADING_LEAD_DEGREES
//                 );
//             }
//         }
// 
//         double commandSeconds = previousPoseTimeNs == 0 ? 0.02
//                 : Math.min((nowNs - previousPoseTimeNs) * 1e-9, 0.05);
//         previousPoseTimeNs = nowNs;
//         previousRobotX = robotX;
//         previousRobotY = robotY;
//         previousRobotHeading = robotHeading;
// 
//         double requestedAngle = calculateChassisAimAngle(aimX, aimY, aimHeading);
//         double requestedPosition = limitedAngleToServoPosition(requestedAngle);
// 
//         boolean withinChassisLimits = requestedAngle >= MIN_CHASSIS_ANGLE
//                 && requestedAngle <= MAX_CHASSIS_ANGLE;
//         boolean withinServoLimits = requestedPosition >= 0.0
//                 && requestedPosition <= 1.0;
// 
//         boolean targetReachable = withinChassisLimits && withinServoLimits;
//         double servoPosition = Range.clip(requestedPosition, 0.0, 1.0);
//         if (lastServoPosition >= 0.0) {
//             double error = servoPosition - lastServoPosition;
//             // Ramp large endpoint changes. Keep following the live target during recovery.
//             if ((!targetReachable || !targetWasReachable) && Math.abs(error) > 0.20) {
//                 wrapping = true;
//             }
//             if (wrapping) {
//                 double maxStep = 2.5 * commandSeconds;
//                 servoPosition = lastServoPosition + Range.clip(error, -maxStep, maxStep);
//                 wrapping = Math.abs(error) > maxStep;
//             }
//         }
//         sendServo(servoPosition);
//         targetWasReachable = targetReachable;
// 
//         telemetry.addData("Aim State", wrapping ? (targetReachable ? "REACQUIRING" : "WRAPPING")
//                 : (targetReachable ? "TRACKING" : "AT LIMIT"));
//         telemetry.addData("Pinpoint X / Y", "%.2f / %.2f", robotX, robotY);
//         telemetry.addData("Robot Heading", "%.1f", robotHeading);
//         telemetry.addData(
//                 "Goal Field Bearing",
//                 "%.1f deg",
//                 calculateFieldBearing(robotX, robotY, robotHeading)
//         );
//         telemetry.addData("Requested Chassis Aim", "%.1f deg", requestedAngle);
//         telemetry.addData("Limited Chassis Aim", "%.1f deg", previousLimitedAngle);
//         telemetry.addData("Servo Position", "%.3f", lastServoPosition);
//         telemetry.addData("Target Reachable", withinChassisLimits && withinServoLimits);
// 
//         if (!withinChassisLimits) {
//             telemetry.addLine("CHASSIS ANGLE LIMIT");
//         }
//         if (!withinServoLimits) {
//             telemetry.addLine("SERVO COMMAND LIMIT");
//         }
//     }
// 
//     public void stop() {
//         previousPoseTimeNs = 0;
//     }
// 
//     private double calculateChassisAimAngle(double x, double y, double heading) {
//         double bearingAtStart = calculateFieldBearing(START_X, START_Y, heading);
//         double bearingAtRobot = calculateFieldBearing(x, y, heading);
// 
//         // Test 6 used the same heading for both bearings.
//         double turnCorrection = bearingAtStart - heading - START_AIM_ANGLE;
//         double translationCorrection = AngleUnit.normalizeDegrees(
//                 bearingAtStart - bearingAtRobot
//         );
// 
//         // Zero is chassis forward. Negative is right, positive is left.
//         return AngleUnit.normalizeDegrees(
//                 (startupPosition - FORWARD_SERVO_POSITION) * DEGREES_PER_SERVO_TRAVEL
//                         + turnCorrection + translationCorrection + aimTrimDegrees
//         );
//     }
// 
//     private double limitedAngleToServoPosition(double requestedAngle) {
//         double limitedAngle = Range.clip(
//                 requestedAngle,
//                 MIN_CHASSIS_ANGLE,
//                 MAX_CHASSIS_ANGLE
//         );
// 
//         // For bearings outside the clockwise sweep, use the nearer endpoint.
//         double switchAngle = 180.0 + MIN_CHASSIS_ANGLE / 2.0;
//         if (requestedAngle > switchAngle + REAR_WRAP_HYSTERESIS_DEGREES
//                 || (requestedAngle > switchAngle - REAR_WRAP_HYSTERESIS_DEGREES
//                     && previousLimitedAngle == MIN_CHASSIS_ANGLE)) {
//             limitedAngle = MIN_CHASSIS_ANGLE;
//         }
// 
//         previousLimitedAngle = limitedAngle;
//         return FORWARD_SERVO_POSITION + limitedAngle / DEGREES_PER_SERVO_TRAVEL;
//     }
// 
//     private double calculateFieldBearing(double x, double y, double heading) {
//         double headingRad = Math.toRadians(heading);
//         double cosHeading = Math.cos(headingRad);
//         double sinHeading = Math.sin(headingRad);
// 
//         double pivotX = x + TURRET_OFFSET_X * cosHeading
//                 - TURRET_OFFSET_Y * sinHeading;
//         double pivotY = y + TURRET_OFFSET_X * sinHeading
//                 + TURRET_OFFSET_Y * cosHeading;
// 
//         return Math.toDegrees(Math.atan2(TARGET_Y - pivotY, TARGET_X - pivotX));
//     }
// 
//     private void sendServo(double position) {
//         if (Math.abs(position - lastServoPosition) >= 0.0003) {
//             turretServo.setPosition(position);
//             if (lastServoPosition < 0.0) {
//                 turretServo.setPwmEnable();
//             }
//             lastServoPosition = position;
//         }
//     }
// }
//THIS IS THE CURRENT BASICALLY WORKING TURRET CODE THAT NIDHIR DOESNT WANT TO MESS UP DO NOT DELETE
//package org.firstinspires.ftc.teamcode.components;
//
//import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.PwmControl;
//import com.qualcomm.robotcore.hardware.ServoImplEx;
//import com.qualcomm.robotcore.util.Range;
//
//import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
//
//public class M2TurretAutoAim {
//
//    private static final String TEST_LABEL = "Test 10 - Full Right Startup";
//
//    private static final double TARGET_X = 50.75;
//    private static final double TARGET_Y = 70.75;
//
//    private static final double START_X = 0.0;
//    private static final double START_Y = 0.0;
//    private static final double START_HEADING = 0.0;
//
//    private static final double TURRET_OFFSET_X = 2.0;
//    private static final double TURRET_OFFSET_Y = 3.5;
//
//    private static final int PWM_MIN = 500;
//    private static final int PWM_MAX = 2500;
//    private static final double DEGREES_PER_SERVO_TRAVEL = 160.0;
//
//    // Lower commands move the turret toward chassis right.
////
//    private static final double START_AIM_ANGLE = Math.toDegrees(
//            Math.atan2(
//                    TARGET_Y - START_Y - TURRET_OFFSET_Y,
//                    TARGET_X - START_X - TURRET_OFFSET_X
//            )
//    );
//
//    private static final double AIM_LEAD_SECONDS = 0.040;
//    private static final double MAX_SAMPLE_GAP_SECONDS = 0.100;
//    private static final double MAX_POSITION_LEAD_INCHES = 3.0;
//    private static final double MAX_HEADING_LEAD_DEGREES = 8.0;
//
//    private final GoBildaPinpointDriver pinpoint;
//    private final ServoImplEx turretServo;
//
//    private double lastServoPosition = -1.0;
//    private GoBildaPinpointDriver.DeviceStatus lastPinpointInterruption;
//
//    private long previousPoseTimeNs;
//    private double previousRobotX;
//    private double previousRobotY;
//    private double previousRobotHeading;
//
//    public M2TurretAutoAim(HardwareMap hardwareMap) {
//        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
//        turretServo = hardwareMap.get(ServoImplEx.class, "turretAim");
//
//        turretServo.setPwmRange(new PwmControl.PwmRange(PWM_MIN, PWM_MAX));
//
//        pinpoint.setOffsets(2.5, -4.75, DistanceUnit.INCH);
//        pinpoint.setEncoderResolution(
//                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
//        );
//        pinpoint.setEncoderDirections(
//                GoBildaPinpointDriver.EncoderDirection.REVERSED,
//                GoBildaPinpointDriver.EncoderDirection.REVERSED
//        );
//        pinpoint.resetPosAndIMU();
//
//        sendServo(START_SERVO_POSITION);
//    }
//
//    public void start() {
//        lastPinpointInterruption = null;
//        resetPosition(START_X, START_Y);
//    }
//
//    // Use the D-pad resets when the chassis is aligned to field zero.
//    public void resetPosition(double x, double y) {
//        previousPoseTimeNs = 0;
//
//        pinpoint.setPosition(new Pose2D(
//                DistanceUnit.INCH,
//                x,
//                y,
//                AngleUnit.DEGREES,
//                START_HEADING
//        ));
//
//        double requestedPosition = calculateServoPosition(x, y, START_HEADING);
//        sendServo(Range.clip(requestedPosition, 0.0, 1.0));
//    }
//
//    public void update(Telemetry telemetry) {
//        telemetry.addLine(TEST_LABEL);
//        telemetry.addData("Goal X / Y", "%.2f / %.2f", TARGET_X, TARGET_Y);
//
//        pinpoint.update();
//        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
//        telemetry.addData("Pinpoint Status", status);
//
//        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
//            lastPinpointInterruption = status;
//            previousPoseTimeNs = 0;
//            telemetry.addData("Last Pinpoint Interruption", lastPinpointInterruption);
//            telemetry.addLine("AIM HOLDING LAST COMMAND");
//            return;
//        }
//
//        if (lastPinpointInterruption != null) {
//            telemetry.addData("Last Pinpoint Interruption", lastPinpointInterruption);
//        }
//
//        Pose2D pose = pinpoint.getPosition();
//        double robotX = pose.getX(DistanceUnit.INCH);
//        double robotY = pose.getY(DistanceUnit.INCH);
//        double robotHeading = pose.getHeading(AngleUnit.DEGREES);
//
//        long nowNs = System.nanoTime();
//        double aimX = robotX;
//        double aimY = robotY;
//        double aimHeading = robotHeading;
//
//        if (previousPoseTimeNs != 0) {
//            double dt = (nowNs - previousPoseTimeNs) * 1e-9;
//
//            if (dt > 0.0 && dt <= MAX_SAMPLE_GAP_SECONDS) {
//                double leadScale = AIM_LEAD_SECONDS / dt;
//                double headingChange = AngleUnit.normalizeDegrees(
//                        robotHeading - previousRobotHeading
//                );
//
//                aimX += Range.clip(
//                        (robotX - previousRobotX) * leadScale,
//                        -MAX_POSITION_LEAD_INCHES,
//                        MAX_POSITION_LEAD_INCHES
//                );
//                aimY += Range.clip(
//                        (robotY - previousRobotY) * leadScale,
//                        -MAX_POSITION_LEAD_INCHES,
//                        MAX_POSITION_LEAD_INCHES
//                );
//                aimHeading += Range.clip(
//                        headingChange * leadScale,
//                        -MAX_HEADING_LEAD_DEGREES,
//                        MAX_HEADING_LEAD_DEGREES
//                );
//            }
//        }
//
//        previousPoseTimeNs = nowNs;
//        previousRobotX = robotX;
//        previousRobotY = robotY;
//        previousRobotHeading = robotHeading;
//
//        double requestedPosition = calculateServoPosition(aimX, aimY, aimHeading);
//        boolean targetReachable = requestedPosition >= 0.0 && requestedPosition <= 1.0;
//
//        sendServo(Range.clip(requestedPosition, 0.0, 1.0));
//
//        telemetry.addData("Pinpoint X / Y", "%.2f / %.2f", robotX, robotY);
//        telemetry.addData("Robot Heading", "%.1f", robotHeading);
//        telemetry.addData(
//                "Goal Field Bearing",
//                "%.1f deg",
//                calculateFieldBearing(robotX, robotY, robotHeading)
//        );
//        telemetry.addData("Requested Servo Position", "%.3f", requestedPosition);
//        telemetry.addData("Servo Position", "%.3f", lastServoPosition);
//        telemetry.addData("Target Reachable", targetReachable);
//
//        if (!targetReachable) {
//            telemetry.addLine("TARGET OUTSIDE TURRET RANGE");
//        }
//    }
//
//    public void stop() {
//        previousPoseTimeNs = 0;
//    }
//
//    private double calculateServoPosition(double x, double y, double heading) {
//        double bearingAtStart = calculateFieldBearing(START_X, START_Y, heading);
//        double bearingAtRobot = calculateFieldBearing(x, y, heading);
//
//        double turnCorrection = bearingAtStart - heading - START_AIM_ANGLE;
//        double translationCorrection = AngleUnit.normalizeDegrees(
//                bearingAtStart - bearingAtRobot
//        );
//
//        double servoAngle = AngleUnit.normalizeDegrees(
//                turnCorrection + translationCorrection
//        );
//
//        return START_SERVO_POSITION + servoAngle / DEGREES_PER_SERVO_TRAVEL;
//    }
//
//    private double calculateFieldBearing(double x, double y, double heading) {
//        double headingRad = Math.toRadians(heading);
//        double cosHeading = Math.cos(headingRad);
//        double sinHeading = Math.sin(headingRad);
//
//        double pivotX = x + TURRET_OFFSET_X * cosHeading
//                - TURRET_OFFSET_Y * sinHeading;
//        double pivotY = y + TURRET_OFFSET_X * sinHeading
//                + TURRET_OFFSET_Y * cosHeading;
//
//        return Math.toDegrees(Math.atan2(TARGET_Y - pivotY, TARGET_X - pivotX));
//    }
//
//    private void sendServo(double position) {
//        if (Math.abs(position - lastServoPosition) >= 0.001) {
//            turretServo.setPosition(position);
//            lastServoPosition = position;
//        }
//    }
//}
