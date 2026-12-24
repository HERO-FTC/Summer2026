package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

public class M3TurretAutoAim {

    private static final String TEST_LABEL = "BIOBUZZ M3 red hive / Pinpoint + advisory 3D check";

    // Red hive pivot in Pedro field inches, 323.75 mm left of field center.
    private static final double TARGET_X = 72.0 - 323.75 / 25.4;
    private static final double TARGET_Y = 72.0;

    private static final double TURRET_OFFSET_X = 2.0;
    private static final double TURRET_OFFSET_Y = 3.5;

    // Calibrate each Axon independently with the other pinion disengaged.
    // Signed degrees of turret motion per normalized servo command (positive = left).
    // Magnitude = programmed shaft sweep * pinion teeth / turret gear teeth.
    private static final double FIRST_FORWARD = 0.952;
    private static final double SECOND_FORWARD = 0.391;
    // MAX MK2 is rated for a maximum 360-degree position range.
    // Verify both programmed limits and measure actual travel before competition.
    // CAD: 110T turret gear and 110T 1:1 servo gear design.
    private static final double TURRET_GEAR_TEETH = 110.0;
    private static final double FIRST_PINION_TEETH = 110.0;
    private static final double SECOND_PINION_TEETH = 110.0;
    private static final double FIRST_SHAFT_TRAVEL_DEG = 360.0;
    private static final double SECOND_SHAFT_TRAVEL_DEG = 360.0;
    private static final double FIRST_TRAVEL_DEG =
            FIRST_SHAFT_TRAVEL_DEG * FIRST_PINION_TEETH / TURRET_GEAR_TEETH;
    private static final double SECOND_TRAVEL_DEG =
            SECOND_SHAFT_TRAVEL_DEG * SECOND_PINION_TEETH / TURRET_GEAR_TEETH;
    private static final double FIRST_MIN = 0.0, FIRST_MAX = 1.0;
    private static final double SECOND_MIN = 0.0, SECOND_MAX = 1.0;

    // Both physical pinions remain engaged. Only their shared angular range is usable.
    private static final double MIN_CHASSIS_ANGLE = Math.max(
            Math.min((FIRST_MIN - FIRST_FORWARD) * FIRST_TRAVEL_DEG,
                     (FIRST_MAX - FIRST_FORWARD) * FIRST_TRAVEL_DEG),
            Math.min((SECOND_MIN - SECOND_FORWARD) * SECOND_TRAVEL_DEG,
                     (SECOND_MAX - SECOND_FORWARD) * SECOND_TRAVEL_DEG));
    private static final double MAX_CHASSIS_ANGLE = Math.min(
            Math.max((FIRST_MIN - FIRST_FORWARD) * FIRST_TRAVEL_DEG,
                     (FIRST_MAX - FIRST_FORWARD) * FIRST_TRAVEL_DEG),
            Math.max((SECOND_MIN - SECOND_FORWARD) * SECOND_TRAVEL_DEG,
                     (SECOND_MAX - SECOND_FORWARD) * SECOND_TRAVEL_DEG));
    private static final double SWEEP_DEG = MAX_CHASSIS_ANGLE - MIN_CHASSIS_ANGLE;

    private static final double TRANSLATION_LEAD_SECONDS = 0.070;
    private static final double ROTATION_LEAD_SECONDS = 0.040;
    private static final double MAX_SAMPLE_GAP_SECONDS = 0.100;
    private static final double MAX_POSITION_LEAD_INCHES = 4.0;
    private static final double MAX_HEADING_LEAD_DEGREES = 8.0;

    private static final double TRIM_DEGREES_PER_SECOND = 44.0;
    private static final double TRIM_STICK_DEADBAND = 0.35;
    private static final double MAX_TRIM_DEGREES = 45.0;

    private final M3TagCheck check = new M3TagCheck();
    private static final double CAMERA_PITCH_DEG = 25.0;
    // Lens position relative to the turret pivot, height measured from the field.
    private static final double CAMERA_HEIGHT_M = 0.254;
    private static final double CAMERA_FORWARD_M = 0.0;
    private static final double CAMERA_LEFT_M = 0.0;
    private static final double CAMERA_YAW_LEFT_DEG = 0.0;
    // X offsets from the red hive pivot, ordered by tag ID 30 through 37.
    private static final double[] TAG_X_MM = {165, 70, -70, -165, -165, -70, 70, 165};
    private final Limelight3A limelight;
    private boolean cameraRunning;
    private long ignoreUntilNs;

    private boolean enabled = true;
    private double aimTrimDegrees;
    private double previousLimitedAngle;
    private boolean wrapping;

    private final GoBildaPinpointDriver pinpoint;
    private final GoBildaPinpointDriver headingPinpoint;
    private final ServoImplEx turretServo;
    private final ServoImplEx secondTurretServo;

    private double lastServoPosition = -1.0;
    private GoBildaPinpointDriver.DeviceStatus lastPinpointInterruption;

    // One-servo-at-a-time bench mode. Both pinions must be backdrivable with PWM off.
    private static final double HANDOFF_MARGIN = 0.02;
    private static final double TEST_RATE_DEG = 60.0;
    private static final double TRACK_RATE_DEG = 300.0;
    private static final double VISION_KP = 8.0;
    private static final long HEADING_HOLD_NS = 450_000_000L;
    private long lastVisualHeadingNs;
    private static final double VISION_DEADBAND_DEG = 4.0;
    private static final long WRAP_TIMEOUT_NS = 4_000_000_000L;
    private static final double MAX_HEADING_RATE = 300.0;
    private static final double WRAP_RATE_DEG = 180.0;
    private boolean headingReady;
    private double chassisHeadingDeg;
    private double chassisRateDeg;
    private boolean visionWrap;
    private double wrapFieldBearing;
    private double wrapDestination;
    private long wrapDeadlineNs;
    // Operator reported about 350 degrees of total usable turret sweep.
    // Verify the assumed symmetric endpoints against the actual cable/mechanical limits.
    private static final double TEST_MIN_ANGLE = -175.0;
    private static final double TEST_MAX_ANGLE = 175.0;
    private static final long PWM_RELEASE_NS = 150_000_000L;
    private static final long HANDOFF_SETTLE_NS = 350_000_000L;
    private ServoImplEx activeAxon;
    private ServoImplEx pendingAxon;
    private double handoffAngle;
    private long lastHandoffNs;
    private long handoffReadyNs;
    private boolean handoffReleased;
    private boolean handoffTest;
    private String handoffState = "Move turret to forward, then press X";

    private long previousPoseTimeNs;
    private double previousRobotX;
    private double previousRobotY;
    private double previousRobotHeading;

    public static M3TurretAutoAim withLimelightAndHeading(HardwareMap hardwareMap) {
        return new M3TurretAutoAim(hardwareMap, false, true);
    }

    public M3TurretAutoAim(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    public M3TurretAutoAim(HardwareMap hardwareMap, boolean usePinpoint) {
        this(hardwareMap, usePinpoint, false);
    }

    public M3TurretAutoAim(HardwareMap hardwareMap, boolean usePinpoint, boolean useHeadingOnly) {
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        pinpoint = usePinpoint ? hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint") : null;
        headingPinpoint = !usePinpoint && useHeadingOnly
                ? hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint") : null;
        turretServo = hardwareMap.get(ServoImplEx.class, "TR");
        secondTurretServo = hardwareMap.get(ServoImplEx.class, "TL");
        if (secondTurretServo == turretServo) {
            throw new IllegalArgumentException("Each turret Axon needs a separate servo port");
        }
        if (!(SWEEP_DEG > 0.0) || !(MIN_CHASSIS_ANGLE <= 0.0 && MAX_CHASSIS_ANGLE >= 0.0)) {
            throw new IllegalArgumentException("M3 servo calibrations have no shared sweep through forward");
        }
        // Keep the Control Hub PWM range used by the standard Servo tuner.

        if (pinpoint == null) return; // Heading-only mode retains the Pinpoint IMU reference.
        // Same forward pod Y and strafe pod X as Pedro Pathing.
        pinpoint.setOffsets(-4.72, 4.54, DistanceUnit.INCH);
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
            try {
                limelight.pipelineSwitch(M3TagCheck.PIPELINE);
                limelight.start();
                cameraRunning = true;
            } catch (RuntimeException unavailable) {
                check.clear("CAMERA START FAILED");
            }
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
        previousLimitedAngle = lastServoPosition < 0.0 ? 0.0 : MIN_CHASSIS_ANGLE + lastServoPosition * SWEEP_DEG;
        wrapping = false;
    }

    // Positive chassis angles point left.
    public void lockToChassisAngle(double angleDegrees) {
        enabled = false;
        check.clear("LOCKED");
        previousPoseTimeNs = 0;
        wrapping = false;
        previousLimitedAngle = Range.clip(angleDegrees, MIN_CHASSIS_ANGLE, MAX_CHASSIS_ANGLE);
        double position = (previousLimitedAngle - MIN_CHASSIS_ANGLE) / SWEEP_DEG;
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
        if (pinpoint == null) {
            telemetry.addLine("Use the Limelight-only handoff update.");
            return;
        }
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
            check.clear("PINPOINT UNAVAILABLE");
            lastPinpointInterruption = status;
            previousPoseTimeNs = 0;
            telemetry.addData("Last Pinpoint Interruption", lastPinpointInterruption);
            telemetry.addLine("AIM HOLDING LAST COMMAND");
            telemetry.addData("M3 shared sweep", "%.1f deg", SWEEP_DEG);
        telemetry.addData("360-degree coverage", SWEEP_DEG >= 360.0 - 1e-9 ? "CONFIGURED" : "GAP");
        telemetry.addData("Servo positions TR / TL", "%.3f / %.3f",
                turretServo.getPosition(), secondTurretServo.getPosition());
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
        if (wrapping || !targetReachable || Math.abs(servoPosition - lastServoPosition) > 0.06) {
            ignoreUntilNs = nowNs + 850_000_000L;
        }
        sendServo(servoPosition);
        updateVision(robotX, robotY, robotHeading, nowNs, telemetry);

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
        telemetry.addData("M3 shared sweep", "%.1f deg", SWEEP_DEG);
        telemetry.addData("360-degree coverage", SWEEP_DEG >= 360.0 - 1e-9 ? "CONFIGURED" : "GAP");
        telemetry.addData("Servo positions TR / TL", "%.3f / %.3f",
                turretServo.getPosition(), secondTurretServo.getPosition());
        telemetry.addData("Target Reachable", withinChassisLimits && withinServoLimits);

        if (!withinChassisLimits) {
            telemetry.addLine("CHASSIS ANGLE LIMIT");
        }
        if (!withinServoLimits) {
            telemetry.addLine("SERVO COMMAND LIMIT");
        }
    }

    public void pauseCheck() {
        check.clear("PAUSED");
        previousPoseTimeNs = 0;
        ignoreUntilNs = System.nanoTime() + 850_000_000L;
    }

    public boolean isVisionConfirmed() {
        return enabled && cameraRunning && "AGREE".equals(check.status(System.nanoTime()));
    }

    private void updateVision(double x, double y, double heading, long now, Telemetry telemetry) {
        if (limelight == null) check.clear("NO LIMELIGHT");
        else if (!cameraRunning) check.clear("CAMERA OFF");
        else if (wrapping || now < ignoreUntilNs) check.clear("SETTLING");
        else {
            try {
                LLResult frame = limelight.getLatestResult();
                if (frame == null) check.clear("NO FRAME");
                else if (check.begin(frame.getPipelineIndex(), frame.isValid(),
                        frame.getStaleness(), frame.getTimestamp(), now)) {
                    checkTags(frame, x, y, heading, telemetry);
                }
            } catch (RuntimeException unavailable) {
                check.clear("CAMERA ERROR");
            }
        }
        telemetry.addData("M3 P1 advisory", check.status(System.nanoTime()));
    }

    private void checkTags(LLResult frame, double x, double y, double heading, Telemetry telemetry) {
        double goalBearing = calculateFieldBearing(x, y, heading);
        double min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY;
        int count = 0;
        for (LLResultTypes.FiducialResult tag : frame.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < 30 || id > 37 || !(tag.getTargetArea() > 0)) continue;

            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null || pose.getPosition() == null) continue;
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
            if (!Double.isFinite(residual)) continue;
            min = Math.min(min, residual);
            max = Math.max(max, residual);
            telemetry.addData("Red " + id + " error (left +)", "%+.2f deg", residual);
            count++;
        }
        check.observe(count, min, max);
    }

    /** Release both channels before the operator checks free rotation and establishes forward. */
    public void prepareHandoffTest() {
        handoffTest = true;
        bearingTime = 0;
        lastVisualHeadingNs = 0;
        activeAxon = null;
        pendingAxon = null;
        handoffReleased = false;
        visionWrap = false;
        turretServo.setPwmDisable();
        secondTurretServo.setPwmDisable();
        handoffState = "PWM off requested. Check backdriving, then align forward and press X.";
        check.clear("NOT HOMED");
    }

    public void homeHandoffTest() {
        if (activeAxon != null) return;
        if (turretServo.isPwmEnabled() || secondTurretServo.isPwmEnabled()) {
            handoffState = "Cannot home: PWM release failed";
            return;
        }
        // Caller physically aligned the turret to chassis forward with both channels released.
        handoffAngle = 0.0;
        selectAxon(secondTurretServo);
        lastHandoffNs = System.nanoTime();
        ignoreUntilNs = lastHandoffNs + 850_000_000L;
    }

    // Map a chassis-relative heading to one servo's equivalent single-turn position.
    static double handoffPosition(double forward, double angle) {
        double position = forward + angle / 360.0;
        return position - Math.floor(position);
    }

    private double positionFor(ServoImplEx axon, double angle) {
        return handoffPosition(axon == turretServo ? FIRST_FORWARD : SECOND_FORWARD, angle);
    }

    private boolean withinHandoffRange(ServoImplEx axon, double angle) {
        double position = positionFor(axon, angle);
        return position >= HANDOFF_MARGIN && position <= 1.0 - HANDOFF_MARGIN;
    }

    private ServoImplEx otherAxon(ServoImplEx axon) {
        return axon == turretServo ? secondTurretServo : turretServo;
    }

    private String axonName(ServoImplEx axon) {
        return axon == turretServo ? "TR" : axon == secondTurretServo ? "TL" : "NONE";
    }

    private void selectAxon(ServoImplEx next) {
        ServoImplEx inactive = otherAxon(next);
        if (!withinHandoffRange(next, handoffAngle)) {
            prepareHandoffTest();
            handoffState = "Requested handoff outside calibrated range";
            return;
        }

        // Break before make. Hub PWM state verifies the signal, not internal holding torque.
        inactive.setPwmDisable();
        if (inactive.isPwmEnabled()) {
            prepareHandoffTest();
            handoffState = "Release failed; re-home before retry";
            return;
        }
        next.setPosition(positionFor(next, handoffAngle));
        if (!next.isPwmEnabled()) next.setPwmEnable();
        if (!next.isPwmEnabled() || inactive.isPwmEnabled()) {
            prepareHandoffTest();
            handoffState = "PWM state unexpected; re-home before retry";
            return;
        }
        activeAxon = next;
        pendingAxon = null;
        handoffReleased = false;
        handoffState = "Driving " + axonName(next);
    }

    private void updateHeadingOnly(Telemetry telemetry) {
        headingReady = false;
        chassisRateDeg = 0.0;
        if (headingPinpoint == null) {
            telemetry.addData("Heading compensation", "CAMERA ONLY");
            return;
        }
        try {
            // Read a fresh status and angular velocity. X/Y are never used here.
            headingPinpoint.update();
            GoBildaPinpointDriver.DeviceStatus status = headingPinpoint.getDeviceStatus();
            telemetry.addData("Heading sensor", status);
            if (status != GoBildaPinpointDriver.DeviceStatus.READY) return;
            double heading = headingPinpoint.getHeading(AngleUnit.DEGREES);
            double rate = headingPinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
            if (!Double.isFinite(heading) || !Double.isFinite(rate)) return;
            chassisHeadingDeg = heading;
            chassisRateDeg = Range.clip(rate, -MAX_HEADING_RATE, MAX_HEADING_RATE);
            headingReady = true;
            telemetry.addData("Chassis heading / rate", "%.1f deg / %+.1f deg/s",
                    chassisHeadingDeg, chassisRateDeg);
        } catch (RuntimeException unavailable) {
            telemetry.addData("Heading compensation", "UNAVAILABLE - CAMERA ONLY");
        }
    }

    // The legal physical interval is fixed. A target in the rear ten-degree gap
    // stays at the current side's endpoint until a reachable bearing reappears.
    static double boundedTarget(double relative, double preferredSide) {
        double angle = AngleUnit.normalizeDegrees(relative);
        if (angle >= TEST_MIN_ANGLE && angle <= TEST_MAX_ANGLE) return angle;
        return preferredSide < 0.0 ? TEST_MIN_ANGLE : TEST_MAX_ANGLE;
    }

    private void cancelVisionWrap() {
        visionWrap = false;
        wrapDeadlineNs = 0L;
    }

    private static final double CAMERA_TOLERANCE = 1.0;
    private static final double TURN_RATE_PER_POWER = 340.0;
    private double turnRate;
    private double previousTurnRate;
    private double estimatedYaw;
    private double tagBearing;
    private long searchStart;
    private double frameId;
    private double lastFrameId = Double.NaN;
    private long bearingTime;
    private long cameraTime;
    private long frameAgeNs;
    private static final long MEMORY_NS = 4_000_000_000L;

    // Positive stick is clockwise. Estimate chassis rotation from the previous drive mix.
    public void updateCameraDrive(Telemetry telemetry, boolean track, int jog,
                                  double turn, double scale, double translation) {
        long now = System.nanoTime();
        double elapsed = (now - cameraTime) * 1e-9;
        if (cameraTime != 0 && elapsed <= 0.15) {
            estimatedYaw = AngleUnit.normalizeDegrees(estimatedYaw - previousTurnRate * elapsed);
        } else {
            bearingTime = 0;
            cancelVisionWrap();
        }
        cameraTime = now;
        turnRate = TURN_RATE_PER_POWER * scale * turn / Math.max(1.0, translation + Math.abs(turn));
        if (!track || jog != 0) {
            bearingTime = 0;
            searchStart = 0;
        }
        updateHandoffTest(telemetry, track, jog);
        if (track && jog == 0) {
            String phase = pendingAxon != null || handoffReleased ? "SERVO HANDOFF"
                    : visionWrap ? "UNWINDING" : bearingTime == 0 ? "NO LOCK"
                    : searchStart != 0 ? "SEARCHING" : "TRACKING / PREDICTING";
            telemetry.addData("Turn estimate / command cap (deg/s)", "%.0f / %.0f", turnRate, TRACK_RATE_DEG);
            telemetry.addData("Turn phase", phase);
            telemetry.addData("Loop interval (ms)", "%.1f", elapsed * 1000.0);
        }
        previousTurnRate = turnRate;
    }

    // Bearing is relative to the chassis orientation at test start, in degrees.
    private double cameraTarget(double error, long now, double dt) {
        if (Double.isFinite(error) && frameId != lastFrameId) {
            lastFrameId = frameId;
            searchStart = 0;
            bearingTime = now - frameAgeNs;
            tagBearing = AngleUnit.normalizeDegrees(estimatedYaw + handoffAngle + error);
        }
        if (bearingTime == 0 || now - bearingTime > MEMORY_NS) {
            cancelVisionWrap();
            return handoffAngle;
        }
        double relative = AngleUnit.normalizeDegrees(tagBearing - estimatedYaw + turnRate * dt);
        double target = boundedTarget(relative, visionWrap ? wrapDestination : handoffAngle);
        if (!visionWrap && Math.abs(target - handoffAngle) > 180.0) {
            visionWrap = true;
            wrapDeadlineNs = now + WRAP_TIMEOUT_NS;
        }
        if (visionWrap) {
            wrapDestination = target;
            if (now >= wrapDeadlineNs) {
                bearingTime = 0;
                cancelVisionWrap();
                return handoffAngle;
            }
            double remaining = target - handoffAngle;
            if (Math.abs(remaining) <= VISION_DEADBAND_DEG) cancelVisionWrap();
            return handoffAngle + Range.clip(remaining, -TRACK_RATE_DEG * dt, TRACK_RATE_DEG * dt);
        }
        if (!Double.isFinite(error)) {
            if (Math.abs(turnRate) > 10.0 || Math.abs(relative) > TEST_MAX_ANGLE) {
                searchStart = 0;
                return target;
            }
            if (searchStart == 0 && Math.abs(target - handoffAngle) <= 4.0) searchStart = now;
            if (searchStart == 0) return target;
            // One bounded sweep around the predicted bearing, then return to center.
            double travel = Math.max(0.0, (now - searchStart) * 1e-9 - 0.2) * 95.0;
            double offset = travel < 70 ? travel : travel < 210 ? 140 - travel : Math.min(0, travel - 280);
            return Range.clip(target + offset, TEST_MIN_ANGLE, TEST_MAX_ANGLE);
        }
        if (Math.abs(relative) > TEST_MAX_ANGLE) return target;
        double correction = Math.abs(error) <= CAMERA_TOLERANCE ? 0.0 : 6.0 * error;
        return Range.clip(handoffAngle + (turnRate + correction) * dt, TEST_MIN_ANGLE, TEST_MAX_ANGLE);
    }

    public void updateHandoffTest(Telemetry telemetry, boolean track, int jog) {
        long now = System.nanoTime();
        double dt = lastHandoffNs == 0 ? 0.0
                : Range.clip((now - lastHandoffNs) * 1e-9, 0.0, 0.05);
        lastHandoffNs = now;
        GoBildaPinpointDriver.DeviceStatus poseStatus = null;
        double requested = handoffAngle;
        boolean motionRequested = false;
        boolean targetReachable = true;
        boolean hasVisualTarget = false;
        String aimStatus = "IDLE / JOG";

        if (pinpoint != null) {
            pinpoint.update();
            poseStatus = pinpoint.getDeviceStatus();
            telemetry.addData("Pinpoint", poseStatus);
        }

        if (pinpoint == null) updateHeadingOnly(telemetry);
        if (!track || jog != 0) {
            cancelVisionWrap();
            lastVisualHeadingNs = 0;
        }
        if (!headingReady) lastVisualHeadingNs = 0;

        if (jog != 0) {
            requested = Range.clip(handoffAngle + jog * TEST_RATE_DEG * dt,
                    TEST_MIN_ANGLE, TEST_MAX_ANGLE);
            motionRequested = true;
        } else if (pinpoint == null && headingPinpoint == null) {
            if (track && pendingAxon != null) {
                motionRequested = true;
                aimStatus = "SERVO HANDOFF";
            } else if (track && activeAxon == null) {
                aimStatus = "HOME TURRET FIRST";
            } else if (track) {
                double error = readLimelightAimError(telemetry);
                hasVisualTarget = Double.isFinite(error);
                requested = cameraTarget(error, now, dt);
                motionRequested = Math.abs(requested - handoffAngle) > 1e-6;
                aimStatus = visionWrap ? "UNWINDING" : bearingTime == 0 ? "SEARCH MANUALLY"
                        : !hasVisualTarget ? "PREDICTING FROM LAST TAG"
                        : Math.abs(error) <= CAMERA_TOLERANCE ? "ALIGNED" : "TRACKING";
                if (bearingTime != 0) {
                    telemetry.addData("Last tag bearing / age", "%.1f deg / %.0f ms",
                            tagBearing, (now - bearingTime) / 1e6);
                }
            }
        } else if (pinpoint == null) {
            if (visionWrap && (!headingReady || now >= wrapDeadlineNs)) {
                cancelVisionWrap();
                aimStatus = "WRAP CANCELLED - REACQUIRE TAG";
            } else if (track && visionWrap) {
                // Keep the last confirmed field bearing only while unwinding.
                // The heading sensor compensates for chassis rotation while the tag is out of view.
                double relative = AngleUnit.normalizeDegrees(wrapFieldBearing - chassisHeadingDeg);
                wrapDestination = boundedTarget(relative, wrapDestination);
                double remaining = wrapDestination - handoffAngle;
                if (Math.abs(remaining) <= VISION_DEADBAND_DEG && pendingAxon == null) {
                    cancelVisionWrap();
                    aimStatus = "WRAP DONE - REACQUIRE TAG";
                } else {
                    requested = handoffAngle + Range.clip(remaining,
                            -WRAP_RATE_DEG * dt, WRAP_RATE_DEG * dt);
                    motionRequested = true;
                    aimStatus = "UNWINDING THROUGH SAFE SWEEP";
                }
                telemetry.addData("Wrap target / remaining", "%.1f / %+.1f deg",
                        wrapDestination, remaining);
            } else if (track && activeAxon != null && pendingAxon == null) {
                double error = readLimelightAimError(telemetry);
                hasVisualTarget = Double.isFinite(error);
                if (hasVisualTarget) {
                    if (headingReady) lastVisualHeadingNs = now;
                    double relative = AngleUnit.normalizeDegrees(handoffAngle + error);
                    targetReachable = relative >= TEST_MIN_ANGLE && relative <= TEST_MAX_ANGLE;
                    double legalTarget = boundedTarget(relative, handoffAngle);
                    boolean needsUnwind = targetReachable
                            && Math.abs(legalTarget - handoffAngle) > 180.0;
                    if (needsUnwind && headingReady) {
                        visionWrap = true;
                        wrapFieldBearing = AngleUnit.normalizeDegrees(chassisHeadingDeg + relative);
                        wrapDestination = legalTarget;
                        wrapDeadlineNs = now + WRAP_TIMEOUT_NS;
                        requested = handoffAngle + Range.clip(wrapDestination - handoffAngle,
                                -WRAP_RATE_DEG * dt, WRAP_RATE_DEG * dt);
                        motionRequested = true;
                        aimStatus = "STARTING SAFE UNWIND";
                    } else if (needsUnwind) {
                        aimStatus = "REAR GAP - HEADING NEEDED TO UNWIND";
                    } else if (!targetReachable) {
                        requested = legalTarget;
                        motionRequested = Math.abs(requested - handoffAngle) > 1e-6;
                        aimStatus = "REAR GAP - HOLDING SAFE ENDPOINT";
                    } else {
                        // Vision supplies the aiming error. Positive chassis rotation is
                        // countered with negative turret rate, even inside the vision deadband.
                        double correction = Math.abs(error) <= VISION_DEADBAND_DEG
                                ? 0.0 : VISION_KP * error;
                        double feedforward = headingReady ? -chassisRateDeg : 0.0;
                        double rate = Range.clip(correction + feedforward, -TRACK_RATE_DEG, TRACK_RATE_DEG);
                        telemetry.addData("Heading feedforward", "%+.1f deg/s", feedforward);
                        telemetry.addData("Vision requested speed", "%+.1f deg/s", rate);
                        double next = handoffAngle + rate * dt;
                        requested = Range.clip(next, TEST_MIN_ANGLE, TEST_MAX_ANGLE);
                        motionRequested = Math.abs(requested - handoffAngle) > 1e-6;
                        targetReachable = Math.abs(requested - next) < 1e-6;
                        aimStatus = !targetReachable ? "ANGLE LIMIT" :
                                Math.abs(error) <= VISION_DEADBAND_DEG ? "CAMERA ALIGNED" : "TRACKING LIMELIGHT";
                    }
                } else if (headingReady && lastVisualHeadingNs != 0
                        && now - lastVisualHeadingNs <= HEADING_HOLD_NS) {
                    // Briefly compensate chassis rotation while the last target is occluded.
                    requested = Range.clip(handoffAngle - chassisRateDeg * dt,
                            TEST_MIN_ANGLE, TEST_MAX_ANGLE);
                    motionRequested = Math.abs(requested - handoffAngle) > 1e-6;
                    aimStatus = "PINPOINT HOLD - REACQUIRE TAG";
                } else {
                    aimStatus = "WAITING FOR RED APRILTAGS";
                }
            } else if (track && pendingAxon != null) {
                motionRequested = true;
                aimStatus = "HANDOFF";
            } else if (track) {
                aimStatus = "HOME TURRET FIRST";
            }
        } else {
            double poseAngle = Double.NaN;
            double headingRate = 0.0;
            if (poseStatus == GoBildaPinpointDriver.DeviceStatus.READY) {
                Pose2D pose = pinpoint.getPosition();
                double x = pose.getX(DistanceUnit.INCH);
                double y = pose.getY(DistanceUnit.INCH);
                double heading = pose.getHeading(AngleUnit.DEGREES);
                poseAngle = AngleUnit.normalizeDegrees(calculateFieldBearing(x, y, heading) - heading);
                headingRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                if (!Double.isFinite(headingRate)) headingRate = 0.0;
                telemetry.addData("Pinpoint X / Y / heading", "%.2f / %.2f / %.1f", x, y, heading);
                telemetry.addData("Pinpoint target angle", "%.1f", poseAngle);
            }
            if (track && pendingAxon != null) {
                motionRequested = true;
                aimStatus = "HANDOFF";
            } else if (track && activeAxon != null) {
                double error = readLimelightAimError(telemetry);
                hasVisualTarget = Double.isFinite(error);
                // During a long unwind, delayed camera frames still show the old endpoint.
                // Follow the live field bearing until the turret is close enough to reacquire.
                double targetAngle = hasVisualTarget
                        ? AngleUnit.normalizeDegrees(handoffAngle + error) : poseAngle;
                if (visionWrap && now >= wrapDeadlineNs) {
                    prepareHandoffTest();
                    aimStatus = "UNWIND TIMEOUT - REHOME";
                } else if (Double.isFinite(targetAngle) || visionWrap) {
                    if (visionWrap && Double.isFinite(poseAngle)) targetAngle = poseAngle;
                    targetReachable = targetAngle >= TEST_MIN_ANGLE && targetAngle <= TEST_MAX_ANGLE;
                    double legalTarget = boundedTarget(targetAngle, visionWrap ? wrapDestination : handoffAngle);
                    if (!visionWrap && targetReachable && Math.abs(legalTarget - handoffAngle) > 180.0
                            && Double.isFinite(poseAngle) && Math.abs(poseAngle) <= TEST_MAX_ANGLE
                            && Math.abs(poseAngle - handoffAngle) > 180.0) {
                        visionWrap = true;
                        wrapDestination = legalTarget;
                        wrapDeadlineNs = now + WRAP_TIMEOUT_NS;
                    }
                    if (visionWrap) {
                        hasVisualTarget = false;
                        if (Double.isFinite(poseAngle)) {
                            wrapDestination = boundedTarget(poseAngle, wrapDestination);
                            double remaining = wrapDestination - handoffAngle;
                            requested = handoffAngle + Range.clip(remaining,
                                    -WRAP_RATE_DEG * dt, WRAP_RATE_DEG * dt);
                            aimStatus = "UNWINDING - PINPOINT";
                            if (Math.abs(remaining) <= VISION_DEADBAND_DEG) cancelVisionWrap();
                        } else {
                            aimStatus = "UNWIND PAUSED - CHECK PINPOINT";
                        }
                    } else if (hasVisualTarget && targetReachable) {
                        double correction = Math.abs(error) <= VISION_DEADBAND_DEG ? 0.0 : VISION_KP * error;
                        double rate = Range.clip(correction - headingRate, -TRACK_RATE_DEG, TRACK_RATE_DEG);
                        requested = Range.clip(handoffAngle + rate * dt, TEST_MIN_ANGLE, TEST_MAX_ANGLE);
                        aimStatus = "TRACKING LIMELIGHT";
                    } else {
                        requested = legalTarget;
                        aimStatus = targetReachable ? "TRACKING PINPOINT POSE" : "ANGLE LIMIT";
                    }
                    motionRequested = Math.abs(requested - handoffAngle) > 1e-6;
                } else {
                    aimStatus = "WAITING FOR VALID POSE OR TAG";
                }
            } else if (track) {
                aimStatus = "HOME TURRET FIRST";
            }
        }
        if (handoffReleased) {
            // Having started a break-before-make transfer, finish it at the stationary
            // angle even if the driver releases A. B cancels and requires re-homing.
            if (turretServo.isPwmEnabled() || secondTurretServo.isPwmEnabled()) {
                prepareHandoffTest();
                handoffState = "PWM turned on during release. Re-home";
            } else if (now >= handoffReadyNs) {
                selectAxon(pendingAxon);
                ignoreUntilNs = now + 850_000_000L;
            }
        } else if (activeAxon != null) {
            if (!activeAxon.isPwmEnabled() || otherAxon(activeAxon).isPwmEnabled()) {
                prepareHandoffTest();
                handoffState = "Unexpected PWM state. Re-home";
            } else if (pendingAxon != null) {
                if (!motionRequested) {
                    pendingAxon = null;
                    handoffState = "Holding " + axonName(activeAxon);
                } else if (now >= handoffReadyNs) {
                    // Release the outgoing channel before allowing the other channel to drive.
                    activeAxon.setPwmDisable();
                    if (activeAxon.isPwmEnabled()) {
                        prepareHandoffTest();
                        handoffState = "Release failed. Re-home";
                    } else {
                        activeAxon = null;
                        handoffReleased = true;
                        handoffReadyNs = now + PWM_RELEASE_NS;
                        handoffState = "Released; switching to " + axonName(pendingAxon);
                    }
                }
            } else if (motionRequested) {
                double rate = jog != 0 ? TEST_RATE_DEG : TRACK_RATE_DEG;
                double step = Range.clip(requested - handoffAngle, -rate * dt, rate * dt);
                double nextAngle = handoffAngle + step;
                if (Math.abs(step) > 1e-6) {
                    double oldPosition = positionFor(activeAxon, handoffAngle);
                    double newPosition = positionFor(activeAxon, nextAngle);
                    if (withinHandoffRange(activeAxon, nextAngle)
                            && Math.abs(newPosition - oldPosition) < 0.1) {
                        activeAxon.setPosition(newPosition);
                        handoffAngle = nextAngle;
                        handoffState = "Driving " + axonName(activeAxon);
                        ignoreUntilNs = now + 350_000_000L;
                    } else {
                        pendingAxon = otherAxon(activeAxon);
                        if (withinHandoffRange(pendingAxon, handoffAngle)
                                && withinHandoffRange(pendingAxon, nextAngle)) {
                            handoffReadyNs = now + HANDOFF_SETTLE_NS;
                            handoffState = "Automatic transfer to " + axonName(pendingAxon);
                        } else {
                            prepareHandoffTest();
                            handoffState = "No overlapping safe transfer position";
                        }
                    }
                }
            }
        }

        telemetry.addData("Aim source", pinpoint != null ? (hasVisualTarget ? "LIMELIGHT" : "PINPOINT POSE") :
                headingReady ? "LIMELIGHT + HEADING" : "LIMELIGHT ONLY");
        telemetry.addData("Auto aim", aimStatus);
        telemetry.addData("Turret mechanical limits", "%.0f to %.0f deg", TEST_MIN_ANGLE, TEST_MAX_ANGLE);
        if (activeAxon == null || pendingAxon != null) {
            check.clear(pendingAxon != null ? "HANDOFF" : "NOT HOMED");
        } else if (pinpoint == null) {
            // Camera-only mode reports the visible target and image alignment.
            // The field-pose advisory check is used only in the Pinpoint mode.
            check.clear(visionWrap ? aimStatus : hasVisualTarget ? aimStatus : "NO FRESH CAMERA TARGET");
        } else if (track && !targetReachable) {
            check.clear("ANGLE LIMIT");
        } else if (poseStatus == GoBildaPinpointDriver.DeviceStatus.READY) {
            Pose2D pose = pinpoint.getPosition();
            updateVision(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
                    pose.getHeading(AngleUnit.DEGREES), now, telemetry);
        } else {
            check.clear("PINPOINT UNAVAILABLE");
        }
        telemetry.addData("Handoff", handoffState);
        telemetry.addData("Active Axon", axonName(activeAxon));
        telemetry.addData("Requested / commanded angle", "%.1f / %.1f", requested, handoffAngle);
        telemetry.addData("TR / TL target", "%.4f / %.4f",
                positionFor(turretServo, handoffAngle), positionFor(secondTurretServo, handoffAngle));
        telemetry.addData("TR / TL PWM", "%s / %s",
                turretServo.isPwmEnabled(), secondTurretServo.isPwmEnabled());
        telemetry.addData("Limelight P1", check.status(now));
        telemetry.addLine("Automatic handoff. Press B to release both channels.");
        telemetry.addLine("Commanded angle is an estimate; confirm physical aim independently.");
    }

    /**
     * Camera-only aim at the center of a visible red AprilTag cluster.
     * When only one tag is usable, aim at that tag and explicitly report the fallback.
     */
    private double readLimelightAimError(Telemetry telemetry) {
        if (limelight == null) {
            telemetry.addData("Camera status", "limelight hardware missing");
            return Double.NaN;
        }
        if (!cameraRunning) {
            telemetry.addData("Camera status", "camera start failed");
            return Double.NaN;
        }
        LLResult frame;
        try {
            frame = limelight.getLatestResult();
        } catch (RuntimeException unavailable) {
            telemetry.addData("Camera status", "read failed");
            return Double.NaN;
        }
        if (frame == null) {
            telemetry.addData("Camera status", "no frames received");
            return Double.NaN;
        }
        telemetry.addData("Actual camera pipeline", frame.getPipelineIndex());
        telemetry.addData("Camera frame age (ms)", frame.getStaleness());
        if (frame.getPipelineIndex() != M3TagCheck.PIPELINE) {
            telemetry.addData("Camera status", "wrong pipeline (expected 1)");
            return Double.NaN;
        }
        if (frame.getStaleness() < 0 || frame.getStaleness() > 150) {
            telemetry.addData("Camera status", "stale frame");
            return Double.NaN;
        }
        if (!frame.isValid()) {
            telemetry.addData("Camera status", "no valid target");
            return Double.NaN;
        }

        // Select the red cluster with the most valid distinct tags; never combine the
        // two opposite-facing clusters into a single center estimate.
        LLResultTypes.FiducialResult[] red = new LLResultTypes.FiducialResult[8];
        for (LLResultTypes.FiducialResult tag : frame.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id >= 30 && id <= 37 && tag.getTargetArea() > 0
                    && (red[id - 30] == null || tag.getTargetArea() > red[id - 30].getTargetArea())) {
                red[id - 30] = tag;
            }
        }
        int firstCount = 0, secondCount = 0;
        for (int i = 0; i < 4; i++) {
            if (red[i] != null) firstCount++;
            if (red[i + 4] != null) secondCount++;
        }
        telemetry.addData("Red tags visible (30-33 / 34-37)", "%d / %d", firstCount, secondCount);
        int begin = secondCount > firstCount ? 4 : 0;

        Position low = null, high = null;
        double lowOffset = Double.POSITIVE_INFINITY, highOffset = Double.NEGATIVE_INFINITY;
        LLResultTypes.FiducialResult best = null;
        for (int i = begin; i < begin + 4; i++) {
            LLResultTypes.FiducialResult tag = red[i];
            if (tag == null) continue;
            // Prefer the inner tags if the cluster center cannot be reconstructed.
            if (best == null || Math.abs(TAG_X_MM[i]) < Math.abs(TAG_X_MM[best.getFiducialId() - 30])) {
                best = tag;
            }
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null || pose.getPosition() == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.METER);
            if (!Double.isFinite(p.x) || !Double.isFinite(p.y) || !(p.z > 0.05 && p.z < 6.0)) continue;
            double offset = TAG_X_MM[i];
            if (offset < lowOffset) { lowOffset = offset; low = p; }
            if (offset > highOffset) { highOffset = offset; high = p; }
        }

        double error;
        if (low != null && high != null && highOffset > lowOffset) {
            // Interpolate the physical cluster center at signed tag offset zero.
            double weight = -lowOffset / (highOffset - lowOffset);
            double x = low.x + weight * (high.x - low.x);
            double y = low.y + weight * (high.y - low.y);
            double z = low.z + weight * (high.z - low.z);
            double pitch = Math.toRadians(CAMERA_PITCH_DEG);
            double yaw = Math.toRadians(CAMERA_YAW_LEFT_DEG);
            double levelForward = z * Math.cos(pitch) + y * Math.sin(pitch);
            double forward = CAMERA_FORWARD_M + levelForward * Math.cos(yaw) + x * Math.sin(yaw);
            double left = CAMERA_LEFT_M + levelForward * Math.sin(yaw) - x * Math.cos(yaw);
            if (!(forward > 0.05)) return Double.NaN;
            error = Math.toDegrees(Math.atan2(left, forward));
            telemetry.addData("Vision target", "RED cluster center (%d-%d)", 30 + begin, 33 + begin);
        } else if (best != null) {
            error = -best.getTargetXDegrees() + CAMERA_YAW_LEFT_DEG;
            telemetry.addData("Vision target", "Single red tag %d", best.getFiducialId());
        } else {
            return Double.NaN;
        }
        frameId = frame.getTimestamp();
        frameAgeNs = frame.getStaleness() * 1_000_000L;
        telemetry.addData("Vision error (left +)", "%+.2f deg", error);
        telemetry.addData("Frame age", "%d ms", frame.getStaleness());
        return error;
    }

    public void stop() {
        if (handoffTest) prepareHandoffTest();
        check.clear("STOPPED");
        if (cameraRunning) {
            limelight.stop();
            cameraRunning = false;
        }
        previousPoseTimeNs = 0;
    }

    private double calculateChassisAimAngle(double x, double y, double heading) {
        // Convert the live field bearing into a chassis-relative angle.
        double fieldBearing = calculateFieldBearing(x, y, heading);
        double chassisAngle = fieldBearing - heading + aimTrimDegrees;

        // Select the equivalent angle inside the servo's mechanical sweep.
        double sweepCenter = (MIN_CHASSIS_ANGLE + MAX_CHASSIS_ANGLE) / 2.0;
        double centered = sweepCenter + AngleUnit.normalizeDegrees(chassisAngle - sweepCenter);
        // If the shared sweep exceeds 360 degrees, prefer the nearest reachable equivalent.
        if (SWEEP_DEG < 360.0 - 1e-9 || lastServoPosition < 0.0) return centered;
        double current = MIN_CHASSIS_ANGLE + lastServoPosition * SWEEP_DEG;
        double turns = Math.rint((current - centered) / 360.0);
        turns = Range.clip(turns, Math.ceil((MIN_CHASSIS_ANGLE - centered) / 360.0),
                Math.floor((MAX_CHASSIS_ANGLE - centered) / 360.0));
        return centered + 360.0 * turns;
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
        return Range.clip((limitedAngle - MIN_CHASSIS_ANGLE) / SWEEP_DEG, 0.0, 1.0);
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
            double angle = MIN_CHASSIS_ANGLE + position * SWEEP_DEG;
            turretServo.setPosition(Range.clip(FIRST_FORWARD + angle / FIRST_TRAVEL_DEG,
                    FIRST_MIN, FIRST_MAX));
            secondTurretServo.setPosition(Range.clip(SECOND_FORWARD + angle / SECOND_TRAVEL_DEG,
                    SECOND_MIN, SECOND_MAX));

            lastServoPosition = position;
        }
    }
}















