package org.firstinspires.ftc.teamcode.localization;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

@Disabled
@TeleOp(name = "Sensor: GoBilda Pinpoint", group = "Sensor")
public class SensorGoBildaPinpoint extends OpMode {

    private GoBildaPinpointDriver pinpoint;
    private boolean lastA;

    private static final double STRAFE_POD_X_IN = 2.5;
    private static final double FORWARD_POD_Y_IN = -4.75;

    @Override
    public void init() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.setOffsets(STRAFE_POD_X_IN, FORWARD_POD_Y_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();
    }

    @Override
    public void loop() {
        if (gamepad1.a && !lastA) {
            pinpoint.setPosition(new Pose2D(
                    DistanceUnit.INCH, 0.0, 0.0,
                    AngleUnit.DEGREES, 0.0));
        }
        lastA = gamepad1.a;

        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        telemetry.addData("Pinpoint status", status);

        if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
            Pose2D pose = pinpoint.getPosition();
            telemetry.addData("X (in)", "%.3f", pose.getX(DistanceUnit.INCH));
            telemetry.addData("Y (in)", "%.3f", pose.getY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", "%.2f", pose.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Heading rate (deg/s)", "%.2f",
                    pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        } else {
            telemetry.addLine("Pinpoint not READY - inspect power, I2C, and encoder connections.");
        }

        telemetry.addLine("Move robot by hand to test odometry.");
        telemetry.addLine("Press A to reset X/Y/heading to zero.");
    }
}