package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.components.DriveSystemV2;
import org.firstinspires.ftc.teamcode.config.RoboInit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

@TeleOp(name = "M3 Pinpoint Drive Check", group = "Meet 3 Diagnostics")
public class M3BioBuzzCheck extends LinearOpMode {

    private static final String PINPOINT_NAME = "pinpoint";
    private static final double STRAFE_POD_X_IN = 2.5;
    private static final double FORWARD_POD_Y_IN = -4.75;

    @Override
    public void runOpMode() {
        RoboInit robot = new RoboInit(hardwareMap);
        DriveSystemV2 drive = new DriveSystemV2(robot);
        GoBildaPinpointDriver pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, PINPOINT_NAME);

        drive.stop();

        pinpoint.setOffsets(STRAFE_POD_X_IN, FORWARD_POD_Y_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        telemetry.addLine("MEET 3 - PINPOINT DIAGNOSTIC");
        telemetry.addLine("No turret servo movement is commanded.");
        telemetry.addData("Pinpoint device", pinpoint.getDeviceStatus());
        telemetry.addLine("Left stick: forward/strafe | Right stick X: turn");
        telemetry.addLine("Press A to reset pose.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            drive.stop();
            return;
        }

        boolean lastA = false;

        try {
            while (opModeIsActive()) {
                drive.drive(
                        -gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        gamepad1.right_stick_x,
                        gamepad1.right_trigger,
                        gamepad1.left_trigger);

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
                    telemetry.addLine("Pinpoint is not READY. Check I2C, power, and pod wiring.");
                }

                telemetry.addLine("Move robot slowly to test X/Y/heading.");
                telemetry.update();
                sleep(20);
            }
        } finally {
            drive.stop();
        }
    }
}