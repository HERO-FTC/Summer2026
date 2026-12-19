package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Disabled
@TeleOp(name = "Motor Test Inc")
public class MotorTestInc extends LinearOpMode {

    private static final double MIN_VELOCITY = 0.0;
    private static final double MAX_VELOCITY = 6000.0;
    private static final double VELOCITY_STEP = 50.0;

    @Override
    public void runOpMode() {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, "outtake");
        motor.setPower(0);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        double targetVelocity = 0.0;
        double savedLowVelocity = MIN_VELOCITY;
        double savedHighVelocity = MAX_VELOCITY;

        telemetry.addLine("D-pad left/right: Decrease/increase speed");
        telemetry.addLine("A/B: Save low/high speed preset");
        telemetry.addLine("X/Y: Recall low/high speed preset");
        telemetry.addLine("Start: Stop motor");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                if (gamepad1.dpad_right) {
                    targetVelocity += VELOCITY_STEP;
                } else if (gamepad1.dpad_left) {
                    targetVelocity -= VELOCITY_STEP;
                }

                targetVelocity = Math.max(
                        MIN_VELOCITY, Math.min(MAX_VELOCITY, targetVelocity));

                if (gamepad1.a) {
                    savedLowVelocity = targetVelocity;
                }
                if (gamepad1.b) {
                    savedHighVelocity = targetVelocity;
                }

                if (gamepad1.start) {
                    targetVelocity = 0.0;
                } else if (gamepad1.x) {
                    targetVelocity = savedLowVelocity;
                } else if (gamepad1.y) {
                    targetVelocity = savedHighVelocity;
                }

                motor.setVelocity(targetVelocity);

                telemetry.addData("Target (ticks/sec)", "%.0f", targetVelocity);
                telemetry.addData("Actual (ticks/sec)", "%.0f", motor.getVelocity());
                telemetry.addData("Low preset (ticks/sec)", "%.0f", savedLowVelocity);
                telemetry.addData("High preset (ticks/sec)", "%.0f", savedHighVelocity);
                telemetry.update();

                sleep(100);
            }
        } finally {
            motor.setPower(0);
        }
    }
}