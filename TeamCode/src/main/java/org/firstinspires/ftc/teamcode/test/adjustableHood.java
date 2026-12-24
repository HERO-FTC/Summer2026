package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@Disabled
@TeleOp(name = "adjustableHood")
public class adjustableHood extends LinearOpMode {
    private static final String FLYWHEEL_NAME = "outtake";
    private static final String LEFT_SERVO_NAME = "leftServo";
    private static final String RIGHT_SERVO_NAME = "rightServo";

    private static final double LEFT_EXPANDED = Double.NaN;
    private static final double LEFT_COMPRESSED = Double.NaN;
    private static final double RIGHT_EXPANDED = Double.NaN;
    private static final double RIGHT_COMPRESSED = Double.NaN;

    private static final double TARGET_RPM = 6000 * 0.455;
    private static final double TICKS_PER_REVOLUTION = 28.0;
    private static final int CONFIRMATION_COUNT = 2;

    private enum BallColor {
        UNKNOWN, RED, BLUE, YELLOW
    }

    @Override
    public void runOpMode() {
        if (!validPosition(LEFT_EXPANDED) || !validPosition(LEFT_COMPRESSED)
                || !validPosition(RIGHT_EXPANDED) || !validPosition(RIGHT_COMPRESSED)) {
//            telemetry.addLine("Set all four servo positions to values from 0.0 to 1.0.");
//            telemetry.update();
            waitForStart();
            return;
        }

        ColorSensor colorSensor = hardwareMap.get(ColorSensor.class, "colorSensor");
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        Servo leftServo = hardwareMap.get(Servo.class, LEFT_SERVO_NAME);
        Servo rightServo = hardwareMap.get(Servo.class, RIGHT_SERVO_NAME);

        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setVelocity(0);

        BallColor candidateColor = BallColor.UNKNOWN;
        BallColor confirmedColor = BallColor.UNKNOWN;
        int candidateCount = 0;
        boolean flywheelRunning = false;
//
//        telemetry.addLine("Press gamepad 1 A to toggle the flywheel.");
//        telemetry.update();
//        waitForStart();

        boolean previousA = gamepad1.a;
        try {
            while (opModeIsActive()) {
                boolean aPressed = gamepad1.a;
                if (aPressed && !previousA) {
                    flywheelRunning = !flywheelRunning;
                    flywheel.setVelocity(flywheelRunning
                            ? TARGET_RPM * TICKS_PER_REVOLUTION / 60.0
                            : 0);
                }
                previousA = aPressed;

                int red = colorSensor.red();
                int green = colorSensor.green();
                int blue = colorSensor.blue();
                BallColor detectedColor = detectColor(red, green, blue);

                if (detectedColor == BallColor.UNKNOWN) {
                    candidateColor = BallColor.UNKNOWN;
                    candidateCount = 0;
                } else {
                    if (detectedColor != candidateColor) {
                        candidateColor = detectedColor;
                        candidateCount = 1;
                    } else if (candidateCount < CONFIRMATION_COUNT) {
                        candidateCount++;
                    }

                    if (candidateCount == CONFIRMATION_COUNT
                            && candidateColor != confirmedColor) {
                        confirmedColor = candidateColor;
                        boolean compress = confirmedColor == BallColor.YELLOW;
                        leftServo.setPosition(compress ? LEFT_COMPRESSED : LEFT_EXPANDED);
                        rightServo.setPosition(compress ? RIGHT_COMPRESSED : RIGHT_EXPANDED);
                    }
                }

                telemetry.addData("RGB", "%d / %d / %d", red, green, blue);
                telemetry.addData("Detected", detectedColor);
                telemetry.addData("Last confirmed", confirmedColor);
                telemetry.addData("Flywheel", flywheelRunning ? "On" : "Off");
                telemetry.addData("Flywheel RPM", "%.0f",
                        flywheel.getVelocity() * 60.0 / TICKS_PER_REVOLUTION);
                telemetry.update();
                idle();
            }
        } finally {
            flywheel.setVelocity(0);
        }
    }

    private static BallColor detectColor(int red, int green, int blue) {
        if (red > green * 1.3 && red > blue * 1.3) {
            return BallColor.RED;
        }
        if (blue > red * 1.3 && blue > green * 1.3) {
            return BallColor.BLUE;
        }
        if (red > 0 && green > 0 && red > blue * 1.5 && green > blue * 1.5) {
            return BallColor.YELLOW;
        }
        return BallColor.UNKNOWN;
    }

    private static boolean validPosition(double position) {
        return position >= 0.0 && position <= 1.0;
    }
}