package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.DriveSystemV2;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.components.M2TurretAutoAim;
import org.firstinspires.ftc.teamcode.config.RoboInit;

@TeleOp(name = "-BioBuzzTeleOpNEW", group = "Competition")
public class MainTeleOp11_20 extends LinearOpMode {

    @Override
    public void runOpMode() {

        RoboInit robot = new RoboInit(hardwareMap);

        DriveSystemV2 drive = new DriveSystemV2(robot);
        IntakeSubsystemV2 intake = new IntakeSubsystemV2(robot, hardwareMap);
        ShooterTurretSubsystemV2 shooter =
                new ShooterTurretSubsystemV2(robot);

        M2TurretAutoAim turret = new M2TurretAutoAim(hardwareMap);

        boolean intakeRunning = false;
        boolean outtakeRunning = false;
        boolean brakeEngaged = false;
        boolean intakeReversed = false;

        boolean previousA = false;
        boolean previousX = false;
        boolean previousY = false;
        boolean previousRB = false;
        boolean previousSpeedUp = false;
        boolean previousSpeedDown = false;

        boolean previousDpadUp = false;
        long previousTrimTimeNs = System.nanoTime();
        boolean previousDpadDown = false;
        boolean previousDpadRight = false;

        boolean previousFlowerDown = false;

        shooter.setStopper(false);
        shooter.flowerServoUp();

        telemetry.addLine("BioBuzz TeleOp Initialized");
        telemetry.addLine("Stopper: CLOSED");
        telemetry.addLine("Gamepad 2: Cross intake, Square outtake, Triangle reverse");
        telemetry.addLine("Gamepad 1 D-Pad UP: Toggle turret auto aim");
        telemetry.addLine("Gamepad 2 Hold Right Stick LEFT/RIGHT to trim aim");
        telemetry.addLine("Gamepad 1 D-Pad DOWN: Reset to (0, 0)");
        telemetry.addLine("Gamepad 1 D-Pad RIGHT: Reset to (0, 72)");
        telemetry.update();

        while (opModeInInit()) {
            long nowNs = System.nanoTime();
            double elapsed = Math.min((nowNs - previousTrimTimeNs) * 1e-9, 0.05);
            previousTrimTimeNs = nowNs;
            telemetry.addLine("GP2 Cross/A intake, Square/X outtake, Triangle/Y reverse intake");
            turret.adjustStartupAim(gamepad2.right_stick_x, elapsed, telemetry);
            telemetry.addLine("GP2 right stick aligns to goal. START saves alignment.");
            telemetry.update();
            idle();
        }

        waitForStart();
        if (isStopRequested()) return;
        turret.start();

        try {
            while (opModeIsActive()) {

                double forward = -gamepad1.left_stick_y;
                double strafe = gamepad1.left_stick_x;
                double turn = gamepad1.right_stick_x;

                drive.drive(
                        forward,
                        strafe,
                        turn,
                        gamepad1.right_trigger,
                        gamepad1.left_trigger
                );

                if ((gamepad2.cross || gamepad2.a) && !previousA) {
                    intakeRunning = !intakeRunning || intakeReversed;
                    intakeReversed = false;
                }

                if ((gamepad2.square || gamepad2.x) && !previousX) {
                    outtakeRunning = !outtakeRunning;
                }

                if ((gamepad2.triangle || gamepad2.y) && !previousY) {
                    intakeReversed = !intakeReversed;
                    intakeRunning = intakeReversed;
                }

                if (gamepad1.dpad_up && !previousDpadUp) {
                    turret.setEnabled(!turret.isEnabled());
                }

                long nowNs = System.nanoTime();
                double trimSeconds = Math.min((nowNs - previousTrimTimeNs) * 1e-9, 0.05);
                previousTrimTimeNs = nowNs;

                if (turret.isEnabled()) {
                    if (gamepad1.dpad_down && !previousDpadDown) {
                        turret.resetPosition(0.0, 0.0);
                    } else if (gamepad1.dpad_right && !previousDpadRight) {
                        turret.resetPosition(0.0, 72.0);
                    }

                    turret.adjustAimTrim(gamepad2.right_stick_x, trimSeconds);
                }

                previousDpadUp = gamepad1.dpad_up;

                if (gamepad2.right_bumper && !previousRB) {
                    brakeEngaged = !brakeEngaged;
                }

                boolean flowerDown = gamepad2.right_trigger > 0.2;
                boolean stopperOpen = gamepad2.left_trigger > 0.2;

                if (flowerDown != previousFlowerDown) {
                    if (flowerDown) {
                        shooter.flowerServoDown();
                    } else {
                        shooter.flowerServoUp();
                    }

                    previousFlowerDown = flowerDown;
                }

                previousA = (gamepad2.cross || gamepad2.a);
                previousX = (gamepad2.square || gamepad2.x);
                previousY = (gamepad2.triangle || gamepad2.y);
                previousRB = gamepad2.right_bumper;

                previousDpadDown = gamepad1.dpad_down;
                previousDpadRight = gamepad1.dpad_right;


                double intakePower = intakeRunning ? (intakeReversed ? -1.0 : 1.0) : 0.0;
                intake.run(intakePower);

                boolean speedUp = gamepad1.right_bumper;
                boolean speedDown = gamepad1.left_bumper;
                int step = (speedUp && !previousSpeedUp ? 1 : 0)
                        - (speedDown && !previousSpeedDown ? 1 : 0);
                shooter.adjustSpeed(step);
                previousSpeedUp = speedUp;
                previousSpeedDown = speedDown;

                if (outtakeRunning) {
                    shooter.startFlywheel();
                } else {
                    shooter.stopFlywheel();
                }

                shooter.setBrake(brakeEngaged);
                shooter.setStopper(stopperOpen);
                intake.updateIntake2(stopperOpen, intakePower);

                turret.update(telemetry);

                telemetry.addData(
                        "Intake",
                        intakeRunning ?
                                (intakeReversed ? "REVERSE" : "ON") :
                                "OFF"
                );

                telemetry.addData("Outtake", outtakeRunning ? "ON" : "OFF");
                telemetry.addData("Brake", brakeEngaged ? "ENGAGED" : "RELEASED");
                telemetry.addData("Stopper", stopperOpen ? "OPEN" : "CLOSED");
                telemetry.addData("Flower Bar", flowerDown ? "DOWN" : "UP");
                telemetry.addData("Intake 1 RPM", "%.1f", intake.getRPM());
                telemetry.addData("Intake 2 RPM", "%.1f", intake.getRPM2());
                telemetry.addData("Selected outtake speed", "%.1f", shooter.getSpeedFraction());
                telemetry.addData("Outtake RPM", "%.1f", shooter.getOuttakeRPM());

                telemetry.update();
            }
        } finally {
            shooter.setStopper(false);
            drive.stop();
            intake.stop();
            shooter.stop();
            turret.stop();
        }
    }
}
