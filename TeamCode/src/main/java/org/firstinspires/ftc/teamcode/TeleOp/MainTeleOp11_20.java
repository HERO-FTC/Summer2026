package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.DriveSystemV2;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.config.RoboInit;

@TeleOp(name = "-BioBuzzTeleOpNEW", group = "Competition")
public class MainTeleOp11_20 extends LinearOpMode {
    private static final double TURRET_FRONT = 0.21;
    private static final double TURRET_LEFT = 0.94;
    private static final double TURRET_RIGHT = 0.04;
    private static final double FLOWER_BAR_UP = 0.12;
    private static final double FLOWER_BAR_ENGAGED = 0.50;

    @Override
    public void runOpMode() {

        RoboInit robot = new RoboInit(hardwareMap);
        robot.outtake.setDirection(DcMotorSimple.Direction.FORWARD);

        DriveSystemV2 drive = new DriveSystemV2(robot);
        IntakeSubsystemV2 intake = new IntakeSubsystemV2(robot, hardwareMap);
        ShooterTurretSubsystemV2 shooter =
                new ShooterTurretSubsystemV2(robot);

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

        boolean previousFlowerEngaged = false;

        shooter.setStopper(false);
        robot.flowerBar.setPosition(FLOWER_BAR_UP);
        double turretPosition = TURRET_FRONT;
        robot.turret.setPosition(turretPosition);

        telemetry.addLine("BioBuzz TeleOp Initialized");
        telemetry.addLine("Stopper: CLOSED");
        telemetry.addLine("Gamepad 2: Cross intake, Square outtake, Triangle reverse");
        telemetry.addLine("Gamepad 2 D-pad: Up front, Left left, Right right");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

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

                double requestedTurretPosition = turretPosition;
                if (gamepad2.dpad_up) {
                    requestedTurretPosition = TURRET_FRONT;
                } else if (gamepad2.dpad_left) {
                    requestedTurretPosition = TURRET_LEFT;
                } else if (gamepad2.dpad_right) {
                    requestedTurretPosition = TURRET_RIGHT;
                }

                if (requestedTurretPosition != turretPosition) {
                    turretPosition = requestedTurretPosition;
                    robot.turret.setPosition(turretPosition);
                }

                if (gamepad2.right_bumper && !previousRB) {
                    brakeEngaged = !brakeEngaged;
                }

                boolean flowerEngaged = gamepad2.right_trigger > 0.2;
                boolean stopperOpen = gamepad2.left_trigger > 0.2;

                if (flowerEngaged != previousFlowerEngaged) {
                    if (flowerEngaged) {
                        robot.flowerBar.setPosition(FLOWER_BAR_ENGAGED);
                    } else {
                        robot.flowerBar.setPosition(FLOWER_BAR_UP);
                    }

                    previousFlowerEngaged = flowerEngaged;
                }

                previousA = (gamepad2.cross || gamepad2.a);
                previousX = (gamepad2.square || gamepad2.x);
                previousY = (gamepad2.triangle || gamepad2.y);
                previousRB = gamepad2.right_bumper;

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

                telemetry.addData("Turret Servo Position", "%.2f", turretPosition);

                telemetry.addData(
                        "Intake",
                        intakeRunning ?
                                (intakeReversed ? "REVERSE" : "ON") :
                                "OFF"
                );

                telemetry.addData("Outtake", outtakeRunning ? "ON" : "OFF");
                telemetry.addData("Brake", brakeEngaged ? "ENGAGED" : "RELEASED");
                telemetry.addData("Stopper", stopperOpen ? "OPEN" : "CLOSED");
                telemetry.addData("Flower Bar", flowerEngaged ? "DOWN" : "UP");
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
            robot.flowerBar.setPosition(FLOWER_BAR_UP);
        }
    }
}
