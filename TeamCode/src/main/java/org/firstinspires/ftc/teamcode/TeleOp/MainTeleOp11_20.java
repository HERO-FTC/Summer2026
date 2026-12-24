package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.DriveSystemV2;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.config.RoboInit;

@Disabled
@TeleOp(name = "-BioBuzzTeleOpNEW", group = "Competition")
public class MainTeleOp11_20 extends LinearOpMode {
    private static final double TURRET_FRONT = 0.21;
    private static final double TURRET_LEFT = 0.97;
    private static final double TURRET_DOWN = 0.78;
    private static final double TURRET_RIGHT = 0.04;
    private static final int OUTTAKE_DEFAULT_PERCENT = 50;
    private static final int OUTTAKE_TRIANGLE_PERCENT = 52;
    private static final int OUTTAKE_STEP_PERCENT = 2;
    private static final double TURRET_NUDGE = 0.02;
    private static final long TURRET_REPEAT_INTERVAL_NS = 120_000_000L;
    private static final double TURRET_STICK_THRESHOLD = 0.55;
    private static final double TURRET_STICK_NEUTRAL = 0.20;
    private static final double FLOWER_BAR_UP = 1.00;
    private static final double FLOWER_BAR_ENGAGED = 0.4;

    @Override
    public void runOpMode() {

        RoboInit robot = new RoboInit(hardwareMap);
        robot.outtake.setDirection(DcMotorSimple.Direction.FORWARD);

        DriveSystemV2 drive = new DriveSystemV2(robot);
        IntakeSubsystemV2 intake = new IntakeSubsystemV2(robot, hardwareMap);
        ShooterTurretSubsystemV2 shooter =
                new ShooterTurretSubsystemV2(robot, OUTTAKE_DEFAULT_PERCENT);
        shooter.configureOuttakePidf();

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
        boolean previousSpeedReset = false;
        boolean previousOuttakePreset = false;

        boolean previousFlowerEngaged = false;

        shooter.setStopper(false);
        robot.flowerBar.setPosition(FLOWER_BAR_UP);
        double turretPosition = TURRET_FRONT;
        String turretPreset = "UP / FRONT";
        int lastTurretStickDirection = 0;
        long nextTurretNudgeNs = 0L;
        robot.turret.setPosition(turretPosition);

        telemetry.addLine("BioBuzz TeleOp Initialized");
        telemetry.addData("Turret Command", "%s (%.2f)", turretPreset, turretPosition);
        telemetry.addData("Flower Bar", "UP (%.2f)", FLOWER_BAR_UP);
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

                double stickX = gamepad2.right_stick_x;
                int turretStickDirection = lastTurretStickDirection;
                if (stickX >= TURRET_STICK_THRESHOLD) {
                    turretStickDirection = 1;
                } else if (stickX <= -TURRET_STICK_THRESHOLD) {
                    turretStickDirection = -1;
                } else if (Math.abs(stickX) <= TURRET_STICK_NEUTRAL) {
                    turretStickDirection = 0;
                }

                long nowNs = System.nanoTime();
                double requestedTurretPosition = turretPosition;
                if (gamepad2.dpad_up) {
                    requestedTurretPosition = TURRET_FRONT;
                    turretPreset = "UP / FRONT";
                } else if (gamepad2.dpad_left) {
                    requestedTurretPosition = TURRET_LEFT;
                    turretPreset = "LEFT";
                } else if (gamepad2.dpad_right) {
                    requestedTurretPosition = TURRET_RIGHT;
                    turretPreset = "RIGHT";
                } else if (gamepad2.dpad_down) {
                    requestedTurretPosition = TURRET_DOWN;
                    turretPreset = "DOWN";
                } else if (turretStickDirection != 0
                        && (turretStickDirection != lastTurretStickDirection
                        || nowNs - nextTurretNudgeNs >= 0)) {
                    nextTurretNudgeNs = nowNs + TURRET_REPEAT_INTERVAL_NS;
                    turretPreset = "MANUAL";
                    requestedTurretPosition = Math.max(0.0, Math.min(1.0,
                            turretPosition - turretStickDirection * TURRET_NUDGE));
                }
                lastTurretStickDirection = turretStickDirection;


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
                    robot.flowerBar.setPosition(flowerEngaged ? FLOWER_BAR_ENGAGED : FLOWER_BAR_UP);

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
                boolean speedReset = gamepad1.cross || gamepad1.a;
                boolean outtakePreset = gamepad1.triangle || gamepad1.y;
                int step = (speedUp && !previousSpeedUp ? 1 : 0)
                        - (speedDown && !previousSpeedDown ? 1 : 0);
                if (speedReset && !previousSpeedReset) {
                    shooter.setSpeedPercent(OUTTAKE_DEFAULT_PERCENT);
                } else if (outtakePreset && !previousOuttakePreset) {
                    shooter.setSpeedPercent(OUTTAKE_TRIANGLE_PERCENT);
                } else if (step != 0) {
                    shooter.adjustSpeedPercent(step * OUTTAKE_STEP_PERCENT);
                }
                previousSpeedUp = speedUp;
                previousSpeedDown = speedDown;
                previousSpeedReset = speedReset;
                previousOuttakePreset = outtakePreset;

                if (outtakeRunning) {
                    shooter.startFlywheel();
                } else {
                    shooter.stopFlywheel();
                }

                shooter.setBrake(brakeEngaged);
                shooter.setStopper(stopperOpen);
                intake.updateIntake2(stopperOpen, intakePower);

                telemetry.addData("Turret Command", "%s (%.2f)", turretPreset, turretPosition);

                telemetry.addData(
                        "Intake",
                        intakeRunning ?
                                (intakeReversed ? "REVERSE" : "ON") :
                                "OFF"
                );

                telemetry.addData("Outtake", outtakeRunning ? "ON" : "OFF");
                telemetry.addData("Brake", brakeEngaged ? "ENGAGED" : "RELEASED");
                telemetry.addData("Stopper", stopperOpen ? "OPEN" : "CLOSED");
                telemetry.addData("Flower Bar", "%s (%.2f)", flowerEngaged ? "DOWN" : "UP",
                        flowerEngaged ? FLOWER_BAR_ENGAGED : FLOWER_BAR_UP);
                telemetry.addData("Intake 1 RPM", "%.1f", intake.getRPM());
                telemetry.addData("Intake 2 RPM", "%.1f", intake.getRPM2());
                telemetry.addData("Selected outtake speed", "%.2f", shooter.getSpeedFraction());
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
