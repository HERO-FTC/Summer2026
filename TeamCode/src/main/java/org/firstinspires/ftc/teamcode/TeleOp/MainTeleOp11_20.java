
package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.components.DriveSystemV2;
import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.PinpointPose;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.config.RoboInit;

@Disabled
@TeleOp(name = "-BioBuzzTeleOpNEW", group = "Competition")
public class MainTeleOp11_20 extends LinearOpMode {

    private static final int OUTTAKE_DEFAULT_PERCENT = 50;
    private static final int OUTTAKE_TRIANGLE_PERCENT = 52;
    private static final int OUTTAKE_STEP_PERCENT = 2;

    // Turret geometry from DualAxonAimTest.
    private static final double START_X = 72;
    private static final double START_Y = 72;
    private static final double START_HEADING = 0;

    private static final double GOAL_X = 110;
    private static final double GOAL_Y = 110;

    // Replace -1 with your actual goal AprilTag ID.
    private static final int TARGET_TAG = -1;
    private static final int PIPELINE = 0;

    // Keep false until both servo zero positions and directions
    // have been physically verified.
    private static final boolean SERVOS_CALIBRATED = false;

    private static final double FIRST_ZERO = 0.320;
    private static final double SECOND_ZERO = 0.320;

    private static final double FIRST_PER_DEG = 1.0 / 355.0;
    private static final double SECOND_PER_DEG = -1.0 / 355.0;

    private static final double MAX_ANGLE = 95.0;
    private static final double MAX_SERVO_RATE = 45.0;

    private static final double ROBOT_FORWARD_OFFSET = 2.0;
    private static final double ROBOT_LEFT_OFFSET = 3.5;

    private static final double AIM_TRIM_LIMIT = 6.0;
    private static final double AIM_AGREEMENT_LIMIT = 8.0;

    private static final double FLOWER_BAR_UP =
            RoboInit.FLOWER_BAR_UP;

    private static final double FLOWER_BAR_ENGAGED =
            RoboInit.FLOWER_BAR_AUTO_INIT_POSITION;

    private static double wrap(double angle) {
        return Math.toDegrees(
                Math.atan2(
                        Math.sin(Math.toRadians(angle)),
                        Math.cos(Math.toRadians(angle))
                )
        );
    }

    private static double clip(
            double value,
            double minimum,
            double maximum
    ) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    @Override
    public void runOpMode() {

        RoboInit robot = new RoboInit(hardwareMap);

        robot.outtake.setDirection(DcMotorSimple.Direction.REVERSE);
        robot.outtake2.setDirection(DcMotorSimple.Direction.REVERSE);

        DriveSystemV2 drive = new DriveSystemV2(robot);

        IntakeSubsystemV2 intake =
                new IntakeSubsystemV2(robot, hardwareMap);

        ShooterTurretSubsystemV2 shooter =
                new ShooterTurretSubsystemV2(
                        robot,
                        OUTTAKE_DEFAULT_PERCENT
                );

        shooter.configureOuttakePidf();

        PinpointPose pose = new PinpointPose(hardwareMap);

        Limelight3A camera =
                hardwareMap.get(Limelight3A.class, "limelight");

        Servo firstTurretServo = robot.TL;
        Servo secondTurretServo = robot.TR;

        camera.pipelineSwitch(PIPELINE);

        boolean intakeRunning = false;
        boolean intakeReversed = false;
        boolean outtakeRunning = false;

        boolean brakeEngaged = false;

        boolean previousA = false;
        boolean previousX = false;
        boolean previousY = false;
        boolean previousRB = false;

        boolean previousSpeedUp = false;
        boolean previousSpeedDown = false;
        boolean previousSpeedReset = false;
        boolean previousOuttakePreset = false;

        boolean previousFlowerEngaged = false;

        boolean previousStopperOpen = false;

        int lastFrame = -1;
        long lastFrameTimestamp = -1;
        long previousTurretUpdateNs = System.nanoTime();

        double command = 0;
        double trim = 0;

        long alignedSince = 0;
        boolean aligned = false;

        shooter.setStopper(false);
        robot.flowerBar.setPosition(FLOWER_BAR_UP);

        telemetry.addLine("BioBuzz TeleOp Initialized");
        telemetry.addLine("Continuous dual-Axon aiming");
        telemetry.addData("Pinpoint", "Initializing");
        telemetry.addData("Servos calibrated", SERVOS_CALIBRATED);
        telemetry.addData("Target tag ID", TARGET_TAG);
        telemetry.update();

        boolean poseReady = pose.calibrate(3000);

        telemetry.addData("Pinpoint ready", poseReady);
        telemetry.addData(
                "Aim servo motion",
                SERVOS_CALIBRATED ? "Calibration enabled" : "DISABLED - calibrate first"
        );
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            camera.stop();
            return;
        }

        camera.start();

        if (poseReady) {
            pose.reset(START_X, START_Y, START_HEADING);
        }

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

                // Gamepad 2 intake toggle.
                if ((gamepad2.cross || gamepad2.a) && !previousA) {
                    intakeRunning = !intakeRunning || intakeReversed;
                    intakeReversed = false;
                }

                // Gamepad 2 outtake toggle.
                if ((gamepad2.square || gamepad2.x) && !previousX) {
                    outtakeRunning = !outtakeRunning;
                }

                // Gamepad 2 intake reverse.
                if ((gamepad2.triangle || gamepad2.y) && !previousY) {
                    intakeReversed = !intakeReversed;
                    intakeRunning = intakeReversed;
                }

                // Gamepad 2 brake toggle.
                if (gamepad2.right_bumper && !previousRB) {
                    brakeEngaged = !brakeEngaged;
                }

                boolean flowerEngaged =
                        gamepad2.right_trigger > 0.2;

                boolean stopperOpen =
                        gamepad2.left_trigger > 0.2;

                if (flowerEngaged != previousFlowerEngaged) {
                    robot.flowerBar.setPosition(
                            flowerEngaged
                                    ? FLOWER_BAR_ENGAGED
                                    : FLOWER_BAR_UP
                    );
                    previousFlowerEngaged = flowerEngaged;
                }

                previousA = gamepad2.cross || gamepad2.a;
                previousX = gamepad2.square || gamepad2.x;
                previousY = gamepad2.triangle || gamepad2.y;
                previousRB = gamepad2.right_bumper;

                double intakePower = intakeRunning
                        ? (intakeReversed ? -1.0 : 1.0)
                        : 0.0;

                intake.run(intakePower);

                // Shooter speed controls on Gamepad 1.
                boolean speedUp = gamepad1.right_bumper;
                boolean speedDown = gamepad1.left_bumper;

                boolean speedReset =
                        gamepad1.cross || gamepad1.a;

                boolean outtakePreset =
                        gamepad1.triangle || gamepad1.y;

                int step =
                        (speedUp && !previousSpeedUp ? 1 : 0)
                        - (speedDown && !previousSpeedDown ? 1 : 0);

                if (speedReset && !previousSpeedReset) {
                    shooter.setSpeedPercent(OUTTAKE_DEFAULT_PERCENT);

                } else if (outtakePreset && !previousOuttakePreset) {
                    shooter.setSpeedPercent(OUTTAKE_TRIANGLE_PERCENT);

                } else if (step != 0) {
                    shooter.adjustSpeedPercent(
                            step * OUTTAKE_STEP_PERCENT
                    );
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

                // -------------------------------------------
                // CONTINUOUS PINPOINT + LIMELIGHT AUTO AIM
                // -------------------------------------------

                long nowNs = System.nanoTime();

                double dt = Math.min(
                        (nowNs - previousTurretUpdateNs) * 1e-9,
                        0.05
                );

                previousTurretUpdateNs = nowNs;

                boolean poseValid = pose.update();

                double predicted = Double.NaN;

                if (poseValid) {

                    double headingRad =
                            Math.toRadians(pose.getHeadingDeg());

                    double robotX =
                            pose.getX()
                            + ROBOT_FORWARD_OFFSET * Math.cos(headingRad)
                            - ROBOT_LEFT_OFFSET * Math.sin(headingRad);

                    double robotY =
                            pose.getY()
                            + ROBOT_FORWARD_OFFSET * Math.sin(headingRad)
                            + ROBOT_LEFT_OFFSET * Math.cos(headingRad);

                    predicted = wrap(
                            Math.toDegrees(
                                    Math.atan2(
                                            GOAL_Y - robotY,
                                            GOAL_X - robotX
                                    )
                            ) - pose.getHeadingDeg()
                    );
                }

                LLResult result = camera.getLatestResult();

                double tx = Double.NaN;
                long frameTimestamp = -1;

                if (result != null
                        && result.isValid()
                        && result.getStaleness() < 150) {

                    frameTimestamp =
                            result.getControlHubTimeStampNanos();

                    for (LLResultTypes.FiducialResult tag
                            : result.getFiducialResults()) {

                        if (tag.getFiducialId() == TARGET_TAG) {
                            tx = tag.getTargetXDegrees();
                            break;
                        }
                    }
                }

                boolean reachable =
                        poseValid
                        && Double.isFinite(predicted)
                        && Math.abs(predicted) <= MAX_ANGLE;

                boolean agrees =
                        Double.isFinite(tx)
                        && Math.abs(
                                wrap(command - tx - predicted)
                        ) <= AIM_AGREEMENT_LIMIT;

                if (reachable) {

                    if (agrees && frameTimestamp != lastFrameTimestamp) {

                        trim = clip(
                                trim - 0.12 * tx,
                                -AIM_TRIM_LIMIT,
                                AIM_TRIM_LIMIT
                        );

                        lastFrameTimestamp = frameTimestamp;

                    } else if (!agrees) {

                        trim *= Math.pow(0.95, dt / 0.02);
                    }

                    double wanted = clip(
                            predicted + trim,
                            -MAX_ANGLE,
                            MAX_ANGLE
                    );

                    command += clip(
                            wanted - command,
                            -MAX_SERVO_RATE * dt,
                            MAX_SERVO_RATE * dt
                    );

                    double firstPosition =
                            FIRST_ZERO + command * FIRST_PER_DEG;

                    double secondPosition =
                            SECOND_ZERO + command * SECOND_PER_DEG;

                    boolean positionsValid =
                            firstPosition >= 0
                            && firstPosition <= 1
                            && secondPosition >= 0
                            && secondPosition <= 1;

                    if (SERVOS_CALIBRATED && positionsValid) {

                        firstTurretServo.setPosition(firstPosition);
                        secondTurretServo.setPosition(secondPosition);
                    }

                } else {

                    trim = 0;
                    alignedSince = 0;
                    aligned = false;
                }

                boolean good =
                        reachable
                        && agrees
                        && Math.abs(tx) <= 1
                        && Math.abs(
                                wrap(predicted + trim - command)
                        ) <= 1;

                if (!good) {
                    alignedSince = 0;

                } else if (alignedSince == 0) {
                    alignedSince = nowNs;
                }

                boolean nextAligned =
                        good
                        && nowNs - alignedSince >= 200_000_000L;

                if (nextAligned && !aligned) {
                    gamepad1.rumbleBlips(2);
                }

                if (!nextAligned && aligned) {
                    gamepad1.rumble(350);
                }

                aligned = nextAligned;

                // -------------------------------------------
                // TELEMETRY
                // -------------------------------------------

                telemetry.addData(
                        "Pinpoint X",
                        "%.2f",
                        pose.getX()
                );

                telemetry.addData(
                        "Pinpoint Y",
                        "%.2f",
                        pose.getY()
                );

                telemetry.addData(
                        "Heading",
                        "%.2f",
                        pose.getHeadingDeg()
                );

                telemetry.addData(
                        "Predicted angle",
                        "%.2f",
                        predicted
                );

                telemetry.addData(
                        "Limelight tx",
                        "%.2f",
                        tx
                );

                telemetry.addData(
                        "Turret command",
                        "%.2f",
                        command
                );

                telemetry.addData(
                        "Turret trim",
                        "%.2f",
                        trim
                );

                telemetry.addData(
                        "Aim reachable",
                        reachable
                );

                telemetry.addData(
                        "Servo movement enabled",
                        SERVOS_CALIBRATED
                );

                telemetry.addData(
                        "Alignment",
                        aligned ? "ALIGNED" : "WAITING"
                );

                telemetry.addData(
                        "Intake",
                        intakeRunning
                                ? (intakeReversed ? "REVERSE" : "ON")
                                : "OFF"
                );

                telemetry.addData(
                        "Outtake",
                        outtakeRunning ? "ON" : "OFF"
                );

                telemetry.addData(
                        "Brake",
                        brakeEngaged ? "ENGAGED" : "RELEASED"
                );

                telemetry.addData(
                        "Stopper",
                        stopperOpen ? "OPEN" : "CLOSED"
                );

                telemetry.addData(
                        "Flower Bar",
                        flowerEngaged ? "DOWN" : "UP"
                );

                telemetry.addData(
                        "Intake 1 RPM",
                        "%.1f",
                        intake.getRPM()
                );

                telemetry.addData(
                        "Intake 2 RPM",
                        "%.1f",
                        intake.getRPM2()
                );

                telemetry.addData(
                        "Selected outtake speed",
                        "%.2f",
                        shooter.getSpeedFraction()
                );

                telemetry.addData(
                        "Outtake 1 RPM",
                        "%.1f",
                        shooter.getOuttakeRPM()
                );

                telemetry.addData(
                        "Outtake 2 RPM",
                        "%.1f",
                        shooter.getOuttake2RPM()
                );

                telemetry.update();

                sleep(20);
            }

        } finally {

            shooter.setStopper(false);

            drive.stop();
            intake.stop();
            shooter.stop();

            camera.stop();
            gamepad1.stopRumble();

            robot.flowerBar.setPosition(FLOWER_BAR_UP);
        }
    }
}
