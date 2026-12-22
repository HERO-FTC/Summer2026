package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.components.DriveSystemV2;
import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.PinpointPose;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.components.TurretLookupAim;
import org.firstinspires.ftc.teamcode.config.RoboInit;

import static org.firstinspires.ftc.teamcode.config.TurretLookupConstants.*;

/*
 * =====================================================================================
 *  LookupTeleOp   (Driver Station: "-BioBuzzTeleOp LOOKUP", group "Competition")
 *  Competition TeleOp whose turret aims from the lookup table
 *  (components/TurretLookupAim + components/PinpointPose).
 *  Drive, intake and shooter controls are the same as MainTeleOp11_20.
 * =====================================================================================
 *
 *  Field: inches, start at (0,0) bottom-left corner facing +X (heading 0°).
 *  Table + settings: config/TurretLookupConstants.java (fill with TurretLookupTuner).
 *
 *  Turret behaviour:
 *    - Aims from the table every loop while auto-aim is ON.
 *    - HOLDS its last position if the Pinpoint isn't READY, returns bad data, or the
 *      table has errors (shown in telemetry).
 *
 *  Extra controls:
 *    gamepad2 B          turret auto-aim ON / OFF (OFF = turret holds where it is)
 *    gamepad1 D-pad DOWN reset pose to (0, 0) facing +X
 *    gamepad1 D-pad RIGHT reset pose to (72, 0) facing +X
 * =====================================================================================
 */
@Disabled
@TeleOp(name = "-BioBuzzTeleOp LOOKUP", group = "Competition")
public class LookupTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {

        RoboInit robot = new RoboInit(hardwareMap);

        DriveSystemV2 drive = new DriveSystemV2(robot);
        IntakeSubsystemV2 intake = new IntakeSubsystemV2(robot, hardwareMap);
        ShooterTurretSubsystemV2 shooter =
                new ShooterTurretSubsystemV2(robot);
        shooter.configureOuttakePidf();

        // ---- Lookup turret ----
        PinpointPose pose = new PinpointPose(hardwareMap);
        TurretLookupAim turret = new TurretLookupAim(hardwareMap);
        boolean aimOn = true;
        boolean previousB = false;

        boolean intakeRunning = false;
        boolean outtakeRunning = false;
        boolean brakeEngaged = false;
        boolean reverseEverything = false;

        boolean previousA = false;
        boolean previousX = false;
        boolean previousY = false;
        boolean previousRB = false;

        boolean previousDpadDown = false;
        boolean previousDpadRight = false;

        boolean previousFlowerDown = false;

        shooter.setStopper(false);
        shooter.flowerServoUp();

        telemetry.addLine("Calibrating Pinpoint -- keep the robot still...");
        telemetry.update();
        boolean calibrated = pose.calibrate(PINPOINT_READY_TIMEOUT_MS);

        telemetry.addLine("BioBuzz TeleOp (LOOKUP turret) Initialized");
        telemetry.addLine(calibrated ? "Pinpoint: READY" : "Pinpoint: NOT READY (" + pose.getStatus() + ") - turret will hold");
        for (String p : turret.getProblems()) telemetry.addLine("TABLE ERROR: " + p);
        telemetry.addLine("Stopper: CLOSED");
        telemetry.addLine("Gamepad 1 D-Pad DOWN: Reset to (0, 0)");
        telemetry.addLine("Gamepad 1 D-Pad RIGHT: Reset to (72, 0)");
        telemetry.addLine("Gamepad 2 B: turret aim ON/OFF");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        pose.reset(START_X, START_Y, START_HEADING_DEG);
        turret.snap(START_X, START_HEADING_DEG);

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

                if (gamepad2.a && !previousA) {
                    intakeRunning = !intakeRunning;
                }

                if (gamepad2.x && !previousX) {
                    outtakeRunning = !outtakeRunning;
                }

                if (gamepad2.y && !previousY) {
                    reverseEverything = !reverseEverything;
                }

                if (gamepad2.b && !previousB) {
                    aimOn = !aimOn;
                }

                // Gamepad 1 D-pad DOWN: robot is at (0, 0) facing +X
                boolean poseReset = false;
                if (gamepad1.dpad_down && !previousDpadDown) {
                    pose.reset(0.0, 0.0, START_HEADING_DEG);
                    poseReset = true;
                }
                // Gamepad 1 D-pad RIGHT: robot is at (72, 0) facing +X
                else if (gamepad1.dpad_right && !previousDpadRight) {
                    pose.reset(72.0, 0.0, START_HEADING_DEG);
                    poseReset = true;
                }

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

                previousA = gamepad2.a;
                previousX = gamepad2.x;
                previousY = gamepad2.y;
                previousB = gamepad2.b;
                previousRB = gamepad2.right_bumper;

                previousDpadDown = gamepad1.dpad_down;
                previousDpadRight = gamepad1.dpad_right;


                double intakePower = intakeRunning ? (reverseEverything ? -1.0 : 1.0) : 0.0;
                intake.run(intakePower);

                if (outtakeRunning) {
                    shooter.startFlywheel();
                } else {
                    shooter.stopFlywheel();
                }

                shooter.setBrake(brakeEngaged);
                shooter.setStopper(stopperOpen);
                intake.updateIntake2(stopperOpen, intakePower);

                // ---- Turret: aim from the lookup table ----
                boolean fresh = pose.update();
                if (aimOn && fresh) {
                    if (poseReset) turret.snap(pose.getX(), pose.getHeadingDeg());
                    else turret.update(pose.getX(), pose.getHeadingDeg());
                }

                String aimState = !aimOn ? "OFF (holding)"
                        : !fresh ? "HOLD - Pinpoint " + pose.getStatus()
                        : !turret.isTableValid() ? "HOLD - table error"
                        : "ON";
                telemetry.addData("Turret Aim", aimState);
                telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f°",
                        pose.getX(), pose.getY(), pose.getHeadingDeg());
                turret.addTelemetry(telemetry);

                telemetry.addData(
                        "Intake",
                        intakeRunning ?
                                (reverseEverything ? "REVERSE" : "ON") :
                                "OFF"
                );

                telemetry.addData("Outtake", outtakeRunning ? "ON" : "OFF");
                telemetry.addData("Brake", brakeEngaged ? "ENGAGED" : "RELEASED");
                telemetry.addData("Stopper", stopperOpen ? "OPEN" : "CLOSED");
                telemetry.addData("Flower Bar", flowerDown ? "DOWN" : "UP");
                telemetry.addData("Intake 1 RPM", "%.1f", intake.getRPM());
                telemetry.addData("Intake 2 RPM", "%.1f", intake.getRPM2());
                telemetry.addData("Outtake RPM", "%.1f", shooter.getOuttakeRPM());

                telemetry.update();
            }
        } finally {
            shooter.setStopper(false);
            drive.stop();
            intake.stop();
            shooter.stop();
        }
    }
}
