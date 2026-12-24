package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.components.DriveSystemV2;
import org.firstinspires.ftc.teamcode.components.M3TurretAutoAim;
import org.firstinspires.ftc.teamcode.config.RoboInit;

/** Driving test of vision alignment with camera feedback and driver turn compensation. */
@TeleOp(name = "Limelight Only + Drive", group = "Vision")
public final class LimelightPinpointHeadingTest extends OpMode {
    private M3TurretAutoAim aim;
    private DriveSystemV2 drive;

    @Override
    public void init() {
        drive = new DriveSystemV2(new RoboInit(hardwareMap));
        drive.stop();
        aim = new M3TurretAutoAim(hardwareMap, false);
        aim.prepareHandoffTest();
        telemetry.addLine("Confirm the unpowered turret can move freely.");
        telemetry.addLine("Align turret straight forward before pressing X.");
        telemetry.addLine("Pipeline 1, red tags 30-37. Hold A to track. Full driver turn enabled.");
        telemetry.update();
    }

    @Override
    public void start() {
        aim.start();
    }

    @Override
    public void loop() {
        if (gamepad1.bWasPressed()) {
            aim.prepareHandoffTest();
        } else if (gamepad1.xWasPressed()) {
            aim.homeHandoffTest();
        }

        int jog = 0;
        if (gamepad1.dpad_left) jog = 1;
        else if (gamepad1.dpad_right) jog = -1;

        double scale = gamepad1.left_trigger > 0.1 ? 0.50 : gamepad1.right_trigger > 0.1 ? 0.90 : 0.70;
        aim.updateCameraDrive(telemetry, gamepad1.a && !gamepad1.b, jog,
                gamepad1.right_stick_x, scale,
                Math.abs(gamepad1.left_stick_y) + Math.abs(gamepad1.left_stick_x));
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                gamepad1.right_stick_x, gamepad1.right_trigger, gamepad1.left_trigger);
        telemetry.addLine("Left stick: drive/strafe | Right stick X: turn");
        telemetry.addLine("LT: slow | RT: fast | X: forward | Hold A: track | B: release");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drive != null) drive.stop();
        if (aim != null) aim.stop();
    }
}
