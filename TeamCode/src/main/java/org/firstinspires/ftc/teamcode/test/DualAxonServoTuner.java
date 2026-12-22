package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "M3 Dual Axon Servo Tuner", group = "Vision")
public final class DualAxonServoTuner extends LinearOpMode {
    private static final double STEP = 0.01;
    private static final double FINE_STEP = 0.001;

    private static final class Calibration {
        final String name;
        final Servo servo;
        double position = 0.5;
        double min = Double.NaN;
        double max = Double.NaN;
        double forward = Double.NaN;

        Calibration(String name, Servo servo) {
            this.name = name;
            this.servo = servo;
        }
    }

    @Override
    public void runOpMode() {
        Calibration tr = new Calibration("TR", hardwareMap.get(Servo.class, "TR"));
        Calibration tl = new Calibration("TL", hardwareMap.get(Servo.class, "TL"));
        if (tr.servo == tl.servo) {
            throw new IllegalArgumentException("TR and TL must be separate servo ports");
        }
        Calibration selected = tr;

        telemetry.addLine("Disengage the other pinion before moving a servo.");
        telemetry.addLine("PLAY starts TR at 0.50. LB selects TR; RB selects TL.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            if (gamepad1.left_bumper) selected = tr;
            else if (gamepad1.right_bumper) selected = tl;

            if (gamepad1.dpad_right) selected.position += STEP;
            if (gamepad1.dpad_left) selected.position -= STEP;
            if (gamepad1.dpad_up) selected.position += FINE_STEP;
            if (gamepad1.dpad_down) selected.position -= FINE_STEP;
            selected.position = Range.clip(selected.position, 0.0, 1.0);

            if (gamepad1.a) selected.min = selected.position;
            if (gamepad1.b) selected.max = selected.position;
            if (gamepad1.x && Double.isFinite(selected.min)) selected.position = selected.min;
            if (gamepad1.y && Double.isFinite(selected.max)) selected.position = selected.max;
            if (gamepad1.start) selected.position = 0.5;
            if (gamepad1.back) selected.forward = selected.position;

            // Standard FTC Servo API, matching ServoTestInc.
            // Only the selected servo receives a new position command.
            selected.servo.setPosition(selected.position);

            telemetry.addData("Selected servo", selected.name);
            telemetry.addData("Current position", "%.3f", selected.position);
            telemetry.addLine("LB=TR | RB=TL");
            telemetry.addLine("Dpad Left/Right: -/+ 0.01");
            telemetry.addLine("Dpad Down/Up: -/+ 0.001");
            telemetry.addLine("A=min | B=max | X=go to min | Y=go to max");
            telemetry.addLine("Start=0.50 | Back=save straight forward");
            display(tr);
            display(tl);
            telemetry.update();
            sleep(100);
        }
    }

    private void display(Calibration c) {
        telemetry.addData(c.name + " position", "%.3f", c.position);
        telemetry.addData(c.name + " min / max", "%s / %s", value(c.min), value(c.max));
        telemetry.addData(c.name + " midpoint", value((c.min + c.max) / 2.0));
        telemetry.addData(c.name + " forward", value(c.forward));
        if (Double.isFinite(c.min) && Double.isFinite(c.max) && c.min >= c.max) {
            telemetry.addLine(c.name + " minimum must be below maximum.");
        }
    }

    private String value(double position) {
        return Double.isFinite(position)
                ? String.format(java.util.Locale.US, "%.3f", position) : "not saved";
    }
}
