package org.firstinspires.ftc.teamcode.TeleOp.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

import java.util.Locale;

/*
 * =====================================================================================
 *  V3 Dual Axon Servo Tuner  (2026-12-24)
 *  Copied from the team's test/DualAxonServoTuner (sdk12-update branch) and changed for V3:
 *    - config names from RobotConstants.Names ("tr" / "tl" instead of "TR" / "TL")
 *    - a missing servo shows a message instead of crashing
 *    - nothing moves in INIT; the selected servo gets its first command after PLAY
 *
 *  Moves ONE turret servo at a time, to find each servo's own min / max / forward.
 *  !! Disengage the OTHER servo's pinion first, so the two servos never fight. !!
 *  Then use "V3 Turret Servo Tuner" with both pinions engaged for the presets and TL_OFFSET.
 *
 *  Gamepad 1:
 *    LB / RB            select tr / tl
 *    Dpad left / right  -/+ 0.01   (repeats while held)
 *    Dpad down / up     -/+ 0.001  (repeats while held)
 *    A / B              save current position as min / max
 *    X / Y              go to saved min / max
 *    Start              go to 0.50
 *    Back               save current position as "forward"
 *  Values are shown on the screen only: write them down.
 * =====================================================================================
 */
// 2026-12-27: hidden from the Driver Station (only the two AutoAim tests are shown).
// Delete the @Disabled line below to show it again.
@Disabled
@TeleOp(name = "V3 Dual Axon Servo Tuner", group = "v3 Test")
public final class DualAxonServoTuner extends LinearOpMode {
    private static final double STEP = 0.01;
    private static final double FINE_STEP = 0.001;
    private static final long LOOP_MS = 100;   // dpad repeats 10 times a second while held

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
        Calibration tr = new Calibration(RobotConstants.Names.TURRET_RIGHT,
                hardwareMap.tryGet(Servo.class, RobotConstants.Names.TURRET_RIGHT));
        Calibration tl = new Calibration(RobotConstants.Names.TURRET_LEFT,
                hardwareMap.tryGet(Servo.class, RobotConstants.Names.TURRET_LEFT));
        Calibration selected = tr;

        // INIT: no servo commands (nothing may move before PLAY).
        while (opModeInInit()) {
            if (tr.servo == null) telemetry.addLine("MISSING servo \"" + tr.name + "\" in the configuration");
            if (tl.servo == null) telemetry.addLine("MISSING servo \"" + tl.name + "\" in the configuration");
            telemetry.addLine("Disengage the OTHER servo's pinion before moving a servo.");
            telemetry.addLine("PLAY sends tr to 0.50. LB selects tr; RB selects tl.");
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            if (gamepad1.left_bumper) selected = tr;
            else if (gamepad1.right_bumper) selected = tl;

            if (gamepad1.dpad_right) selected.position += STEP;
            if (gamepad1.dpad_left)  selected.position -= STEP;
            if (gamepad1.dpad_up)    selected.position += FINE_STEP;
            if (gamepad1.dpad_down)  selected.position -= FINE_STEP;
            selected.position = Math.max(0.0, Math.min(1.0, selected.position));

            if (gamepad1.a) selected.min = selected.position;
            if (gamepad1.b) selected.max = selected.position;
            if (gamepad1.x && Double.isFinite(selected.min)) selected.position = selected.min;
            if (gamepad1.y && Double.isFinite(selected.max)) selected.position = selected.max;
            if (gamepad1.start) selected.position = 0.5;
            if (gamepad1.back) selected.forward = selected.position;

            // Only the selected servo gets a new command; the other one keeps its last one.
            if (selected.servo != null) selected.servo.setPosition(selected.position);

            telemetry.addData("Selected servo", selected.name
                    + (selected.servo == null ? "  (MISSING in config)" : ""));
            telemetry.addData("Current position", "%.3f", selected.position);
            telemetry.addLine("LB=tr | RB=tl");
            telemetry.addLine("Dpad Left/Right: -/+ 0.01");
            telemetry.addLine("Dpad Down/Up: -/+ 0.001");
            telemetry.addLine("A=min | B=max | X=go to min | Y=go to max");
            telemetry.addLine("Start=0.50 | Back=save forward");
            display(tr);
            display(tl);
            telemetry.update();
            sleep(LOOP_MS);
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
                ? String.format(Locale.US, "%.3f", position) : "not saved";
    }
}
