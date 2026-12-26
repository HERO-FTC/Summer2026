package org.firstinspires.ftc.teamcode.TeleOp.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotHardware;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * =====================================================================================
 *  FlowerServoTuner  (v3 test)        Driver Station: "V3 Flower Servo Tuner"
 *  Step the flower bar servo (config name "flowerBar") in small increments to find
 *  the right UP and ENGAGED positions.
 *
 *  ONE DRIVER, GAMEPAD 1
 *    Y               servo ON / OFF  (OFF = no signal: the servo goes limp)
 *    X               servo OFF right now (use if it strains against something)
 *    dpad up/down    +/- 0.01
 *    dpad right/left +/- 0.05
 *    left bumper     go to FLOWER_UP       (RobotConstants.Intake)
 *    right bumper    go to FLOWER_ENGAGED  (RobotConstants.Intake)
 *    A               RECORD a line (position): shown below and in the robot log
 *                    (tag "FlowerTuner")
 *
 *  Nothing moves in INIT. At PLAY the servo starts OFF; the first Y sends it to
 *  FLOWER_UP. Values are only kept between 0 and 1, so step slowly near the ends.
 *
 *  STEPS
 *    1. Y to turn it on (goes to FLOWER_UP). Is the bar really up? If not, step with
 *       the dpad until it is, back off a little from any hard stop, press A.
 *    2. Step to where the bar is properly engaged (touching / holding what it should,
 *       but not straining or humming), press A.
 *    3. Put the two values in RobotConstants.Intake: FLOWER_UP and FLOWER_ENGAGED.
 * =====================================================================================
 */
// 2026-12-26: hidden from the Driver Station while we work on the turret.
// Delete the @Disabled line below to show it again.
@Disabled
@TeleOp(name = "V3 Flower Servo Tuner", group = "v3 Test")
public class FlowerServoTuner extends LinearOpMode {

    private static final double SMALL_STEP = 0.01;
    private static final double BIG_STEP   = 0.05;
    private static final int RECORDS_SHOWN = 8;

    private Servo servo;
    private boolean on = false;
    private double position;
    private final List<String> records = new ArrayList<>();

    // Last thing sent, so commands only go out when something changes
    private Boolean sentOn = null;
    private double sentPosition = Double.NaN;

    @Override
    public void runOpMode() {
        RobotHardware hw = new RobotHardware(hardwareMap);
        servo = hw.flowerBar;
        position = RobotConstants.Intake.FLOWER_UP;

        Edge y = new Edge(), x = new Edge(), a = new Edge(), lb = new Edge(), rb = new Edge();
        Edge up = new Edge(), down = new Edge(), right = new Edge(), left = new Edge();

        // INIT: nothing moves
        while (opModeInInit()) {
            telemetry.addLine("V3 Flower Servo Tuner - nothing moves until PLAY");
            telemetry.addLine("At PLAY the servo starts OFF (limp). Y = servo ON.");
            if (servo == null) telemetry.addLine("WARNING: servo \"" + RobotConstants.Names.FLOWER_BAR + "\" not in config");
            telemetry.update();
        }
        if (isStopRequested()) return;

        apply();    // OFF

        try {
            while (opModeIsActive()) {
                if (y.pressed(gamepad1.y || gamepad1.triangle)) on = !on;
                if (x.pressed(gamepad1.x || gamepad1.square)) on = false;

                double step = 0;
                if (up.pressed(gamepad1.dpad_up))       step += SMALL_STEP;
                if (down.pressed(gamepad1.dpad_down))   step -= SMALL_STEP;
                if (right.pressed(gamepad1.dpad_right)) step += BIG_STEP;
                if (left.pressed(gamepad1.dpad_left))   step -= BIG_STEP;
                position = clamp01(position + step);
                if (lb.pressed(gamepad1.left_bumper))  position = RobotConstants.Intake.FLOWER_UP;
                if (rb.pressed(gamepad1.right_bumper)) position = RobotConstants.Intake.FLOWER_ENGAGED;

                apply();

                if (a.pressed(gamepad1.a || gamepad1.cross)) {
                    String line = String.format(Locale.US, "#%d flower %.3f %s",
                            records.size() + 1, position, on ? "" : "(OFF)");
                    records.add(line);
                    RobotLog.ii("FlowerTuner", line);
                }

                // ---- Telemetry ----
                telemetry.addData("Flower", "%.3f  %s", position,
                        servo == null ? "MISSING from config" : (on ? "ON" : "off (limp)"));
                telemetry.addData("Constants", "FLOWER_UP %.2f   FLOWER_ENGAGED %.2f",
                        RobotConstants.Intake.FLOWER_UP, RobotConstants.Intake.FLOWER_ENGAGED);
                telemetry.addLine("Y on/off  X off  dpad step  LB up  RB engaged  A record");
                int from = Math.max(0, records.size() - RECORDS_SHOWN);
                for (int i = from; i < records.size(); i++) telemetry.addLine(records.get(i));
                telemetry.update();
            }
        } finally {
            on = false;
            apply();    // leave it limp
        }
    }

    // =================================================================================

    /** ON: send the position. OFF: no signal (limp). Only sends when something changed. */
    private void apply() {
        if (servo == null) return;
        if (sentOn != null && on == sentOn && (!on || position == sentPosition)) return;
        if (on) {
            if (servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmEnable();
            servo.setPosition(position);
        } else if (servo instanceof ServoImplEx) {
            ((ServoImplEx) servo).setPwmDisable();
        }
        sentOn = on;
        sentPosition = position;
    }

    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }

    /** Turns a held button into a single "pressed" event. */
    private static class Edge {
        private boolean last = false;

        boolean pressed(boolean now) {
            boolean p = now && !last;
            last = now;
            return p;
        }
    }
}
