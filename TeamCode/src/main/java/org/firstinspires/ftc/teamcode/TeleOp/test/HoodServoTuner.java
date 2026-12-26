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
 *  HoodServoTuner  (v3 test)          Driver Station: "V3 Hood Servo Tuner"
 *  See how the hood servo (config name "hood", Axon MAX) moves, and find its safe
 *  travel, before the hood is set automatically from the distance to the goal.
 *
 *  ONE DRIVER, GAMEPAD 1
 *    Y               hood ON / OFF  (OFF = no signal: the servo goes limp)
 *    X               hood OFF right now (use if it strains against a stop)
 *    dpad up/down    +/- 0.01
 *    dpad right/left +/- 0.05
 *    B               go to HOOD_DEFAULT (RobotConstants.Shooter)
 *    A               RECORD a line (position): shown below and in the robot log
 *                    (tag "HoodTuner")
 *
 *  Nothing moves in INIT. At PLAY the hood starts OFF; the first Y sends it to
 *  HOOD_DEFAULT. Values are only kept between 0 and 1 (NOT HOOD_MIN/MAX, because
 *  finding the real limits is the point of this test), so step slowly near the ends.
 *
 *  TESTS
 *    1. OFF: move the hood by hand through its travel. Note where its hard stops are.
 *    2. ON: step toward each end (0.05 steps, then 0.01 near the end). The limit is
 *       where the value still changes but the hood stops moving, or the servo
 *       hums/strains. Back off 0.02 and RECORD: those are HOOD_MIN and HOOD_MAX.
 *    3. Note which way "+" moves the hood (shot goes higher or lower?).
 *    4. Sweep from MIN to MAX in 0.05 steps, RECORD each, and write down the hood
 *       angle (or a mark on the frame) next to each line.
 *    5. Put HOOD_MIN, HOOD_MAX (and a sensible HOOD_DEFAULT) in RobotConstants.Shooter.
 * =====================================================================================
 */
// 2026-12-26: hidden from the Driver Station while we work on the turret.
// Delete the @Disabled line below to show it again.
@Disabled
@TeleOp(name = "V3 Hood Servo Tuner", group = "v3 Test")
public class HoodServoTuner extends LinearOpMode {

    private static final double SMALL_STEP = 0.01;
    private static final double BIG_STEP   = 0.05;
    private static final int RECORDS_SHOWN = 8;

    private Servo hood;
    private boolean on = false;
    private double position;
    private final List<String> records = new ArrayList<>();

    // Last thing sent, so commands only go out when something changes
    private Boolean sentOn = null;
    private double sentPosition = Double.NaN;

    @Override
    public void runOpMode() {
        RobotHardware hw = new RobotHardware(hardwareMap);
        hood = hw.hood;
        position = RobotConstants.Shooter.HOOD_DEFAULT;

        Edge y = new Edge(), x = new Edge(), a = new Edge(), b = new Edge();
        Edge up = new Edge(), down = new Edge(), right = new Edge(), left = new Edge();

        // INIT: nothing moves
        while (opModeInInit()) {
            telemetry.addLine("V3 Hood Servo Tuner - nothing moves until PLAY");
            telemetry.addLine("At PLAY the hood starts OFF (limp). Y = hood ON.");
            if (hood == null) telemetry.addLine("WARNING: servo \"" + RobotConstants.Names.HOOD + "\" not in config");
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
                if (b.pressed(gamepad1.b || gamepad1.circle)) position = RobotConstants.Shooter.HOOD_DEFAULT;

                apply();

                if (a.pressed(gamepad1.a || gamepad1.cross)) {
                    String line = String.format(Locale.US, "#%d hood %.3f %s",
                            records.size() + 1, position, on ? "" : "(OFF)");
                    records.add(line);
                    RobotLog.ii("HoodTuner", line);
                }

                // ---- Telemetry ----
                telemetry.addData("Hood", "%.3f  %s", position,
                        hood == null ? "MISSING from config" : (on ? "ON" : "off (limp)"));
                telemetry.addData("Constants", "default %.2f  min %.2f  max %.2f",
                        RobotConstants.Shooter.HOOD_DEFAULT,
                        RobotConstants.Shooter.HOOD_MIN, RobotConstants.Shooter.HOOD_MAX);
                if (position < RobotConstants.Shooter.HOOD_MIN || position > RobotConstants.Shooter.HOOD_MAX) {
                    telemetry.addLine("NOTE: outside HOOD_MIN/MAX (the TeleOp would never go here)");
                }
                telemetry.addLine("Y on/off  X off  dpad step  B default  A record");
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
        if (hood == null) return;
        if (sentOn != null && on == sentOn && (!on || position == sentPosition)) return;
        if (on) {
            if (hood instanceof ServoImplEx) ((ServoImplEx) hood).setPwmEnable();
            hood.setPosition(position);
        } else if (hood instanceof ServoImplEx) {
            ((ServoImplEx) hood).setPwmDisable();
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
