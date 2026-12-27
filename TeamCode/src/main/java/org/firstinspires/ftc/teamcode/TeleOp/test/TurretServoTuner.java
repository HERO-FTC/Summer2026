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
 *  TurretServoTuner  (v3 test)        Driver Station: "V3 Turret Servo Tuner"
 *  See how the two turret servos, tr (turret servo RIGHT) and tl (turret servo LEFT),
 *  work ALONE and TOGETHER, and find the right offset, before any auto-aim code.
 *
 *  Hardware: each servo has its own gear; both gears drive the turret gear. In BOTH mode
 *  tl follows tr by the rule in RobotConstants.Turret.TL_MIRRORED:
 *    false (2026-12-25, measured):  tl = tr + offset       both: 0 = right, 0.50 = front, 1 = left
 *    true:                          tl = 1 - tr + offset   (servos turn opposite ways)
 *  offset starts at RobotConstants.Turret.TL_OFFSET.
 *
 *  ONE DRIVER, GAMEPAD 1
 *    Y              next mode:  BOTH OFF -> tr ONLY -> tl ONLY -> BOTH (tl follows tr)
 *    X              BOTH OFF right now (both servos go limp; use if they fight/strain)
 *    dpad up/down   +/- 0.01  on the servo being moved (BOTH: tr, tl follows)
 *    dpad right/left +/- 0.05
 *    right/left bumper   offset +/- 0.005  (used in BOTH mode)
 *    B              moved servo to 0.50
 *    A              RECORD a line (mode, both values, offset): shown below and in the
 *                   robot log (tag "TurretTuner")
 *
 *  "OFF" means no signal (PWM disabled): the servo goes limp and gets dragged along.
 *  Nothing moves in INIT. At PLAY both servos start OFF.
 *
 *  TESTS (write the turret angle next to each recorded line)
 *    1. tr ONLY: step 0 -> 1 by 0.05, record each step and where it hits a stop.
 *    2. tl ONLY: same. It should turn the turret the same amount (same direction when
 *       TL_MIRRORED is false).
 *    3. Compare: for the same turret angle, is the difference (tl - tr, or tr + tl - 1
 *       if mirrored) the same at every angle? Same everywhere = the simple rule is right.
 *    4. BOTH: at 3-4 positions, use the bumpers until the humming stops. Record each.
 *       Put the best offset in RobotConstants.Turret.TL_OFFSET.
 *
 *  CAREFUL: hard stops are not known yet. Step slowly near the ends; if a servo strains
 *  or hums at an end, back off (or press X).
 * =====================================================================================
 */
// 2026-12-27: hidden from the Driver Station (only the two AutoAim tests are shown).
// Delete the @Disabled line below to show it again.
@Disabled
@TeleOp(name = "V3 Turret Servo Tuner", group = "v3 Test")
public class TurretServoTuner extends LinearOpMode {

    private enum Mode {
        OFF("BOTH OFF (both limp)"),
        TR_ONLY("tr ONLY (tl limp)"),
        TL_ONLY("tl ONLY (tr limp)"),
        BOTH("BOTH (tl follows tr)");

        final String label;
        Mode(String label) { this.label = label; }
        Mode next() { return values()[(ordinal() + 1) % values().length]; }
    }

    private static final double SMALL_STEP  = 0.01;
    private static final double BIG_STEP    = 0.05;
    private static final double OFFSET_STEP = 0.005;
    private static final int RECORDS_SHOWN  = 8;

    private Servo sTr, sTl;                 // tr (turret servo RIGHT), tl (turret servo LEFT)
    private Mode mode = Mode.OFF;
    private double pTr, pTl, offset;        // values for tr and tl
    private final List<String> records = new ArrayList<>();

    @Override
    public void runOpMode() {
        RobotHardware hw = new RobotHardware(hardwareMap);
        sTr = hw.turretRight;
        sTl = hw.turretLeft;

        offset = RobotConstants.Turret.TL_OFFSET;
        pTr = RobotConstants.Turret.FRONT;   // start values (nothing is sent until a mode uses them)
        pTl = mirror(pTr);

        Edge y = new Edge(), x = new Edge(), a = new Edge(), b = new Edge();
        Edge up = new Edge(), down = new Edge(), right = new Edge(), left = new Edge();
        Edge rb = new Edge(), lb = new Edge();

        // INIT: nothing moves
        while (opModeInInit()) {
            telemetry.addLine("V3 Turret Servo Tuner - nothing moves until PLAY");
            telemetry.addLine("At PLAY both servos start OFF (limp). Y = next mode.");
            hw.addTelemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) return;

        apply();    // both OFF

        try {
            while (opModeIsActive()) {
                // ---- Mode ----
                if (y.pressed(gamepad1.y || gamepad1.triangle)) {
                    mode = mode.next();
                    if (mode == Mode.BOTH) pTl = mirror(pTr);     // tl joins at the mirror spot
                }
                if (x.pressed(gamepad1.x || gamepad1.square)) mode = Mode.OFF;

                // ---- Move the servo this mode controls ----
                double step = 0;
                if (up.pressed(gamepad1.dpad_up))       step += SMALL_STEP;
                if (down.pressed(gamepad1.dpad_down))   step -= SMALL_STEP;
                if (right.pressed(gamepad1.dpad_right)) step += BIG_STEP;
                if (left.pressed(gamepad1.dpad_left))   step -= BIG_STEP;
                boolean toMiddle = b.pressed(gamepad1.b || gamepad1.circle);

                if (mode == Mode.TL_ONLY) {
                    pTl = toMiddle ? 0.5 : clamp01(pTl + step);
                } else if (mode != Mode.OFF) {               // TR_ONLY or BOTH
                    pTr = toMiddle ? 0.5 : clamp01(pTr + step);
                }

                // ---- Offset (BOTH mode) ----
                if (rb.pressed(gamepad1.right_bumper)) offset += OFFSET_STEP;
                if (lb.pressed(gamepad1.left_bumper))  offset -= OFFSET_STEP;
                if (mode == Mode.BOTH) pTl = mirror(pTr);

                apply();

                // ---- Record ----
                if (a.pressed(gamepad1.a || gamepad1.cross)) {
                    // measured offset at this spot: tl - tr (same way) or tr + tl - 1 (mirrored)
                    double measured = RobotConstants.Turret.TL_MIRRORED ? pTr + pTl - 1.0 : pTl - pTr;
                    String line = String.format(Locale.US, "#%d %s  tr %.3f  tl %.3f  off %.3f  (measured %.3f)",
                            records.size() + 1, shortName(mode), pTr, pTl, offset, measured);
                    records.add(line);
                    RobotLog.ii("TurretTuner", line);
                }

                // ---- Telemetry ----
                telemetry.addData("Mode", mode.label);
                telemetry.addData("tr (right)", "%.3f  %s", pTr, onOff(mode == Mode.TR_ONLY || mode == Mode.BOTH, sTr));
                telemetry.addData("tl (left)", "%.3f  %s", pTl, onOff(mode == Mode.TL_ONLY || mode == Mode.BOTH, sTl));
                telemetry.addData("Offset", "%.3f   (constants: %.3f)", offset, RobotConstants.Turret.TL_OFFSET);
                telemetry.addData("Rule check", "tl for this tr = %.3f, tr for this tl = %.3f",
                        mirror(pTr), trFor(pTl));
                telemetry.addLine("Y mode  X all off  dpad step  bumpers offset  B 0.50  A record");
                int from = Math.max(0, records.size() - RECORDS_SHOWN);
                for (int i = from; i < records.size(); i++) telemetry.addLine(records.get(i));
                telemetry.update();
            }
        } finally {
            mode = Mode.OFF;
            apply();    // leave both limp
        }
    }

    // =================================================================================

    // Last thing sent to each servo, so commands only go out when something changes
    private Boolean sentOnTr = null, sentOnTl = null;
    private double sentPTr = Double.NaN, sentPTl = Double.NaN;

    /** Send the current mode and values: ON servos get their position, OFF servos no signal. */
    private void apply() {
        boolean onTr = mode == Mode.TR_ONLY || mode == Mode.BOTH;
        boolean onTl = mode == Mode.TL_ONLY || mode == Mode.BOTH;
        if (sTr != null && (sentOnTr == null || onTr != sentOnTr || (onTr && pTr != sentPTr))) {
            set(sTr, onTr, pTr);
            sentOnTr = onTr;
            sentPTr = pTr;
        }
        if (sTl != null && (sentOnTl == null || onTl != sentOnTl || (onTl && pTl != sentPTl))) {
            set(sTl, onTl, pTl);
            sentOnTl = onTl;
            sentPTl = pTl;
        }
    }

    private static void set(Servo s, boolean on, double position) {
        if (on) {
            if (s instanceof ServoImplEx) ((ServoImplEx) s).setPwmEnable();
            s.setPosition(position);
        } else if (s instanceof ServoImplEx) {
            ((ServoImplEx) s).setPwmDisable();
        }
    }

    /** tl's command for this tr value (follows RobotConstants.Turret.TL_MIRRORED). */
    private double mirror(double trValue) {
        return RobotConstants.Turret.TL_MIRRORED
                ? clamp01(1.0 - trValue + offset)
                : clamp01(trValue + offset);
    }

    /** tr's value that matches this tl value (the reverse of mirror()). */
    private double trFor(double tlValue) {
        return RobotConstants.Turret.TL_MIRRORED
                ? clamp01(1.0 - tlValue + offset)
                : clamp01(tlValue - offset);
    }

    private static String onOff(boolean on, Servo s) {
        if (s == null) return "MISSING from config";
        return on ? "ON" : "off (limp)";
    }

    private static String shortName(Mode m) {
        switch (m) {
            case TR_ONLY: return "TR  ";
            case TL_ONLY: return "TL  ";
            case BOTH:    return "BOTH";
            default:      return "OFF ";
        }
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
