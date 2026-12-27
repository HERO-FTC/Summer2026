package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.config.RobotConstants.Controls;

import static org.firstinspires.ftc.teamcode.config.RobotConstants.Turret.*;
import org.firstinspires.ftc.teamcode.config.RobotHardware;

/*
 * =====================================================================================
 *  Turret  (v3)
 *  Owns the two turret servos (both Axon MAX), which turn the turret together:
 *      tr = turret servo RIGHT (config "tr"): gets the turret position itself
 *      tl = turret servo LEFT  (config "tl"): faces tr, so it gets the MIRRORED command
 *           tl = 1 - tr + TL_OFFSET      (when TL_MIRRORED is true)
 *  e.g. FRONT 0.21 -> tr 0.21, tl 0.80.
 *
 *  Both servos always stay inside 0..1: the turret position (tr's value) is limited to
 *  the range where tl's mirrored + offset command also fits (see minPosition /
 *  maxPosition). With TL_OFFSET = 0.01 that range is 0.01..1.00. This stops the two servos from
 *  ever being sent different places and pushing against each other at the ends.
 *  Settings: RobotConstants.Turret (presets, step, mirroring) and RobotConstants.Controls
 *  (stick cutoffs, repeat time).
 *
 *  Presets (gamepad 2 dpad in the TeleOp): FRONT, LEFT, RIGHT, DOWN.
 *  Nudge (gamepad 2 right stick left/right): nudgeFromStick(stickX) moves the turret one
 *  NUDGE_STEP per flick, and repeats every TURRET_NUDGE_REPEAT_MS while held.
 *  Pushing the stick RIGHT moves toward the RIGHT preset (same as MainTeleOp11_20).
 *  Later: aiming logic can call setPosition() directly.
 *
 *  Speed limit (RobotConstants.Turret.SPEED_LIMIT_ENABLED / MAX_SPEED_DEG_PER_S): every
 *  command above only sets the TARGET. update() then moves the servos toward it at most
 *  MAX_SPEED_DEG_PER_S, in small steps each loop (using the real time between loops).
 *  With the limit off, update() sends the target straight away, as before.
 *
 *  Same four methods as every v3 subsystem: init(), update(), stop(), addTelemetry().
 * =====================================================================================
 */
public class Turret {

    public enum Preset { FRONT, LEFT, RIGHT, DOWN, MANUAL }

    private final Servo tr;         // turret servo RIGHT, config "tr"
    private final Servo tl;         // turret servo LEFT,  config "tl" (mirrored)

    private double position = FRONT;            // tr's TARGET position (where it is told to go)
    private double sentPosition = Double.NaN;   // tr's position actually being sent (speed-limited)
    private long lastUpdateNs = 0;
    private Preset preset = Preset.FRONT;
    private double lastSentTr = Double.NaN, lastSentTl = Double.NaN;

    // Stick nudge state
    private int stickDirection = 0;             // -1, 0, +1
    private long nextNudgeMs = 0;

    public Turret(RobotHardware hw) {
        tr = hw.turretRight;
        tl = hw.turretLeft;
    }

    /**
     *  Call once in INIT: FRONT is set as the starting position (both servos).
     *  NO servo moves here (FTC rule G403: nothing may move when INIT is pressed between
     *  AUTO and TELEOP). The positions are only remembered; the first update() after
     *  PLAY sends them.
     */
    public void init() {
        preset = Preset.FRONT;
        position = FRONT;
        stickDirection = 0;
        lastSentTr = lastSentTl = Double.NaN;   // first update() after PLAY sends it
        sentPosition = Double.NaN;              // first update() after PLAY goes straight to the target
        lastUpdateNs = 0;
        if (!ENABLED) {                          // not tuned yet: both servos limp, no signal
            limp(tr);
            limp(tl);
        }
    }

    // ---- Commands ----------------------------------------------------------------

    /** Go to a preset (FRONT, LEFT, RIGHT, DOWN). */
    public void goTo(Preset p) {
        double target;
        switch (p) {
            case FRONT: target = FRONT; break;
            case LEFT:  target = LEFT;  break;
            case RIGHT: target = RIGHT; break;
            case DOWN:  target = DOWN;  break;
            default:    return;           // MANUAL is not a target
        }
        position = limit(target);
        preset = p;
    }

    /** Set tr's position directly (for aiming logic later). Kept within the safe range. */
    public void setPosition(double p) {
        position = limit(p);
        preset = Preset.MANUAL;
    }

    /** Lowest turret position where BOTH servos' commands stay inside 0..1. */
    public static double minPosition() {
        // mirrored: tl = 1 - p + offset must be <= 1  ->  p >= offset
        // same:     tl = p + offset must be >= 0      ->  p >= -offset
        return Math.max(0.0, TL_MIRRORED ? TL_OFFSET : -TL_OFFSET);
    }

    /** Highest turret position where BOTH servos' commands stay inside 0..1. */
    public static double maxPosition() {
        // mirrored: tl = 1 - p + offset must be >= 0  ->  p <= 1 + offset
        // same:     tl = p + offset must be <= 1      ->  p <= 1 - offset
        return Math.min(1.0, TL_MIRRORED ? 1.0 + TL_OFFSET : 1.0 - TL_OFFSET);
    }

    /**
     * Gamepad 2 right stick X, every loop. A push past TURRET_STICK_THRESHOLD nudges once;
     * holding it nudges again every TURRET_NUDGE_REPEAT_MS; it counts as released below
     * TURRET_STICK_NEUTRAL.
     */
    public void nudgeFromStick(double stickX) {
        nudgeFromStick(stickX, NUDGE_STEP);
    }

    /** Same as nudgeFromStick(stickX), with a different step (e.g. 0.005 in the aim teacher). */
    public void nudgeFromStick(double stickX, double step) {
        int dir = stickDirection;
        if (stickX >= Controls.TURRET_STICK_THRESHOLD)        dir = 1;
        else if (stickX <= -Controls.TURRET_STICK_THRESHOLD)  dir = -1;
        else if (Math.abs(stickX) <= Controls.TURRET_STICK_NEUTRAL) dir = 0;

        long now = System.currentTimeMillis();
        if (dir != 0 && (dir != stickDirection || now >= nextNudgeMs)) {
            // stick right (+1) lowers the position, toward the RIGHT preset
            setPosition(position - dir * step);
            nextNudgeMs = now + Controls.TURRET_NUDGE_REPEAT_MS;
        }
        stickDirection = dir;
    }

    public double getPosition() { return position; }

    /** tr's position being sent right now (lags the target while the speed limit is moving it). */
    public double getSentPosition() { return Double.isNaN(sentPosition) ? position : sentPosition; }

    /** True while the speed limit is still moving the turret toward its target. */
    public boolean isMoving() { return !Double.isNaN(sentPosition) && sentPosition != position; }

    // ---- Servo value <-> turret angle (measured table RobotConstants.Turret.ANGLE_TR / ANGLE_DEG) ----
    // Degrees: 0 = robot front, + = left (anticlockwise), - = right. Straight lines between
    // the measured points; outside the table, the end point is used.

    /** Turret angle (degrees) for a tr servo value. */
    public static double angleForPosition(double p) {
        return interpolate(ANGLE_TR, ANGLE_DEG, p);
    }

    /** tr servo value for a turret angle (degrees). */
    public static double positionForAngle(double deg) {
        return interpolate(ANGLE_DEG, ANGLE_TR, deg);
    }

    /** Current turret angle (degrees) from the commanded position. */
    public double getAngleDeg() { return angleForPosition(position); }

    private static double interpolate(double[] xs, double[] ys, double x) {
        if (x <= xs[0]) return ys[0];
        int n = xs.length;
        if (x >= xs[n - 1]) return ys[n - 1];
        for (int i = 1; i < n; i++) {
            if (x <= xs[i]) {
                double f = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
                return ys[i - 1] + f * (ys[i] - ys[i - 1]);
            }
        }
        return ys[n - 1];
    }
    public Preset getPreset()   { return preset; }

    // ---- Loop ----------------------------------------------------------------------

    /** Call once per loop: moves toward the target (speed-limited) and sends both servos. */
    public void update() {
        if (!ENABLED) return;      // RobotConstants.Turret.ENABLED = false: send nothing
        long now = System.nanoTime();
        double dt = lastUpdateNs == 0 ? 0.0 : (now - lastUpdateNs) / 1e9;
        lastUpdateNs = now;
        dt = Math.min(dt, 0.1);    // a long pause (e.g. a slow loop) never becomes one big jump

        if (!SPEED_LIMIT_ENABLED || Double.isNaN(sentPosition)) {
            sentPosition = position;                       // no limit, or first send after PLAY
        } else if (sentPosition != position) {
            // Step in DEGREES (the servo table is not a straight line), at most MAX_SPEED * dt
            double cur = angleForPosition(sentPosition);
            double tgt = angleForPosition(position);
            double maxStep = MAX_SPEED_DEG_PER_S * dt;
            if (Math.abs(tgt - cur) <= maxStep) {
                sentPosition = position;                   // close enough: land exactly on target
            } else {
                sentPosition = limit(positionForAngle(cur + Math.signum(tgt - cur) * maxStep));
            }
        }
        send();
    }

    /** Turret holds where it is when the OpMode stops (nothing to switch off). */
    public void stop() {
        stickDirection = 0;
    }

    /** One telemetry line, e.g. "Turret: FRONT  tr 0.21  tl 0.80". */
    public void addTelemetry(Telemetry telemetry) {
        if (!ENABLED) {
            telemetry.addData("Turret", "DISABLED until tuned (RobotConstants.Turret.ENABLED)");
            return;
        }
        if (tr == null || tl == null) {
            telemetry.addData("Turret", "%s  tr %.2f  MISSING %s%s", preset, position,
                    tr == null ? "tr " : "", tl == null ? "tl" : "");
            return;
        }
        if (isMoving()) {
            telemetry.addData("Turret", "%s  tr %.2f -> %.2f  tl %.2f  (moving, limit %.0f deg/s)",
                    preset, sentPosition, position, tlPosition(sentPosition), MAX_SPEED_DEG_PER_S);
        } else {
            telemetry.addData("Turret", "%s  tr %.2f  tl %.2f%s", preset, position,
                    tlPosition(position), SPEED_LIMIT_ENABLED ? "" : "  (no speed limit)");
        }
    }

    // ---------------------------------------------------------------------------------

    /** No signal to this servo, so it goes limp (Axon loss of signal = Release). */
    private static void limp(Servo s) {
        if (s instanceof ServoImplEx) ((ServoImplEx) s).setPwmDisable();
    }

    /** tl's command for a tr position: mirrored if set, plus the offset. */
    private static double tlPosition(double trPos) {
        double p = TL_MIRRORED ? 1.0 - trPos : trPos;
        return clamp01(p + TL_OFFSET);
    }

    /** Sends sentPosition (tr) and its tl partner, only when they change. */
    private void send() {
        double pTr = sentPosition;
        double pTl = tlPosition(pTr);
        if (tr != null && pTr != lastSentTr) { tr.setPosition(pTr); lastSentTr = pTr; }
        if (tl != null && pTl != lastSentTl) { tl.setPosition(pTl); lastSentTl = pTl; }
    }

    private static double limit(double p) {
        return Math.max(minPosition(), Math.min(maxPosition(), p));
    }

    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}
