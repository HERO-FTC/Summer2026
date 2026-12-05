package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.config.TurretLookupConstants.*;

/*
 * =====================================================================================
 *  TurretLookupAim
 *  Aims the turret servo at one cell from a LOOKUP TABLE.
 *  Inputs: robot X and heading (from PinpointPose). Y is ignored on purpose.
 *  Table + settings: config/TurretLookupConstants.java.
 * =====================================================================================
 *
 *  THE TABLE (4 headings x 4 presets):
 *                     P1(x=0)  P2(x=60)  P3(x=108)  P4(x=144)
 *     heading   0°     [ ]       [ ]        [ ]        [ ]
 *     heading  90°     [ ]       [ ]        [ ]        [ ]
 *     heading 180°     [ ]       [ ]        [ ]        [ ]
 *     heading 270°     [ ]       [ ]        [ ]        [ ]
 *
 *  HOW THE BLEND WORKS
 *  Step 1 -- along X, inside one heading row:
 *     find the two presets X is between, t = how far between them (0..1),
 *     value = first + t * (second - first).
 *     Example: x = 30 is halfway from P1 (x=0) to P2 (x=60) -> halfway between their values.
 *  Step 2 -- between the two closest heading rows:
 *     heading 30° is 1/3 of the way from 0° to 90° -> 2/3 of row 0° + 1/3 of row 90°.
 *     Past 270° it wraps to row 0° (315° = halfway between 270° and 0°).
 *  X below P1 -> P1 value; X above P4 -> P4 value.
 *
 *  SAFETY
 *   - Table is checked when this object is created (and on validate()). If it is broken
 *     (wrong size, X not increasing, values outside 0..1, NaN), update() refuses to aim
 *     and HOLDS the turret; the problems are shown in telemetry.
 *   - Bad inputs (NaN/Infinity) -> hold.
 *   - Output is always clamped to SERVO_MIN..SERVO_MAX.
 *   - Speed-limited to MAX_STEP_PER_LOOP per loop; tiny changes are not re-sent.
 *   - PWM range is set explicitly on every run.
 *
 *  Usage (every loop):
 *    if (pose.update()) aim.update(pose.getX(), pose.getHeadingDeg());   // else it holds
 * =====================================================================================
 */
public class TurretLookupAim {

    private final ServoImplEx servo;

    private double lastSent = Double.NaN;     // last position actually sent to the servo
    private double current = Double.NaN;      // rate-limited position we're at
    private double lastTarget = Double.NaN;   // what the table asked for
    private boolean enabled = true;
    private List<String> problems = new ArrayList<>();

    public TurretLookupAim(HardwareMap hardwareMap) {
        servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);
        servo.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        validate();
    }

    // =================================================================================
    //  MAIN API
    // =================================================================================

    /**
     * Aim from the table. Call once per loop with a FRESH pose.
     * @param x          robot X, inches
     * @param headingDeg robot heading, degrees (any range)
     * @return the servo position now commanded (NaN if nothing has been sent yet)
     */
    public double update(double x, double headingDeg) {
        if (!problems.isEmpty()) return lastSent;               // broken table -> hold
        if (!isFinite(x) || !isFinite(headingDeg)) return lastSent;   // bad input -> hold

        double target = blended(x, headingDeg);
        if (!isFinite(target)) return lastSent;
        lastTarget = clamp(target, SERVO_MIN, SERVO_MAX);

        if (!isFinite(current)) current = lastTarget;           // first call: go straight there
        current += clamp(lastTarget - current, -MAX_STEP_PER_LOOP, MAX_STEP_PER_LOOP);
        send(current);
        return lastSent;
    }

    /** Jump straight to the table value (no speed limit). Use right after a pose reset. */
    public double snap(double x, double headingDeg) {
        current = Double.NaN;
        return update(x, headingDeg);
    }

    /** Set the servo directly (used by the tuner). Clamped to the soft limits. */
    public void setManual(double position) {
        double p = clamp(position, SERVO_MIN, SERVO_MAX);
        current = p;
        lastTarget = p;
        send(p);
    }

    /** Turn the servo signal off (limp, no holding torque) or back on. */
    public void setEnabled(boolean on) {
        if (on == enabled) return;
        enabled = on;
        if (on) {
            servo.setPwmEnable();
            lastSent = Double.NaN;           // force the next position to be re-sent
        } else {
            servo.setPwmDisable();
        }
    }

    /** Re-check the table (call after editing SPOT_X / SERVO live). */
    public List<String> validate() {
        problems = checkTable();
        return problems;
    }

    public boolean isTableValid() { return problems.isEmpty(); }
    public List<String> getProblems() { return problems; }
    public boolean isEnabled() { return enabled; }
    public double getLastSent() { return lastSent; }
    public double getLastTarget() { return lastTarget; }

    /** Adds turret status lines to telemetry. */
    public void addTelemetry(Telemetry t) {
        t.addData("Turret servo", isFinite(lastSent) ? String.format("%.3f", lastSent) : "-");
        if (!enabled) t.addLine("Turret PWM OFF (limp)");
        for (String p : problems) t.addLine("TABLE ERROR: " + p);
    }

    // =================================================================================
    //  TABLE MATH (pure, no hardware)
    // =================================================================================

    /** Blended servo value for this X and heading. */
    public static double blended(double x, double headingDeg) {
        double h = normalizeDeg(headingDeg);                       // 0 <= h < 360

        int lo = 3;                                                // row just below h
        for (int i = 0; i < 4; i++) if (h >= HEADING_DEG[i]) lo = i;
        int hi = (lo + 1) % 4;                                     // row just above h
        double hiDeg = (hi == 0) ? 360 : HEADING_DEG[hi];          // wrap 0° -> 360°
        double t = (h - HEADING_DEG[lo]) / (hiDeg - HEADING_DEG[lo]);

        double vLo = blendRow(lo, x);
        double vHi = blendRow(hi, x);
        return vLo + t * (vHi - vLo);
    }

    /** Blend along X inside one heading row. */
    public static double blendRow(int row, double x) {
        double[] xs = SPOT_X[row];
        double[] vs = SERVO[row];
        if (x <= xs[0]) return vs[0];
        if (x >= xs[3]) return vs[3];
        for (int i = 0; i < 3; i++) {
            if (x <= xs[i + 1]) {
                double t = (x - xs[i]) / (xs[i + 1] - xs[i]);      // validated: span > 0
                return vs[i] + t * (vs[i + 1] - vs[i]);
            }
        }
        return vs[3];
    }

    /** Index 0..3 of the heading row closest to this heading. */
    public static int nearestHeadingRow(double headingDeg) {
        int best = 0;
        double bestDiff = Double.MAX_VALUE;
        for (int i = 0; i < 4; i++) {
            double d = degreesFromRow(headingDeg, i);
            if (d < bestDiff) { bestDiff = d; best = i; }
        }
        return best;
    }

    /** Degrees between this heading and a row's heading (0..180). */
    public static double degreesFromRow(double headingDeg, int row) {
        double d = Math.abs(normalizeDeg(headingDeg) - HEADING_DEG[row]);
        return Math.min(d, 360 - d);
    }

    /** Any angle -> 0 <= angle < 360. */
    public static double normalizeDeg(double deg) {
        double h = deg % 360;
        return (h < 0) ? h + 360 : h;
    }

    /** Returns a list of problems with the table (empty = OK). */
    public static List<String> checkTable() {
        List<String> out = new ArrayList<>();
        if (HEADING_DEG.length != 4) out.add("HEADING_DEG must have 4 entries");
        if (SPOT_X == null || SPOT_X.length != 4) { out.add("SPOT_X must have 4 rows"); return out; }
        if (SERVO == null || SERVO.length != 4) { out.add("SERVO must have 4 rows"); return out; }
        for (int r = 0; r < 4; r++) {
            String row = (int) HEADING_DEG[r] + "° row";
            if (SPOT_X[r] == null || SPOT_X[r].length != 4) { out.add("SPOT_X " + row + " needs 4 values"); continue; }
            if (SERVO[r] == null || SERVO[r].length != 4) { out.add("SERVO " + row + " needs 4 values"); continue; }
            for (int p = 0; p < 4; p++) {
                if (!isFinite(SPOT_X[r][p])) out.add("SPOT_X " + row + " P" + (p + 1) + " is not a number");
                if (!isFinite(SERVO[r][p]) || SERVO[r][p] < 0 || SERVO[r][p] > 1)
                    out.add("SERVO " + row + " P" + (p + 1) + " must be 0..1");
            }
            for (int p = 0; p < 3; p++) {
                if (!(SPOT_X[r][p] < SPOT_X[r][p + 1]))
                    out.add("SPOT_X " + row + ": P" + (p + 1) + " must be < P" + (p + 2));
            }
        }
        return out;
    }

    // =================================================================================

    private void send(double position) {
        if (!enabled) setEnabled(true);
        if (!isFinite(lastSent) || Math.abs(position - lastSent) >= SEND_THRESHOLD) {
            servo.setPosition(position);       // servo HOLDS this until told otherwise
            lastSent = position;
        }
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
