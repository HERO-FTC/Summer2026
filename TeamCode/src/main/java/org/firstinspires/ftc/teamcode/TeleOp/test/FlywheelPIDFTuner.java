package org.firstinspires.ftc.teamcode.TeleOp.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotHardware;

import java.util.Locale;

/*
 * =====================================================================================
 *  FlywheelPIDFTuner  (v3 test)       Driver Station: "V3 Flywheel PIDF Tuner"
 *  Tune the velocity PIDF of the two outtake motors (outtakeTop + outtakeBottom, one
 *  shared shaft) and MEASURE how well each setting works:
 *    - spin-up: time to reach the target speed, time to settle, overshoot,
 *      steady error and wobble
 *    - shot recovery: how far the speed drops when pollen goes through, and how long
 *      it takes to get back
 *  PIDF values change LIVE (both motors get the same values). When you like them,
 *  put them in RobotConstants.Shooter KP / KI / KD / KF so the V3 TeleOp uses them.
 *
 *  ONE DRIVER, GAMEPAD 1
 *    A               spin-up TEST: from stopped to the target, timed (if the flywheel
 *                    is running, it coasts down first, then the test starts by itself)
 *    Y               spin at the target and hold it (timed too if it was stopped).
 *                    Changing the target while it spins also times that step.
 *    B               stop the flywheel
 *    X (hold)        FEED: gate open + intakes run, to shoot pollen and measure recovery
 *    bumpers         choose the line to change: Target, P, I, D, F
 *    dpad up/down    change it by one step
 *    dpad right/left step x10 / step /10
 *    start/options   MEASURE MAX SPEED (full power for 3 s), then set
 *                    F = 32767 / max ticks per second, P = 0.1 F, I = 0.1 P, D = 0
 *                    (a common starting point)
 *    back/share      PIDF back to what it was at the start
 *  Every test result also goes to the robot log, tag "FlywheelTuner".
 *
 *  HOW TO TUNE (see the guide page for more)
 *    1. Start/options: measure max speed. That sets F and a starting P / I.
 *    2. A: spin-up test. F alone should get close to the target; P fixes the rest.
 *    3. Raise P until it reaches the target quickly; lower it if it overshoots a lot
 *       or the speed wobbles. Raise I a little only if it settles below the target.
 *       D usually stays 0.
 *    4. Spin at the target and hold X to shoot: aim for a small dip and a quick
 *       recovery, since that decides how fast you can shoot again.
 *
 *  "Reached" = both motors within RobotConstants.Shooter.AT_SPEED_TOLERANCE (5%).
 *  "Settled" = stays within it for SETTLE_MS. Nothing moves in INIT.
 * =====================================================================================
 */
// 2026-12-27: hidden from the Driver Station (only the two AutoAim tests are shown).
// Delete the @Disabled line below to show it again.
@Disabled
@TeleOp(name = "V3 Flywheel PIDF Tuner", group = "v3 Test")
public class FlywheelPIDFTuner extends LinearOpMode {

    private static final double TICKS_PER_REV = RobotConstants.Shooter.TICKS_PER_REV;
    private static final double MAX_RPM = RobotConstants.Shooter.MAX_RPM;
    private static final double TOLERANCE = RobotConstants.Shooter.AT_SPEED_TOLERANCE;
    private static final long SETTLE_MS = 300;          // must stay in tolerance this long
    private static final long STEADY_MS = 1000;         // then measure steady error / wobble
    private static final long TEST_TIMEOUT_MS = 6000;   // give up if not settled by then
    private static final long RECOVER_MS = 150;         // back in tolerance this long = recovered
    private static final long MAX_MEASURE_MS = 3000;
    private static final double STOPPED_RPM = 100;

    private enum State { OFF, SPIN_DOWN, TESTING, STEADY, HOLDING, MEASURING_MAX }
    private enum Line { TARGET, P, I, D, F }

    private DcMotorEx top, bottom;
    private Intake intake;
    private RobotHardware hw;

    private State state = State.OFF;
    private Line line = Line.TARGET;

    // Live values
    private double targetRpm = RobotConstants.Shooter.DEFAULT_SPEED_PERCENT / 100.0 * MAX_RPM;
    private double kp, ki, kd, kf;
    private double startP, startI, startD, startF;
    private final double[] step = {100, 1.0, 0.1, 0.1, 0.5};   // per Line
    private double sentP = Double.NaN, sentI, sentD, sentF;

    // Measurements this loop
    private double rpmTop, rpmBottom, rpm;   // rpm = average (one shaft)

    // Spin-up test
    private long testStart, reachedAt, inBandSince, steadyStart;
    private double testFromRpm, peakRpm, steadySum, steadyMin, steadyMax;
    private int steadyCount;
    private String lastTest = "none yet (press A)";

    // Shot recovery
    private boolean dipping = false;
    private long dipStart, backInBandSince;
    private double dipMin;
    private String lastDip = "none yet (spin, then hold X)";

    // Max speed measurement
    private long maxStart;
    private double maxTicks;
    private String lastMax = "not measured (start/options)";

    private double lastGate = Double.NaN;

    @Override
    public void runOpMode() {
        hw = new RobotHardware(hardwareMap);
        top = hw.outtakeTop;
        bottom = hw.outtakeBottom;
        intake = new Intake(hw);
        intake.init();

        // Motors set up, but held at 0 (nothing moves in INIT)
        for (DcMotorEx m : new DcMotorEx[]{top, bottom}) {
            if (m == null) continue;
            m.setZeroPowerBehavior(RobotConstants.Shooter.STOP_BEHAVIOR);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setVelocity(0);
        }
        if (top != null) top.setDirection(RobotConstants.Shooter.OUTTAKE_TOP_DIR);
        if (bottom != null) bottom.setDirection(RobotConstants.Shooter.OUTTAKE_BOTTOM_DIR);

        // Starting PIDF: RobotConstants if set, otherwise the hub's current values
        DcMotorEx ref = top != null ? top : bottom;
        PIDFCoefficients c = ref != null ? ref.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER) : null;
        kp = pick(RobotConstants.Shooter.KP, c == null ? 10 : c.p);
        ki = pick(RobotConstants.Shooter.KI, c == null ? 3 : c.i);
        kd = pick(RobotConstants.Shooter.KD, c == null ? 0 : c.d);
        kf = pick(RobotConstants.Shooter.KF, c == null ? 0 : c.f);
        startP = kp; startI = ki; startD = kd; startF = kf;

        Edge a = new Edge(), b = new Edge(), y = new Edge(), start = new Edge(), back = new Edge();
        Edge rb = new Edge(), lb = new Edge(), up = new Edge(), down = new Edge(), right = new Edge(), left = new Edge();

        while (opModeInInit()) {
            telemetry.addLine("V3 Flywheel PIDF Tuner - nothing moves until PLAY");
            if (top == null || bottom == null) {
                telemetry.addLine("WARNING: missing " + (top == null ? RobotConstants.Names.OUTTAKE_TOP + " " : "")
                        + (bottom == null ? RobotConstants.Names.OUTTAKE_BOTTOM : ""));
            }
            telemetry.addData("Starting PIDF", "P %.3f  I %.3f  D %.3f  F %.3f", kp, ki, kd, kf);
            telemetry.update();
        }
        if (isStopRequested()) return;

        applyPidf();
        try {
            while (opModeIsActive()) {
                hw.clearBulkCache();
                long now = System.currentTimeMillis();
                readRpm();

                // ---- Choose and change values ----
                if (rb.pressed(gamepad1.right_bumper)) line = Line.values()[(line.ordinal() + 1) % Line.values().length];
                if (lb.pressed(gamepad1.left_bumper))  line = Line.values()[(line.ordinal() + Line.values().length - 1) % Line.values().length];
                int s = line.ordinal();
                if (right.pressed(gamepad1.dpad_right)) step[s] *= 10;
                if (left.pressed(gamepad1.dpad_left))   step[s] /= 10;
                double change = 0;
                if (up.pressed(gamepad1.dpad_up))     change += step[s];
                if (down.pressed(gamepad1.dpad_down)) change -= step[s];
                if (change != 0) changeLine(change, now);
                if (back.pressed(gamepad1.back || gamepad1.share)) {
                    kp = startP; ki = startI; kd = startD; kf = startF;
                }
                applyPidf();

                // ---- Run / stop ----
                if (b.pressed(gamepad1.b || gamepad1.circle)) stopFlywheel();
                if (y.pressed(gamepad1.y || gamepad1.triangle) && state != State.MEASURING_MAX) {
                    setVelocity(targetRpm);
                    if (state == State.OFF) startTest(now); else state = State.HOLDING;
                }
                if (a.pressed(gamepad1.a || gamepad1.cross) && state != State.MEASURING_MAX) {
                    if (rpm > STOPPED_RPM) { setVelocity(0); state = State.SPIN_DOWN; }
                    else { setVelocity(targetRpm); startTest(now); }
                }
                if (start.pressed(gamepad1.start || gamepad1.options)) startMaxMeasure(now);

                // ---- Feed (shoot) while X is held ----
                boolean feed = gamepad1.x || gamepad1.square;
                double gate = feed ? RobotConstants.Shooter.GATE_OPEN : RobotConstants.Shooter.GATE_CLOSED;
                if (hw.gate != null && gate != lastGate) { hw.gate.setPosition(gate); lastGate = gate; }
                intake.setMode(feed ? Intake.Mode.COLLECT : Intake.Mode.OFF);
                intake.setFeeding(feed);
                intake.update();

                // ---- State machine ----
                switch (state) {
                    case SPIN_DOWN:
                        if (rpm <= STOPPED_RPM) { setVelocity(targetRpm); startTest(now); }
                        break;
                    case TESTING:  updateTest(now); break;
                    case STEADY:   updateSteady(now); break;
                    case HOLDING:  updateDip(now); break;
                    case MEASURING_MAX: updateMaxMeasure(now); break;
                    default: break;
                }

                showTelemetry();
            }
        } finally {
            setVelocity(0);
            intake.stop();
            if (hw.gate != null) hw.gate.setPosition(RobotConstants.Shooter.GATE_CLOSED);
        }
    }

    // ================================================================= measurements

    private void readRpm() {
        rpmTop = top != null ? top.getVelocity() * 60.0 / TICKS_PER_REV : 0;
        rpmBottom = bottom != null ? bottom.getVelocity() * 60.0 / TICKS_PER_REV : 0;
        int n = (top != null ? 1 : 0) + (bottom != null ? 1 : 0);
        rpm = n == 0 ? 0 : (rpmTop + rpmBottom) / n;
    }

    private boolean inBand() {
        double tol = TOLERANCE * targetRpm;
        boolean t = top == null || Math.abs(rpmTop - targetRpm) <= tol;
        boolean bt = bottom == null || Math.abs(rpmBottom - targetRpm) <= tol;
        return t && bt;
    }

    private void startTest(long now) {
        state = State.TESTING;
        testStart = now;
        testFromRpm = rpm;
        reachedAt = 0;
        inBandSince = 0;
        peakRpm = rpm;
        dipping = false;
    }

    private void updateTest(long now) {
        boolean rising = targetRpm >= testFromRpm;
        peakRpm = rising ? Math.max(peakRpm, rpm) : Math.min(peakRpm, rpm);
        if (inBand()) {
            if (reachedAt == 0) reachedAt = now;
            if (inBandSince == 0) inBandSince = now;
            if (now - inBandSince >= SETTLE_MS) {           // settled: now measure steady
                state = State.STEADY;
                steadyStart = now;
                steadySum = 0; steadyCount = 0;
                steadyMin = Double.MAX_VALUE; steadyMax = -Double.MAX_VALUE;
            }
        } else {
            inBandSince = 0;
        }
        if (state == State.TESTING && now - testStart > TEST_TIMEOUT_MS) {
            lastTest = String.format(Locale.US, "%.0f->%.0f rpm: NOT settled in %.1f s (%s)",
                    testFromRpm, targetRpm, TEST_TIMEOUT_MS / 1000.0,
                    reachedAt == 0 ? "never reached: raise F or P" : "reached but wobbles: lower P / I");
            log(lastTest);
            state = State.HOLDING;
        }
    }

    private void updateSteady(long now) {
        steadySum += rpm; steadyCount++;
        steadyMin = Math.min(steadyMin, rpm);
        steadyMax = Math.max(steadyMax, rpm);
        if (now - steadyStart >= STEADY_MS) {
            boolean rising = targetRpm >= testFromRpm;
            double over = rising ? peakRpm - targetRpm : targetRpm - peakRpm;
            double overPct = targetRpm > 0 ? Math.max(0, over) / targetRpm * 100 : 0;
            double mean = steadySum / Math.max(1, steadyCount);
            lastTest = String.format(Locale.US,
                    "%.0f->%.0f rpm: reached %.2f s, settled %.2f s, overshoot %.1f%%, steady err %+.0f rpm, wobble +/-%.0f rpm",
                    testFromRpm, targetRpm, (reachedAt - testStart) / 1000.0, (inBandSince - testStart) / 1000.0,
                    overPct, mean - targetRpm, (steadyMax - steadyMin) / 2);
            log(lastTest);
            state = State.HOLDING;
        }
    }

    /** While holding speed: a drop below the band (a shot) starts a dip; back in band = recovered. */
    private void updateDip(long now) {
        double tol = TOLERANCE * targetRpm;
        if (!dipping) {
            if (rpm < targetRpm - tol) {
                dipping = true;
                dipStart = now;
                dipMin = rpm;
                backInBandSince = 0;
            }
        } else {
            dipMin = Math.min(dipMin, rpm);
            if (inBand()) {
                if (backInBandSince == 0) backInBandSince = now;
                if (now - backInBandSince >= RECOVER_MS) {
                    lastDip = String.format(Locale.US, "dropped %.0f rpm (to %.0f), back in %.2f s",
                            targetRpm - dipMin, dipMin, (backInBandSince - dipStart) / 1000.0);
                    log("shot: " + lastDip);
                    dipping = false;
                }
            } else {
                backInBandSince = 0;
            }
        }
    }

    private void startMaxMeasure(long now) {
        state = State.MEASURING_MAX;
        maxStart = now;
        maxTicks = 0;
        for (DcMotorEx m : new DcMotorEx[]{top, bottom}) {
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(1.0);
        }
    }

    private void updateMaxMeasure(long now) {
        if (now - maxStart > MAX_MEASURE_MS / 2) {               // ignore the first half (spin-up)
            maxTicks = Math.max(maxTicks, rpm * TICKS_PER_REV / 60.0);
        }
        if (now - maxStart >= MAX_MEASURE_MS) {
            for (DcMotorEx m : new DcMotorEx[]{top, bottom}) {
                if (m == null) continue;
                m.setPower(0);
                m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                m.setVelocity(0);
            }
            if (maxTicks > 0) {
                kf = 32767.0 / maxTicks;
                kp = 0.1 * kf;
                ki = 0.1 * kp;
                kd = 0;
                lastMax = String.format(Locale.US, "max %.0f rpm (%.0f ticks/s) -> F %.3f, P %.3f, I %.4f, D 0",
                        maxTicks * 60.0 / TICKS_PER_REV, maxTicks, kf, kp, ki);
            } else {
                lastMax = "no speed measured: check motors / encoders";
            }
            log("max: " + lastMax);
            sentP = Double.NaN;      // force the new values out
            applyPidf();
            state = State.OFF;
        }
    }

    // ================================================================= helpers

    private void changeLine(double change, long now) {
        switch (line) {
            case TARGET:
                targetRpm = Math.max(0, Math.min(MAX_RPM, targetRpm + change));
                if (state == State.HOLDING || state == State.STEADY || state == State.TESTING) {
                    setVelocity(targetRpm);
                    startTest(now);                   // time the step to the new target
                }
                break;
            case P: kp = Math.max(0, kp + change); break;
            case I: ki = Math.max(0, ki + change); break;
            case D: kd = Math.max(0, kd + change); break;
            case F: kf = Math.max(0, kf + change); break;
        }
    }

    private void applyPidf() {
        if (kp == sentP && ki == sentI && kd == sentD && kf == sentF) return;
        for (DcMotorEx m : new DcMotorEx[]{top, bottom}) {
            if (m != null) m.setVelocityPIDFCoefficients(kp, ki, kd, kf);
        }
        sentP = kp; sentI = ki; sentD = kd; sentF = kf;
    }

    private void setVelocity(double rpmTarget) {
        double ticks = rpmTarget * TICKS_PER_REV / 60.0;
        for (DcMotorEx m : new DcMotorEx[]{top, bottom}) {
            if (m != null) m.setVelocity(ticks);
        }
    }

    private void stopFlywheel() {
        if (state == State.MEASURING_MAX) {
            for (DcMotorEx m : new DcMotorEx[]{top, bottom}) {
                if (m == null) continue;
                m.setPower(0);
                m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
            lastMax = "stopped before it finished";
        }
        setVelocity(0);
        state = State.OFF;
        dipping = false;
    }

    private void showTelemetry() {
        telemetry.addData("Flywheel", "%s   shaft %.0f rpm (top %.0f / bottom %.0f)", state, rpm, rpmTop, rpmBottom);
        if (top != null && bottom != null && targetRpm > 0 && state != State.OFF
                && Math.abs(rpmTop - rpmBottom) > RobotConstants.Shooter.MOTOR_MISMATCH_LIMIT * targetRpm) {
            telemetry.addLine("WARNING: top and bottom disagree - check directions / encoders");
        }
        telemetry.addLine(mark(Line.TARGET) + String.format(Locale.US, "Target %.0f rpm   (step %s)", targetRpm, fmt(step[0])));
        if (maxTicks > 0 && targetRpm > 0.95 * maxTicks * 60.0 / TICKS_PER_REV) {
            telemetry.addLine("WARNING: target is at/above the measured max speed - it can't hold it");
        }
        telemetry.addLine(mark(Line.P) + String.format(Locale.US, "P %.4f   (step %s)", kp, fmt(step[1])));
        telemetry.addLine(mark(Line.I) + String.format(Locale.US, "I %.4f   (step %s)", ki, fmt(step[2])));
        telemetry.addLine(mark(Line.D) + String.format(Locale.US, "D %.4f   (step %s)", kd, fmt(step[3])));
        telemetry.addLine(mark(Line.F) + String.format(Locale.US, "F %.4f   (step %s)", kf, fmt(step[4])));
        telemetry.addData("Spin-up", lastTest);
        telemetry.addData("Shot", lastDip);
        telemetry.addData("Max speed", lastMax);
        telemetry.addLine("A test  Y spin  B stop  X feed  bumpers pick  dpad change/step  start max  back reset");
        telemetry.update();
    }

    private String mark(Line l) { return l == line ? "> " : "   "; }

    private static String fmt(double v) {
        return (v >= 1 && v == Math.rint(v)) ? String.format(Locale.US, "%.0f", v) : String.format(Locale.US, "%.4g", v);
    }

    private void log(String what) {
        RobotLog.ii("FlywheelTuner", String.format(Locale.US, "%s | P %.4f I %.4f D %.4f F %.4f", what, kp, ki, kd, kf));
    }

    private static double pick(Double constant, double fallback) {
        return constant != null ? constant : fallback;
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
