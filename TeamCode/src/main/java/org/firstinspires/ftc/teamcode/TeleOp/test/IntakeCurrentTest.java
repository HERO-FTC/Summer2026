package org.firstinspires.ftc.teamcode.TeleOp.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotHardware;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.Date;
import java.util.Locale;

/*
 * =====================================================================================
 *  IntakeCurrentTest  (v3 test, 2026-12-26)     Driver Station: "V3 Intake Current Test"
 *  Measures the current (amps) of the two intake motors, to find out whether "ramp is
 *  full" can be seen from the current: when the ramp is full, the next pollen has nowhere
 *  to go, so the motors push against it and their current should rise and stay high.
 *
 *  Only the intake runs. Drive, flywheel and turret are not used. The GATE is held
 *  CLOSED the whole time, so pollen stays in the ramp and it can fill up.
 *
 *  ONE PERSON, GAMEPAD 1
 *    A                 intake COLLECT on / off
 *    Y                 intake REVERSE on / off (to empty the ramp)
 *    right trigger     flower bar down (ENGAGED) while held, as in the TeleOp
 *    B                 reset the max values on screen
 *    dpad up / down    BALLS in the ramp: +1 / -1 (type what you see; goes into the log)
 *    dpad left         balls back to 0
 *
 *  SCREEN (both motors): amps now, average over the last 0.5 s, max since B, and how long
 *  the average has stayed above TEST_FULL_AMPS (a first guess, only shown, nothing stops).
 *
 *  LOG FILE: /sdcard/FIRST/biobuzz/intake_balls.csv, one file that keeps growing (each
 *  run adds to the end, with the run's start time in every row). 20 rows per second:
 *  run, time_s, balls, mode, flower, intake power, intake2 power, intake amps,
 *  intake2 amps, battery volts. Send it to Claude to pick the "full" limit and time.
 *  (2026-12-26: the ball count replaced the EMPTY / ONE / FULL label, so this is a new
 *  file; the old intake_current.csv is left as it was.)
 *
 *  Amps are read 20 times a second (each reading is a separate message to the hub).
 *  INIT moves nothing (G403).
 * =====================================================================================
 */
// 2026-12-27: hidden from the Driver Station (only the two AutoAim tests are shown).
// Delete the @Disabled line below to show it again.
@Disabled
@TeleOp(name = "V3 Intake Current Test", group = "v3 Test")
public class IntakeCurrentTest extends LinearOpMode {

    private static final String LOG_FILE = "/sdcard/FIRST/biobuzz/intake_balls.csv";
    private static final int MAX_BALLS = 6;
    private static final long SAMPLE_MS = 50;          // 20 readings per second
    private static final long AVG_WINDOW_MS = 500;     // average over the last 0.5 s
    /** First guess only: the screen shows how long the average stays above this. */
    private static final double TEST_FULL_AMPS = 4.0;

    @Override
    public void runOpMode() {
        RobotHardware hw = new RobotHardware(hardwareMap);
        Intake intake = new Intake(hw);
        intake.init();        // motors stopped; after PLAY: flower bar UP

        Edge a = new Edge(), y = new Edge(), b = new Edge();
        Edge up = new Edge(), left = new Edge(), down = new Edge();

        Meter m1 = new Meter("intake", hw.intake);
        Meter m2 = new Meter("intake2", hw.intake2);

        while (opModeInInit()) {
            telemetry.addLine("V3 Intake Current Test ready (intake only, gate held CLOSED)");
            telemetry.addLine("A collect  Y reverse  RT flower down  B reset max");
            telemetry.addLine("dpad up/down: balls in ramp +1/-1, dpad left: balls = 0");
            telemetry.addData("Log", LOG_FILE);
            hw.addTelemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) return;

        String run = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
        PrintWriter log = openLog();
        String logStatus = log != null ? "recording to " + LOG_FILE : "NOT recording (can't open " + LOG_FILE + ")";
        int balls = 0;
        long start = System.currentTimeMillis();
        long nextSample = start;
        long nextFlush = start + 1000;
        double volts = batteryVolts();

        try {
            while (opModeIsActive()) {
                // Buttons
                if (a.pressed(gamepad1.a || gamepad1.cross))     intake.toggleCollect();
                if (y.pressed(gamepad1.y || gamepad1.triangle))  intake.toggleReverse();
                if (b.pressed(gamepad1.b || gamepad1.circle))    { m1.resetMax(); m2.resetMax(); }
                if (up.pressed(gamepad1.dpad_up))     balls = Math.min(MAX_BALLS, balls + 1);
                if (down.pressed(gamepad1.dpad_down)) balls = Math.max(0, balls - 1);
                if (left.pressed(gamepad1.dpad_left)) balls = 0;
                intake.setFlowerEngaged(gamepad1.right_trigger > RobotConstants.Controls.TRIGGER_PRESSED);
                intake.setFeeding(false);

                // Gate held closed so pollen stays in the ramp
                if (hw.gate != null) hw.gate.setPosition(RobotConstants.Shooter.GATE_CLOSED);
                intake.update();

                // Read the amps 20 times a second, and log a row each time
                long now = System.currentTimeMillis();
                if (now >= nextSample) {
                    nextSample = now + SAMPLE_MS;
                    m1.sample(now);
                    m2.sample(now);
                    volts = batteryVolts();
                    if (log != null) {
                        log.printf(Locale.US, "%s,%.2f,%d,%s,%s,%.2f,%.2f,%.3f,%.3f,%.2f%n",
                                run, (now - start) / 1000.0, balls, intake.getMode(),
                                intake.isFlowerEngaged() ? "DOWN" : "UP",
                                m1.power(), m2.power(), m1.now, m2.now, volts);
                    }
                }
                if (log != null && now >= nextFlush) { log.flush(); nextFlush = now + 1000; }

                // Screen
                telemetry.addData("Balls in ramp", "%d   (dpad up +1, down -1, left = 0)", balls);
                telemetry.addData("Intake", "%s   flower %s", intake.getMode(),
                        intake.isFlowerEngaged() ? "DOWN" : "UP");
                m1.addTelemetry(telemetry, now);
                m2.addTelemetry(telemetry, now);
                telemetry.addData("Battery", "%.2f V", volts);
                telemetry.addData("Log", logStatus);
                telemetry.addLine("A collect  Y reverse  RT flower  B reset max  dpad balls");
                telemetry.update();
            }
        } finally {
            intake.stop();
            if (log != null) log.close();
        }
    }

    // =================================================================================

    /** One motor's current: now, 0.5 s average, max, time the average stays above TEST_FULL_AMPS. */
    private static class Meter {
        final String name;
        final DcMotorEx motor;
        double now = 0, max = 0;
        private final ArrayDeque<double[]> window = new ArrayDeque<>();   // {time ms, amps}
        private double sum = 0;
        private long highSince = 0;     // 0 = average not above the limit

        Meter(String name, DcMotorEx motor) { this.name = name; this.motor = motor; }

        void sample(long t) {
            if (motor == null) return;
            now = motor.getCurrent(CurrentUnit.AMPS);
            max = Math.max(max, now);
            window.addLast(new double[] { t, now });
            sum += now;
            while (!window.isEmpty() && t - window.peekFirst()[0] > AVG_WINDOW_MS) sum -= window.removeFirst()[1];
            if (avg() > TEST_FULL_AMPS) { if (highSince == 0) highSince = t; } else highSince = 0;
        }

        double avg() { return window.isEmpty() ? 0 : sum / window.size(); }

        double power() { return motor == null ? 0 : motor.getPower(); }

        void resetMax() { max = 0; }

        void addTelemetry(org.firstinspires.ftc.robotcore.external.Telemetry tel, long t) {
            if (motor == null) { tel.addData(name, "MISSING"); return; }
            tel.addData(name, "%.2f A  (avg %.2f, max %.2f)  power %.2f  above %.1f A: %.1f s",
                    now, avg(), max, power(), TEST_FULL_AMPS,
                    highSince == 0 ? 0.0 : (t - highSince) / 1000.0);
        }
    }

    /** Opens the log for adding rows (header if the file is new). null if it can't. */
    private static PrintWriter openLog() {
        try {
            File f = new File(LOG_FILE);
            File dir = f.getParentFile();
            if (dir != null && !dir.exists() && !dir.mkdirs()) return null;
            boolean isNew = !f.exists() || f.length() == 0;
            PrintWriter w = new PrintWriter(new FileWriter(f, true));
            if (isNew) w.println("run,time_s,balls,mode,flower,intake_power,intake2_power,intake_a,intake2_a,battery_v");
            return w;
        } catch (IOException e) {
            return null;
        }
    }

    /** Lowest battery voltage the hubs report (0 if none found). */
    private double batteryVolts() {
        double v = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double r = s.getVoltage();
            if (r > 0) v = Math.min(v, r);
        }
        return Double.isInfinite(v) ? 0.0 : v;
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
