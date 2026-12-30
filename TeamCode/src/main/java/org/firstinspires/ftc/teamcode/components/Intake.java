package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotHardware;

/*
 * =====================================================================================
 *  Intake  (v3)
 *  Owns the two intake motors (no encoders, plain power) and the flower bar servo:
 *    intake     picks pollen up
 *    intake2    carries pollen to the gate, and into the flywheel when feeding
 *    flowerBar  UP, or ENGAGED while gamepad 2 right trigger is held
 *  Settings: RobotConstants.Intake (motor powers/directions, FLOWER_UP, FLOWER_ENGAGED).
 *
 *  Modes (gamepad 2 in the TeleOp, same as MainTeleOp11_20):
 *    OFF      both stopped
 *    COLLECT  intake at INTAKE_POWER, intake2 slowly (INTAKE2_COLLECT_FRACTION) so
 *             pollen waits at the closed gate
 *    REVERSE  both run backwards to spit pollen out
 *
 *  Feeding (same as MainTeleOp11_20 / IntakeSubsystemV2.updateIntake2): while the
 *  gate is open, setFeeding(true) runs intake2 at full INTAKE2_FEED_POWER: toward the
 *  flywheel, even if the intake is OFF, or full backwards if the intake is REVERSE.
 *
 *  Flower bar: setFlowerEngaged(true/false). It is UP at the start (first loop after
 *  PLAY; nothing moves in INIT, FTC rule G403) and goes back UP when the OpMode stops.
 *  It works on its own: the intake mode doesn't change it.
 *
 *  Ramp-full alert (2026-12-26, RobotConstants.Intake FULL_ALERT_*): call updateFullAlert()
 *  once per loop. While COLLECTING (not feeding) it reads the front intake motor's current
 *  every CURRENT_SAMPLE_MS; when it has stayed above FULL_ALERT_AMPS for FULL_ALERT_TIME_MS
 *  it returns true ONCE (the OpMode rumbles the gamepads). It arms again after the current
 *  has been below the limit for 1 s, or when the intake stops, reverses or feeds.
 *  It never stops the intake by itself.
 *
 *  Powers (2026-12-28): from RobotConstants.Intake by default. setPowers(...) lets an OpMode
 *  use its own (the red test autos do, so teammates can tune them there). Nothing else
 *  calls it, so every other OpMode keeps the RobotConstants values.
 *
 *  Same four methods as every v3 subsystem: init(), update(), stop(), addTelemetry().
 * =====================================================================================
 */
public class Intake {

    public enum Mode { OFF, COLLECT, REVERSE }

    private final DcMotorEx intake;
    private final DcMotorEx intake2;
    private final Servo flowerBar;

    private Mode mode = Mode.OFF;
    private boolean feeding = false;
    private boolean flowerEngaged = false;
    private double flowerLastSent = Double.NaN;

    // Motor powers (default RobotConstants.Intake; setPowers() can change them)
    private double intakePower = RobotConstants.Intake.INTAKE_POWER;
    private double intake2CollectFraction = RobotConstants.Intake.INTAKE2_COLLECT_FRACTION;
    private double intake2FeedPower = RobotConstants.Intake.INTAKE2_FEED_POWER;
    // Flower bar ENGAGED position (default RobotConstants.Intake; setFlowerEngagedPos() can change it)
    private double flowerEngagedPos = RobotConstants.Intake.FLOWER_ENGAGED;

    // Ramp-full alert state
    private double intakeAmps = 0;          // last front-intake reading (amps)
    private long nextSampleMs = 0;
    private long aboveSinceMs = 0;          // 0 = not above the limit
    private long belowSinceMs = 0;          // 0 = not below the limit
    private boolean fullAlerted = false;    // already warned for this fill

    public Intake(RobotHardware hw) {
        intake = hw.intake;
        intake2 = hw.intake2;
        flowerBar = hw.flowerBar;
    }

    /**
     * Use these powers instead of RobotConstants.Intake (2026-12-28, for tuning in an OpMode).
     * @param intakePwr            front intake power while collecting (0..1)
     * @param intake2CollectFrac   intake2 while collecting, as a fraction of the intake power
     * @param intake2Feed          intake2 power while feeding (gate open)
     */
    public void setPowers(double intakePwr, double intake2CollectFrac, double intake2Feed) {
        intakePower = intakePwr;
        intake2CollectFraction = intake2CollectFrac;
        intake2FeedPower = intake2Feed;
    }

    /**
     *  Call once in INIT: directions, brake-on-stop, plain power, both motors stopped.
     *  Flower bar UP is only remembered here; the first update() after PLAY sends it.
     */
    public void init() {
        if (intake != null) {
            intake.setDirection(RobotConstants.Intake.INTAKE_DIR);
            intake.setZeroPowerBehavior(RobotConstants.Intake.STOP_BEHAVIOR);
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intake.setPower(0);
        }
        if (intake2 != null) {
            intake2.setDirection(RobotConstants.Intake.INTAKE2_DIR);
            intake2.setZeroPowerBehavior(RobotConstants.Intake.STOP_BEHAVIOR);
            intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intake2.setPower(0);
        }
        mode = Mode.OFF;
        feeding = false;
        flowerEngaged = false;
        flowerLastSent = Double.NaN;    // first update() after PLAY sends UP
        resetFullAlert();
    }

    // ---- Commands ----------------------------------------------------------------

    public void setMode(Mode mode) {
        this.mode = mode;
    }

    public Mode getMode() {
        return mode;
    }

    /** Collect on/off (gamepad 2 A). If reversing, switches to collecting. */
    public void toggleCollect() {
        mode = (mode == Mode.COLLECT) ? Mode.OFF : Mode.COLLECT;
    }

    /** Reverse on/off (gamepad 2 Y). Pressing again stops. */
    public void toggleReverse() {
        mode = (mode == Mode.REVERSE) ? Mode.OFF : Mode.REVERSE;
    }

    /** true = intake2 at full power this loop (gate open): toward the flywheel, or backwards if REVERSE. */
    public void setFeeding(boolean feeding) {
        this.feeding = feeding;
    }

    /** true if intake2 is running at full feed power this loop. */
    public boolean isFeeding() {
        return feeding;
    }

    /** Flower bar: true = ENGAGED, false = UP. */
    public void setFlowerEngaged(boolean engaged) {
        this.flowerEngaged = engaged;
    }

    /** 12/29: lets one OpMode use its own flower bar ENGAGED (down) position; others keep
     *  RobotConstants.Intake.FLOWER_ENGAGED. Lower number = higher bar. */
    public void setFlowerEngagedPos(double pos) {
        this.flowerEngagedPos = pos;
    }

    public boolean isFlowerEngaged() {
        return flowerEngaged;
    }

    // ---- Loop ----------------------------------------------------------------------

    /** Call once per loop: sends this loop's motor powers and the flower bar position. */
    public void update() {
        double p = intakePower;
        double collect2 = intake2CollectFraction * p;

        double intakePower;
        double intake2Power;
        switch (mode) {
            case COLLECT:
                intakePower = p;
                intake2Power = collect2;
                break;
            case REVERSE:
                intakePower = -p;
                intake2Power = -collect2;
                break;
            default: // OFF
                intakePower = 0;
                intake2Power = 0;
        }
        if (feeding) {
            intake2Power = (mode == Mode.REVERSE) ? -intake2FeedPower : intake2FeedPower;
        }

        if (intake != null) intake.setPower(intakePower);
        if (intake2 != null) intake2.setPower(intake2Power);
        sendFlower();
    }

    // ---- Ramp-full alert ------------------------------------------------------------

    /**
     * Call once per loop (after update()). Returns true ONCE when the front intake's current
     * has stayed above FULL_ALERT_AMPS for FULL_ALERT_TIME_MS while collecting.
     */
    public boolean updateFullAlert() {
        if (!RobotConstants.Intake.FULL_ALERT_ENABLED || intake == null
                || mode != Mode.COLLECT || feeding) {
            resetFullAlert();
            return false;
        }
        long now = System.currentTimeMillis();
        if (now < nextSampleMs) return false;
        nextSampleMs = now + RobotConstants.Intake.CURRENT_SAMPLE_MS;

        intakeAmps = intake.getCurrent(CurrentUnit.AMPS);
        if (intakeAmps > RobotConstants.Intake.FULL_ALERT_AMPS) {
            belowSinceMs = 0;
            if (aboveSinceMs == 0) aboveSinceMs = now;
            if (!fullAlerted && now - aboveSinceMs >= RobotConstants.Intake.FULL_ALERT_TIME_MS) {
                fullAlerted = true;
                return true;
            }
        } else {
            aboveSinceMs = 0;
            if (belowSinceMs == 0) belowSinceMs = now;
            if (now - belowSinceMs >= 1000) fullAlerted = false;   // ramp emptied: warn again next time
        }
        return false;
    }

    /** True while the ramp-full alert is on (current high and already warned). */
    public boolean isFullAlert() { return fullAlerted; }

    /** Last front-intake current reading (amps); 0 when not collecting. */
    public double getIntakeAmps() { return intakeAmps; }

    private void resetFullAlert() {
        intakeAmps = 0;
        aboveSinceMs = 0;
        belowSinceMs = 0;
        fullAlerted = false;
    }

    /** Both motors off, flower bar UP. */
    public void stop() {
        mode = Mode.OFF;
        feeding = false;
        flowerEngaged = false;
        if (intake != null) intake.setPower(0);
        if (intake2 != null) intake2.setPower(0);
        sendFlower();
    }

    /**
     *  Two telemetry lines:
     *    Intake:     COLLECT, feeding
     *    Flower bar: UP  pos 0.40   (UP 0.40 / ENGAGED 0.80)
     */
    public void addTelemetry(Telemetry telemetry) {
        if (intake == null || intake2 == null) {
            telemetry.addData("Intake", "MISSING %s%s",
                    intake == null ? "intake " : "", intake2 == null ? "intake2" : "");
        } else {
            String amps = (mode == Mode.COLLECT && !feeding && RobotConstants.Intake.FULL_ALERT_ENABLED)
                    ? String.format(java.util.Locale.US, "  %.1f A%s", intakeAmps,
                            fullAlerted ? "  RAMP FULL" : "")
                    : "";
            telemetry.addData("Intake", "%s%s%s", mode, feeding ? ", feeding" : "", amps);
        }
        if (flowerBar == null) {
            telemetry.addData("Flower bar", "MISSING flowerBar");
        } else {
            telemetry.addData("Flower bar", "%s  pos %.2f   (UP %.2f / ENGAGED %.2f)",
                    flowerEngaged ? "ENGAGED" : "UP", flowerTarget(),
                    RobotConstants.Intake.FLOWER_UP, flowerEngagedPos);
        }
    }

    // ---------------------------------------------------------------------------------

    private double flowerTarget() {
        return flowerEngaged ? flowerEngagedPos : RobotConstants.Intake.FLOWER_UP;
    }

    /** Sends the flower bar position, only when it changes. */
    private void sendFlower() {
        double t = flowerTarget();
        if (flowerBar != null && t != flowerLastSent) {
            flowerBar.setPosition(t);
            flowerLastSent = t;
        }
    }
}
