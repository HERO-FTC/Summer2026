package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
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

    public Intake(RobotHardware hw) {
        intake = hw.intake;
        intake2 = hw.intake2;
        flowerBar = hw.flowerBar;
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

    public boolean isFlowerEngaged() {
        return flowerEngaged;
    }

    // ---- Loop ----------------------------------------------------------------------

    /** Call once per loop: sends this loop's motor powers and the flower bar position. */
    public void update() {
        double p = RobotConstants.Intake.INTAKE_POWER;
        double collect2 = RobotConstants.Intake.INTAKE2_COLLECT_FRACTION * p;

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
            intake2Power = (mode == Mode.REVERSE)
                    ? -RobotConstants.Intake.INTAKE2_FEED_POWER
                    : RobotConstants.Intake.INTAKE2_FEED_POWER;
        }

        if (intake != null) intake.setPower(intakePower);
        if (intake2 != null) intake2.setPower(intake2Power);
        sendFlower();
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
            telemetry.addData("Intake", "%s%s", mode, feeding ? ", feeding" : "");
        }
        if (flowerBar == null) {
            telemetry.addData("Flower bar", "MISSING flowerBar");
        } else {
            telemetry.addData("Flower bar", "%s  pos %.2f   (UP %.2f / ENGAGED %.2f)",
                    flowerEngaged ? "ENGAGED" : "UP", flowerTarget(),
                    RobotConstants.Intake.FLOWER_UP, RobotConstants.Intake.FLOWER_ENGAGED);
        }
    }

    // ---------------------------------------------------------------------------------

    private double flowerTarget() {
        return flowerEngaged ? RobotConstants.Intake.FLOWER_ENGAGED : RobotConstants.Intake.FLOWER_UP;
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
