package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.config.RobotConstants.Controls;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotHardware;

/*
 * =====================================================================================
 *  Drive  (v3)
 *  Mecanum drive. Owns the four drive motors: frontLeft, frontRight, backLeft, backRight.
 *  Settings: RobotConstants.Drive (directions, speeds) and Controls.TRIGGER_PRESSED.
 *
 *  Speeds:
 *    no trigger            NORMAL_POWER  (70%)
 *    right trigger held    FAST_POWER
 *    left trigger held     SLOW_POWER    (wins if both are held)
 *
 *  Brake lock: while the shooter's brake holds the robot, setLocked(true) makes the
 *  drive ignore the sticks and stop, so the wheels don't push against the brake.
 *
 *  Same four methods as every v3 subsystem:
 *    init()      directions, brake-on-stop, motors stopped
 *    update()    sends this loop's powers to the motors
 *    stop()      all motors off
 *    addTelemetry()
 *
 *  Usage in a loop:
 *    drive.setInput(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
 *                   gamepad1.right_trigger, gamepad1.left_trigger);
 *    drive.update();
 * =====================================================================================
 */
public class Drive {

    private final DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private final boolean present;     // false if any drive motor is missing from the config

    // This loop's command
    private double forward, strafe, turn;
    private double scale = RobotConstants.Drive.NORMAL_POWER;
    private boolean locked = false;

    public Drive(RobotHardware hw) {
        frontLeft  = hw.frontLeft;
        frontRight = hw.frontRight;
        backLeft   = hw.backLeft;
        backRight  = hw.backRight;
        present = frontLeft != null && frontRight != null && backLeft != null && backRight != null;
    }

    /** Call once in INIT: directions, stop behavior, plain power mode, motors stopped. */
    public void init() {
        if (!present) return;
        frontLeft.setDirection(RobotConstants.Drive.FRONT_LEFT_DIR);
        frontRight.setDirection(RobotConstants.Drive.FRONT_RIGHT_DIR);
        backLeft.setDirection(RobotConstants.Drive.BACK_LEFT_DIR);
        backRight.setDirection(RobotConstants.Drive.BACK_RIGHT_DIR);

        for (DcMotorEx m : motors()) {
            m.setZeroPowerBehavior(RobotConstants.Drive.STOP_BEHAVIOR);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0);
        }
    }

    /**
     * Set this loop's driving input.
     * @param forward  + = forward   (usually -gamepad1.left_stick_y)
     * @param strafe   + = right     (gamepad1.left_stick_x)
     * @param turn     + = clockwise (gamepad1.right_stick_x)
     * @param fastTrigger right trigger (0..1)
     * @param slowTrigger left trigger  (0..1); wins over fast if both are held
     */
    public void setInput(double forward, double strafe, double turn,
                         double fastTrigger, double slowTrigger) {
        this.forward = forward;
        this.strafe = strafe;
        this.turn = turn;

        scale = RobotConstants.Drive.NORMAL_POWER;
        if (fastTrigger > Controls.TRIGGER_PRESSED) scale = RobotConstants.Drive.FAST_POWER;
        if (slowTrigger > Controls.TRIGGER_PRESSED) scale = RobotConstants.Drive.SLOW_POWER;
    }

    /** true while the brake holds the robot: the drive stops and ignores the sticks. */
    public void setLocked(boolean locked) {
        this.locked = locked;
    }

    public boolean isLocked() {
        return locked;
    }

    /** Call once per loop: sends the powers to the motors. */
    public void update() {
        if (!present) return;
        if (locked) {
            setPowers(0, 0, 0, 0);
            return;
        }

        // Mecanum mix
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;

        // Keep the mix in -1..1 without changing its direction, then apply the speed
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                                            Math.max(Math.abs(bl), Math.abs(br))));
        setPowers(fl / max * scale, fr / max * scale, bl / max * scale, br / max * scale);
    }

    /** All drive motors off. */
    public void stop() {
        forward = strafe = turn = 0;
        if (present) setPowers(0, 0, 0, 0);
    }

    /** One telemetry line. */
    public void addTelemetry(Telemetry telemetry) {
        if (!present) {
            telemetry.addData("Drive", "MISSING motor(s): check the config");
        } else if (locked) {
            telemetry.addData("Drive", "LOCKED (brake on)");
        } else {
            telemetry.addData("Drive", "%.0f%%", scale * 100);
        }
    }

    // ---------------------------------------------------------------------------------

    private void setPowers(double fl, double fr, double bl, double br) {
        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        backLeft.setPower(bl);
        backRight.setPower(br);
    }

    private DcMotorEx[] motors() {
        return new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight};
    }
}
