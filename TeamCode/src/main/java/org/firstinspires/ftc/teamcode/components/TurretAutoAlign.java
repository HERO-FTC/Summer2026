package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

public final class TurretAutoAlign {
    private static final double DEADBAND_DEGREES = 0.8;
    private static final double ANGLE_GAIN = 0.18;
    private static final double MAX_STEP_DEGREES = 1.8;
    private static final double AIM_DIRECTION = 1.0;

    private final Servo turret;
    private double angle;

    public TurretAutoAlign(Servo turret) {
        this.turret = turret;
        if (turret instanceof ServoImplEx) {
            ((ServoImplEx) turret).setPwmRange(new PwmControl.PwmRange(
                    AxonTurretAutoAim.PWM_MIN, AxonTurretAutoAim.PWM_MAX));
        }
        turret.setPosition(getPosition());
    }

    public void update(AprilTagDetection target) {
        if (target == null || target.ftcPose == null) {
            return;
        }

        double bearing = target.ftcPose.bearing;
        if (!Double.isFinite(bearing) || Math.abs(bearing) <= DEADBAND_DEGREES) {
            return;
        }

        double step = Range.clip(AIM_DIRECTION * bearing * ANGLE_GAIN,
                -MAX_STEP_DEGREES, MAX_STEP_DEGREES);
        double nextAngle = Range.clip(angle + step,
                AxonTurretAutoAim.MIN_ANGLE, AxonTurretAutoAim.MAX_ANGLE);
        if (nextAngle != angle) {
            turret.setPosition(AxonTurretAutoAim.angleToPosition(nextAngle));
            angle = nextAngle;
        }
    }

    public double getPosition() {
        return AxonTurretAutoAim.angleToPosition(angle);
    }
}
