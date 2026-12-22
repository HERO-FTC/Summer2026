
package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RoboInit;

public class ShooterTurretSubsystemV2 {

    private final DcMotorEx outtake;
    private final DcMotorEx outtake2;
    private final Servo brake;
    private final Servo flowerBar;
    private final Servo stopper;

    private static final double BRAKE_ON = 0.001;
    private static final double BRAKE_OFF = 0.51;

    public static final double FLOWER_BAR_DOWN = 1.0;
    public static final double FLOWER_SERVO_UP = RoboInit.FLOWER_BAR_UP;

    private static final double STOPPER_CLOSED = 0.2;
    private static final double STOPPER_OPEN = 0.61;

    private static final double MAX_RPM = 6000.0;

    private static final Double OUTTAKE_KP = null;
    private static final Double OUTTAKE_KI = null;
    private static final Double OUTTAKE_KD = null;
    private static final Double OUTTAKE_KF = null;

    private static final double FLYWHEEL_BOOST_SECONDS = 0.35;

    private final ElapsedTime flywheelBoostTimer = new ElapsedTime();

    private boolean flywheelBoostActive;
    private int speedPercent;

    public ShooterTurretSubsystemV2(RoboInit robot) {
        this(robot, 50);
    }

    public ShooterTurretSubsystemV2(
            RoboInit robot,
            int initialSpeedPercent
    ) {

        outtake = robot.outtake;
        outtake2 = robot.outtake2;

        brake = robot.brake;
        stopper = robot.gate;
        flowerBar = robot.flowerBar;

        setSpeedPercent(initialSpeedPercent);

        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        stopper.setPosition(STOPPER_CLOSED);
    }

    public void configureOuttakePidf() {

        if (OUTTAKE_KP == null
                && OUTTAKE_KI == null
                && OUTTAKE_KD == null
                && OUTTAKE_KF == null) {
            return;
        }

        PIDFCoefficients current =
                outtake.getPIDFCoefficients(
                        DcMotor.RunMode.RUN_USING_ENCODER
                );

        double p = OUTTAKE_KP != null ? OUTTAKE_KP : current.p;
        double i = OUTTAKE_KI != null ? OUTTAKE_KI : current.i;
        double d = OUTTAKE_KD != null ? OUTTAKE_KD : current.d;
        double f = OUTTAKE_KF != null ? OUTTAKE_KF : current.f;

        outtake.setVelocityPIDFCoefficients(p, i, d, f);
        outtake2.setVelocityPIDFCoefficients(p, i, d, f);
    }

    public void flowerServoUp() {
        flowerBar.setPosition(FLOWER_SERVO_UP);
    }

    public void flowerServoDown() {
        flowerBar.setPosition(FLOWER_BAR_DOWN);
    }

    public void adjustSpeedPercent(int deltaPercent) {
        setSpeedPercent(speedPercent + deltaPercent);
    }

    public void setSpeedPercent(int percent) {
        speedPercent = Math.max(0, Math.min(100, percent));
    }

    public double getSpeedFraction() {
        return speedPercent / 100.0;
    }

    public void startFlywheelWithBoost() {

        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        outtake.setPower(1.0);
        outtake2.setPower(1.0);

        flywheelBoostTimer.reset();
        flywheelBoostActive = true;
    }

    public void updateFlywheelSpinup() {
        if (flywheelBoostActive
                && flywheelBoostTimer.seconds() >= FLYWHEEL_BOOST_SECONDS) {
            startFlywheel();
        }
    }

    public void startFlywheel() {
        startFlywheel(getTargetRPM());
    }

    public void startFlywheel(double targetRPM) {

        if (flywheelBoostActive) {

            flywheelBoostActive = false;

            outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            outtake2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        double velocity = targetRPM * 28.0 / 60.0;

        outtake.setVelocity(velocity);
        outtake2.setVelocity(velocity);
    }

    public void stopFlywheel() {

        if (flywheelBoostActive) {

            outtake.setPower(0);
            outtake2.setPower(0);

            flywheelBoostActive = false;

            outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            outtake2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        outtake.setVelocity(0);
        outtake2.setVelocity(0);
    }

    public void runOuttake(double power) {
        outtake.setPower(power);
        outtake2.setPower(power);
    }

    public void setBrake(boolean engaged) {
        brake.setPosition(engaged ? BRAKE_ON : BRAKE_OFF);
    }

    public void runKicker(double power) {
        // Kicker is not mapped in RoboInit.
    }

    public void setStopper(boolean open) {
        stopper.setPosition(open ? STOPPER_OPEN : STOPPER_CLOSED);
    }

    public double getTargetRPM() {
        return MAX_RPM * getSpeedFraction();
    }

    public double getOuttakeRPM() {
        return outtake.getVelocity() * 60.0 / 28.0;
    }

    public double getOuttake2RPM() {
        return outtake2.getVelocity() * 60.0 / 28.0;
    }

    public void stop() {

        flywheelBoostActive = false;

        outtake.setPower(0);
        outtake2.setPower(0);

        stopper.setPosition(STOPPER_CLOSED);
    }
}
