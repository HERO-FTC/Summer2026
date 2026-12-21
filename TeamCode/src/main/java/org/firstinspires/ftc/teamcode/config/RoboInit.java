
package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class RoboInit {

    public DcMotorEx frontLeft, frontRight, backLeft, backRight;
    public DcMotorEx intake, intake2, outtake, outtake2;

    public Servo brake, TR, TL, turret;
    public Servo flowerBar, gate;
    public Servo turretAim, turretAim2;

    public static final double FLOWER_BAR_UP = 1.00;
    public static final double FLOWER_BAR_ENGAGED = 0.40;

    public static final int AUTO_OUTTAKE_SPEED_PERCENT = 53;
    public static final int AUTO_OUTTAKE2_SPEED_PERCENT = 53;
    public static final double AUTO_OUTTAKE_SPINUP_SECONDS = 6.0;
    public static final double AUTO_OUTTAKE2_SPINUP_SECONDS = 6.0;
    public static final double AUTO_GARDEN_PICKUP_POWER = 0.40;
    public static final int AUTO_SECOND_SHOT_SPEED_PERCENT = 50;
    public static final double AUTO_INTAKE_START_SECONDS = 4.0;
    public static final double FLOWER_BAR_AUTO_INIT_POSITION = 1.00;

    public RoboInit(HardwareMap hardwareMap) {

        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");

        brake = hardwareMap.get(Servo.class, "brake");
        TR = hardwareMap.get(Servo.class, "TR");
        TL = hardwareMap.get(Servo.class, "TL");
        gate = hardwareMap.get(Servo.class, "gate");

        flowerBar = getFlowerBar(hardwareMap);

        // Dual Axon turret servos
        turretAim = hardwareMap.get(Servo.class, "turretAim");
        turretAim2 = hardwareMap.get(Servo.class, "turretAim2");
    }

    public static Servo getFlowerBar(HardwareMap hardwareMap) {
        Servo servo = hardwareMap.tryGet(Servo.class, "flowerBar");
        return servo != null
                ? servo
                : hardwareMap.get(Servo.class, "flower");
    }
}
