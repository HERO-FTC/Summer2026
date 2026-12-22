
package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class RoboInit {

    public DcMotorEx frontLeft;
    public DcMotorEx frontRight;
    public DcMotorEx backLeft;
    public DcMotorEx backRight;

    public DcMotorEx intake;
    public DcMotorEx outtake;
    public DcMotorEx outtake2;
    public DcMotorEx intake2;

    public Servo brake;
    public Servo TR;
    public Servo TL;
    public CRServo kicker;
    public Servo turret;

    public static final double FLOWER_BAR_UP = 0.5;
    public static final int AUTO_OUTTAKE_SPEED_PERCENT = 53;
    public static final int AUTO_OUTTAKE2_SPEED_PERCENT = 53;
    public static final double AUTO_OUTTAKE_SPINUP_SECONDS = 6.0;
    public static final double AUTO_OUTTAKE2_SPINUP_SECONDS = 6.0;
    public static final double AUTO_GARDEN_PICKUP_POWER = 0.40;
    public static final int AUTO_SECOND_SHOT_SPEED_PERCENT = 50;
    public static final double AUTO_INTAKE_START_SECONDS = 4.0;
    public static final double FLOWER_BAR_AUTO_INIT_POSITION = 1.00;
    public Servo flowerBar;
    public Servo gate;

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
       // kicker = hardwareMap.get(CRServo.class, "kick");
        TR = hardwareMap.get(Servo.class, "TR");
        TL = hardwareMap.get(Servo.class, "TL");
        gate = hardwareMap.get(Servo.class, "gate");
        flowerBar = getFlowerBar(hardwareMap);
    }

    public static Servo getFlowerBar(HardwareMap hardwareMap) {
        Servo servo = hardwareMap.tryGet(Servo.class, "flowerBar");
        return servo != null ? servo : hardwareMap.get(Servo.class, "flower");
    }
}
