package org.firstinspires.ftc.teamcode.TeleOp.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/*
 * =====================================================================================
 *  IO   (Driver Station: "IO")
 *  Runs four motors from gamepad 1, and the stopper servo from gamepad 2.
 *    intake and intake2: each has its own on/off and its own power.
 *    outtakeTop and outtakeBottom: run together, with ONE shared power setting.
 *    gate (stopper servo): open / closed.
 *  Every motor has its own direction. Works with or without encoders (plain power;
 *  rpm is shown if an encoder is plugged in).
 * =====================================================================================
 *
 *  Config names: intake, intake2, outtakeTop, outtakeBottom (motors) and gate (stopper
 *  servo), the same as V3 (RobotConstants.Names). They must match the Robot Controller
 *  config.
 *
 *  GAMEPAD 1
 *  ---------
 *   intake and intake2
 *     A                  intake on / off
 *     B                  intake2 on / off
 *     X                  intake and intake2 on / off together
 *     dpad up / down     intake power +0.05 / -0.05
 *     dpad right / left  intake2 power +0.05 / -0.05
 *     left bumper        Flip intake's direction (testing)
 *     right bumper       Flip intake2's direction (testing)
 *
 *   outtakeTop and outtakeBottom (shared power)
 *     Y                  outtakeTop and outtakeBottom on / off together
 *     right trigger      outtakeTop+outtakeBottom power +0.05 (one step per press)
 *     left trigger       outtakeTop+outtakeBottom power -0.05 (one step per press)
 *     left stick button  Flip outtakeTop's direction (testing)
 *     right stick button Flip outtakeBottom's direction (testing)
 *
 *   BACK                 Stop ALL motors immediately and close the stopper
 *
 *  GAMEPAD 2
 *  ---------
 *     A                  Stopper open / closed
 *
 *  The stopper is CLOSED at INIT and closes again when the OpMode stops.
 *  Power changes apply live while a motor is running. The "flip" buttons are for
 *  finding the right direction; once you know it, set the *_DIRECTION values below.
 * =====================================================================================
 */
// 2026-12-26: hidden from the Driver Station while we work on the turret.
// Delete the @Disabled line below to show it again.
@Disabled
@TeleOp(name = "IO", group = "v3 Test")
public class IO extends LinearOpMode {

    // ---- Names in the Robot Controller configuration: the same names as V3 ----
    // (A = intake, B = intake2, C = outtakeTop, D = outtakeBottom; set in RobotConstants.Names)
    public static String MOTOR_A_NAME = RobotConstants.Names.INTAKE;
    public static String MOTOR_B_NAME = RobotConstants.Names.INTAKE2;
    public static String MOTOR_C_NAME = RobotConstants.Names.OUTTAKE_TOP;
    public static String MOTOR_D_NAME = RobotConstants.Names.OUTTAKE_BOTTOM;

    // ---- Direction of each motor (FORWARD or REVERSE), set separately ----
    // Pick the one that makes each mechanism move the right way for positive power.
    public static DcMotorSimple.Direction MOTOR_A_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction MOTOR_B_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction MOTOR_C_DIRECTION = DcMotorSimple.Direction.REVERSE;   // 2026-12-25: same as RobotConstants
    public static DcMotorSimple.Direction MOTOR_D_DIRECTION = DcMotorSimple.Direction.FORWARD;   // 2026-12-25: same as RobotConstants

    // ---- Stopper servo (the gate) ----
    // Same servo and positions as the V3 TeleOp: RobotConstants.Shooter GATE_OPEN /
    // GATE_CLOSED. Change them there and IO follows.
    public static String STOPPER_NAME = RobotConstants.Names.GATE;
    public static double STOPPER_OPEN = RobotConstants.Shooter.GATE_OPEN;
    public static double STOPPER_CLOSED = RobotConstants.Shooter.GATE_CLOSED;

    // ---- Starting power ----
    public static double START_POWER_A = 0.50;
    public static double START_POWER_B = 0.50;
    public static double START_POWER_CD = 0.50;   // shared by outtakeTop and outtakeBottom
    public static double POWER_STEP = 0.05;

    /** Trigger counts as "pressed" above this. */
    private static final double TRIGGER_PRESSED = 0.5;

    /** FLOAT = coast to a stop (good for wheels/rollers); BRAKE = stop hard. */
    public static DcMotor.ZeroPowerBehavior STOP_BEHAVIOR = DcMotor.ZeroPowerBehavior.FLOAT;

    @Override
    public void runOpMode() {
        DcMotorEx motorA = hardwareMap.get(DcMotorEx.class, MOTOR_A_NAME);
        DcMotorEx motorB = hardwareMap.get(DcMotorEx.class, MOTOR_B_NAME);
        DcMotorEx motorC = hardwareMap.get(DcMotorEx.class, MOTOR_C_NAME);
        DcMotorEx motorD = hardwareMap.get(DcMotorEx.class, MOTOR_D_NAME);
        DcMotorEx[] all = {motorA, motorB, motorC, motorD};
        Servo stopper = hardwareMap.get(Servo.class, STOPPER_NAME);
        stopper.setPosition(STOPPER_CLOSED);                    // closed at INIT

        for (DcMotorEx m : all) {
            m.setPower(0);
            m.setZeroPowerBehavior(STOP_BEHAVIOR);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // plain power; encoder still readable
        }
        motorA.setDirection(MOTOR_A_DIRECTION);
        motorB.setDirection(MOTOR_B_DIRECTION);
        motorC.setDirection(MOTOR_C_DIRECTION);
        motorD.setDirection(MOTOR_D_DIRECTION);

        double ticksA = motorA.getMotorType().getTicksPerRev();
        double ticksB = motorB.getMotorType().getTicksPerRev();
        double ticksC = motorC.getMotorType().getTicksPerRev();
        double ticksD = motorD.getMotorType().getTicksPerRev();

        boolean onA = false, onB = false, onCD = false;
        boolean stopperOpen = false;
        boolean flipA = false, flipB = false, flipC = false, flipD = false;
        double powerA = START_POWER_A, powerB = START_POWER_B, powerCD = START_POWER_CD;

        // previous button states, so each press counts once
        boolean pA = false, pB = false, pX = false, pY = false;
        boolean pUp = false, pDown = false, pLeft = false, pRight = false;
        boolean pLB = false, pRB = false, pLT = false, pRT = false, pLS = false, pRS = false;
        boolean p2A = false;

        telemetry.addLine("IO ready");
        telemetry.addData("Motors", "A=%s  B=%s  C=%s  D=%s",
                MOTOR_A_NAME, MOTOR_B_NAME, MOTOR_C_NAME, MOTOR_D_NAME);
        telemetry.addLine("A/B: on/off  X: A+B  dpad: A/B power  bumpers: flip A/B");
        telemetry.addLine("Y: C+D on/off  triggers: C+D power  stick buttons: flip C/D");
        telemetry.addLine("BACK: stop all + close stopper");
        telemetry.addLine("Gamepad 2 A: stopper open/closed");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                boolean rtPressed = gamepad1.right_trigger > TRIGGER_PRESSED;
                boolean ltPressed = gamepad1.left_trigger > TRIGGER_PRESSED;

                // ---- On / off ----
                if (gamepad1.a && !pA) onA = !onA;
                if (gamepad1.b && !pB) onB = !onB;
                if (gamepad1.x && !pX) {
                    boolean both = !(onA && onB);   // if intake or intake2 is off, turn both on; else both off
                    onA = both;
                    onB = both;
                }
                if (gamepad1.y && !pY) onCD = !onCD;
                if (gamepad1.back) {
                    onA = false;
                    onB = false;
                    onCD = false;
                    stopperOpen = false;
                }

                // ---- Stopper (gamepad 2 A) ----
                if (gamepad2.a && !p2A) stopperOpen = !stopperOpen;
                p2A = gamepad2.a;

                // ---- Power ----
                if (gamepad1.dpad_up && !pUp) powerA += POWER_STEP;
                if (gamepad1.dpad_down && !pDown) powerA -= POWER_STEP;
                if (gamepad1.dpad_right && !pRight) powerB += POWER_STEP;
                if (gamepad1.dpad_left && !pLeft) powerB -= POWER_STEP;
                if (rtPressed && !pRT) powerCD += POWER_STEP;
                if (ltPressed && !pLT) powerCD -= POWER_STEP;
                powerA = clamp01(powerA);
                powerB = clamp01(powerB);
                powerCD = clamp01(powerCD);

                // ---- Direction flips (testing) ----
                if (gamepad1.left_bumper && !pLB) flipA = !flipA;
                if (gamepad1.right_bumper && !pRB) flipB = !flipB;
                if (gamepad1.left_stick_button && !pLS) flipC = !flipC;
                if (gamepad1.right_stick_button && !pRS) flipD = !flipD;

                pA = gamepad1.a;            pB = gamepad1.b;
                pX = gamepad1.x;            pY = gamepad1.y;
                pUp = gamepad1.dpad_up;     pDown = gamepad1.dpad_down;
                pLeft = gamepad1.dpad_left; pRight = gamepad1.dpad_right;
                pLB = gamepad1.left_bumper; pRB = gamepad1.right_bumper;
                pLT = ltPressed;            pRT = rtPressed;
                pLS = gamepad1.left_stick_button;
                pRS = gamepad1.right_stick_button;

                // ---- Apply ----
                motorA.setPower(onA ? signed(powerA, flipA) : 0.0);
                motorB.setPower(onB ? signed(powerB, flipB) : 0.0);
                motorC.setPower(onCD ? signed(powerCD, flipC) : 0.0);
                motorD.setPower(onCD ? signed(powerCD, flipD) : 0.0);
                stopper.setPosition(stopperOpen ? STOPPER_OPEN : STOPPER_CLOSED);

                // ---- Telemetry ----
                telemetry.addData("A (" + MOTOR_A_NAME + ")", "%s  power %.2f  %s%s",
                        onA ? "ON " : "OFF", powerA, MOTOR_A_DIRECTION, flipA ? " (flipped)" : "");
                telemetry.addData("B (" + MOTOR_B_NAME + ")", "%s  power %.2f  %s%s",
                        onB ? "ON " : "OFF", powerB, MOTOR_B_DIRECTION, flipB ? " (flipped)" : "");
                telemetry.addData("C+D", "%s  shared power %.2f", onCD ? "ON " : "OFF", powerCD);
                telemetry.addData("  C (" + MOTOR_C_NAME + ")", "%s%s",
                        MOTOR_C_DIRECTION, flipC ? " (flipped)" : "");
                telemetry.addData("  D (" + MOTOR_D_NAME + ")", "%s%s",
                        MOTOR_D_DIRECTION, flipD ? " (flipped)" : "");
                telemetry.addData("Stopper (" + STOPPER_NAME + ")", "%s  %.2f",
                        stopperOpen ? "OPEN  " : "CLOSED", stopperOpen ? STOPPER_OPEN : STOPPER_CLOSED);
                telemetry.addLine("--- speed / current ---");
                telemetry.addData("A", "%.0f rpm  %.2f A", rpm(motorA, ticksA), motorA.getCurrent(CurrentUnit.AMPS));
                telemetry.addData("B", "%.0f rpm  %.2f A", rpm(motorB, ticksB), motorB.getCurrent(CurrentUnit.AMPS));
                telemetry.addData("C", "%.0f rpm  %.2f A", rpm(motorC, ticksC), motorC.getCurrent(CurrentUnit.AMPS));
                telemetry.addData("D", "%.0f rpm  %.2f A", rpm(motorD, ticksD), motorD.getCurrent(CurrentUnit.AMPS));
                telemetry.addLine("(rpm reads 0 if no encoder is plugged in)");
                telemetry.update();
            }
        } finally {
            for (DcMotorEx m : all) m.setPower(0);
            stopper.setPosition(STOPPER_CLOSED);                // close on stop
        }
    }

    private static double signed(double power, boolean flipped) {
        return flipped ? -power : power;
    }

    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }

    private static double rpm(DcMotorEx m, double ticksPerRev) {
        return ticksPerRev > 0 ? m.getVelocity() * 60.0 / ticksPerRev : 0.0;
    }
}
