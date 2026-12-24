package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/*
 * =====================================================================================
 *  TwoMotorTeleOp   (Driver Station: "Two Motor TeleOp")
 *  Runs two motors independently: each can be turned on/off, sped up/down and reversed.
 *  Works with or without encoders (motors run on plain power; rpm is shown if an
 *  encoder is plugged in).
 * =====================================================================================
 *
 *  SET THE MOTOR NAMES BELOW to match the Robot Controller configuration.
 *
 *  GAMEPAD 1
 *  ---------
 *   A                  Motor A on / off
 *   B                  Motor B on / off
 *   X                  Both on / off together
 *   dpad up / down     Motor A power +0.05 / -0.05
 *   dpad right / left  Motor B power +0.05 / -0.05
 *   left bumper        Flip motor A's direction (testing; set the real one below)
 *   right bumper       Flip motor B's direction (testing; set the real one below)
 *   BACK               Stop both immediately
 *
 *  Power changes apply live while a motor is running.
 * =====================================================================================
 */
@Disabled
@TeleOp(name = "Two Motor TeleOp")
public class TwoMotorTeleOp extends LinearOpMode {

    // ---- Names in the Robot Controller configuration ----
    public static String MOTOR_A_NAME = "motorA";
    public static String MOTOR_B_NAME = "motorB";

    // ---- Direction of each motor (set separately) ----
    // FORWARD or REVERSE: which way the motor spins for positive power. Pick the one that
    // makes each mechanism move the right way when you press A / B. The bumpers flip
    // them while running, for testing.
    public static DcMotorSimple.Direction MOTOR_A_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction MOTOR_B_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // ---- Starting settings ----
    public static double START_POWER_A = 0.50;
    public static double START_POWER_B = 0.50;
    public static double POWER_STEP = 0.05;

    /** FLOAT = coast to a stop (good for wheels/rollers); BRAKE = stop hard. */
    public static DcMotor.ZeroPowerBehavior STOP_BEHAVIOR = DcMotor.ZeroPowerBehavior.FLOAT;

    @Override
    public void runOpMode() {
        DcMotorEx motorA = hardwareMap.get(DcMotorEx.class, MOTOR_A_NAME);
        DcMotorEx motorB = hardwareMap.get(DcMotorEx.class, MOTOR_B_NAME);

        for (DcMotorEx m : new DcMotorEx[]{motorA, motorB}) {
            m.setPower(0);
            m.setZeroPowerBehavior(STOP_BEHAVIOR);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // plain power; encoder still readable
        }
        motorA.setDirection(MOTOR_A_DIRECTION);
        motorB.setDirection(MOTOR_B_DIRECTION);

        double ticksA = motorA.getMotorType().getTicksPerRev();
        double ticksB = motorB.getMotorType().getTicksPerRev();

        boolean onA = false, onB = false;
        boolean reverseA = false, reverseB = false;
        double powerA = START_POWER_A, powerB = START_POWER_B;

        // previous button states, so each press counts once
        boolean pA = false, pB = false, pX = false, pUp = false, pDown = false;
        boolean pLeft = false, pRight = false, pLB = false, pRB = false;

        telemetry.addLine("Two Motor TeleOp ready");
        telemetry.addData("Motor A", MOTOR_A_NAME);
        telemetry.addData("Motor B", MOTOR_B_NAME);
        telemetry.addLine("A / B: on/off   X: both   dpad: power   bumpers: reverse   BACK: stop");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                // ---- On / off ----
                if (gamepad1.a && !pA) onA = !onA;
                if (gamepad1.b && !pB) onB = !onB;
                if (gamepad1.x && !pX) {
                    boolean both = !(onA && onB);   // if either is off, turn both on; else both off
                    onA = both;
                    onB = both;
                }
                if (gamepad1.back) {
                    onA = false;
                    onB = false;
                }

                // ---- Power ----
                if (gamepad1.dpad_up && !pUp) powerA += POWER_STEP;
                if (gamepad1.dpad_down && !pDown) powerA -= POWER_STEP;
                if (gamepad1.dpad_right && !pRight) powerB += POWER_STEP;
                if (gamepad1.dpad_left && !pLeft) powerB -= POWER_STEP;
                powerA = clamp01(powerA);
                powerB = clamp01(powerB);

                // ---- Direction ----
                if (gamepad1.left_bumper && !pLB) reverseA = !reverseA;
                if (gamepad1.right_bumper && !pRB) reverseB = !reverseB;

                pA = gamepad1.a;            pB = gamepad1.b;          pX = gamepad1.x;
                pUp = gamepad1.dpad_up;     pDown = gamepad1.dpad_down;
                pLeft = gamepad1.dpad_left; pRight = gamepad1.dpad_right;
                pLB = gamepad1.left_bumper; pRB = gamepad1.right_bumper;

                // ---- Apply ----
                motorA.setPower(onA ? (reverseA ? -powerA : powerA) : 0.0);
                motorB.setPower(onB ? (reverseB ? -powerB : powerB) : 0.0);

                // ---- Telemetry ----
                telemetry.addData("Motor A (" + MOTOR_A_NAME + ")", "%s  power %.2f  %s%s",
                        onA ? "ON " : "OFF", powerA, MOTOR_A_DIRECTION, reverseA ? " (flipped)" : "");
                telemetry.addData("  A speed / current", "%.0f rpm   %.2f A",
                        rpm(motorA, ticksA), motorA.getCurrent(CurrentUnit.AMPS));
                telemetry.addData("Motor B (" + MOTOR_B_NAME + ")", "%s  power %.2f  %s%s",
                        onB ? "ON " : "OFF", powerB, MOTOR_B_DIRECTION, reverseB ? " (flipped)" : "");
                telemetry.addData("  B speed / current", "%.0f rpm   %.2f A",
                        rpm(motorB, ticksB), motorB.getCurrent(CurrentUnit.AMPS));
                telemetry.addLine("(rpm reads 0 if no encoder is plugged in)");
                telemetry.update();
            }
        } finally {
            motorA.setPower(0);
            motorB.setPower(0);
        }
    }

    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }

    private static double rpm(DcMotorEx m, double ticksPerRev) {
        return ticksPerRev > 0 ? m.getVelocity() * 60.0 / ticksPerRev : 0.0;
    }
}
