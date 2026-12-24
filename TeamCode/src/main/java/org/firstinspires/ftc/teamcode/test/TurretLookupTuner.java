package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.components.DriveSystemV2;
import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.PinpointPose;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.components.TurretLookupAim;
import org.firstinspires.ftc.teamcode.config.RoboInit;

import static org.firstinspires.ftc.teamcode.config.TurretLookupConstants.*;

/*
 * =====================================================================================
 *  TurretLookupTuner   (Driver Station: "Turret Lookup Tuner", group "Tuning")
 *  ONE driver, gamepad 1 only. Shoot pollen from each spot and heading, nudge the
 *  turret until it scores, save. Fills SPOT_X / SERVO in config/TurretLookupConstants.
 *  Uses the same drive (DriveSystemV2) and position (PinpointPose) as LookupTeleOp.
 * =====================================================================================
 *
 *  FIELD (inches, audience at bottom, start at the bottom-left corner):
 *
 *     0 *------+------+--*---+------+---*--+------*     X
 *      P1      V      W  P2  X      Y   P3 Z      P4
 *      x=0    24     48  60 72     96  108 120   144
 *
 *  Heading: 0° = front faces +X, 90° = +Y, 180° = -X, 270° = -Y.
 *
 *  GAMEPAD 1 (the only gamepad)
 *  ----------------------------
 *   Sticks              drive / strafe / turn (right trigger = fast, left = slow)
 *   X                   SHOOTER ON/OFF -- flywheel + intakes together.
 *                       Pollen is only fed once the flywheel is up to speed.
 *                       Flywheel runs at FLYWHEEL_SPEED_SCALE (80%) of the normal speed.
 *   dpad left / right   choose preset P1..P4
 *   dpad up / down      turret servo +0.01 / -0.01
 *   right / left bumper turret servo +0.05 / -0.05
 *   A                   SAVE robot X + servo value -> [nearest heading row][preset]
 *   Y                   TUNE <-> RUN (RUN = turret aims itself from the table)
 *   BACK                reset pose to the start (0,0) facing +X
 *
 *  The stopper is OPEN the whole time after PLAY (closed again when the OpMode stops).
 *
 *  STEPS
 *  -----
 *   1. Robot at the start corner, front facing +X, NOT moving. INIT, wait for
 *      "Pinpoint READY", PLAY.
 *   2. Press X: flywheel spins up, then the intakes start feeding pollen.
 *   3. At each spot P1 -> P4 and each heading 0°, 90°, 180°, 270°:
 *        a. Drive there, line up the heading, dpad left/right to the right P.
 *        b. Watch the shots. Missing left/right? dpad up/down (or bumpers) to swing
 *           the turret toward the hive until shots go in.
 *        c. Press A to save.
 *   4. Press Y (RUN), drive the route with the shooter on -- it should score everywhere.
 *   5. Copy the SPOT_X and SERVO lines from telemetry into TurretLookupConstants.java.
 *      Values saved here are LOST when the OpMode stops.
 *
 *  Note: the turret only fixes LEFT/RIGHT misses. Shots on line but short or long are
 *  flywheel speed / shooter angle (ShooterTurretSubsystemV2), not this table.
 * =====================================================================================
 */
@Disabled
@TeleOp(name = "Turret Lookup Tuner")
public class TurretLookupTuner extends LinearOpMode {

    /** Feed pollen only once the flywheel is at this fraction of its target RPM. */
    public static double FEED_AT_RPM_FRACTION = 0.90;

    /**
     * Flywheel speed in THIS TUNER ONLY, as a fraction of ShooterTurretSubsystemV2's
     * target (0.80 = 20% slower). ShooterTurretSubsystemV2, LookupTeleOp and
     * MainTeleOp11_20 are not affected.
     */
    public static double FLYWHEEL_SPEED_SCALE = 0.20;

    /** Flywheel encoder ticks per motor revolution (same as ShooterTurretSubsystemV2). */
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;

    @Override
    public void runOpMode() {
        RoboInit robot = new RoboInit(hardwareMap);
        DriveSystemV2 drive = new DriveSystemV2(robot);
        IntakeSubsystemV2 intake = new IntakeSubsystemV2(robot, hardwareMap);
        ShooterTurretSubsystemV2 shooter = new ShooterTurretSubsystemV2(robot);
        PinpointPose pose = new PinpointPose(hardwareMap);
        TurretLookupAim aim = new TurretLookupAim(hardwareMap);

        telemetry.addLine("Calibrating Pinpoint -- keep the robot still...");
        telemetry.update();
        boolean calibrated = pose.calibrate(PINPOINT_READY_TIMEOUT_MS);

        telemetry.addLine(calibrated ? "Pinpoint READY" : "Pinpoint NOT ready: " + pose.getStatus()
                + "  (check wiring/config; aiming will hold until it is READY)");
        telemetry.addLine("Robot at start corner, facing +X. Press PLAY.");
        for (String p : aim.getProblems()) telemetry.addLine("TABLE ERROR: " + p);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        pose.reset(START_X, START_Y, START_HEADING_DEG);
        shooter.setBrake(false);
        shooter.setStopper(true);                 // stopper OPEN for the whole run

        boolean runMode = false;                  // false = TUNE, true = RUN
        boolean shooterOn = false;
        int preset = 0;                           // 0 = P1 ... 3 = P4
        int lastRow = -1;
        double servoPos = SERVO[0][0];
        String lastSaved = "(nothing yet)";

        boolean pUp = false, pDown = false, pLeft = false, pRight = false;
        boolean pLB = false, pRB = false, pA = false, pX = false, pY = false, pBack = false;

        try {
            while (opModeIsActive()) {
                // ---- Drive ----
                drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        gamepad1.right_trigger, gamepad1.left_trigger);

                // ---- Shooter: X toggles flywheel + intakes together ----
                if (gamepad1.x && !pX) shooterOn = !shooterOn;

                double targetRpm = shooter.getTargetRPM() * FLYWHEEL_SPEED_SCALE;
                boolean upToSpeed = shooter.getOuttakeRPM() >= FEED_AT_RPM_FRACTION * targetRpm;
                if (shooterOn) {
                    robot.outtake.setVelocity(targetRpm * FLYWHEEL_TICKS_PER_REV / 60.0);
                    intake.run(1.0);
                    intake.updateIntake2(upToSpeed, 1.0);   // feed only when up to speed
                } else {
                    shooter.stopFlywheel();
                    intake.run(0.0);
                    intake.updateIntake2(false, 0.0);
                }
                shooter.setStopper(true);

                // ---- Pose ----
                boolean fresh = pose.update();
                double x = pose.getX();
                double heading = TurretLookupAim.normalizeDeg(pose.getHeadingDeg());
                int row = TurretLookupAim.nearestHeadingRow(heading);
                double offBy = TurretLookupAim.degreesFromRow(heading, row);

                if (gamepad1.back && !pBack) pose.reset(START_X, START_Y, START_HEADING_DEG);
                if (gamepad1.y && !pY) runMode = !runMode;

                if (runMode) {
                    // ---- RUN: aim from the table; holds if pose is stale or table broken ----
                    if (fresh) aim.update(x, heading);
                    telemetry.addData("Mode", "RUN   (Y = tune)");
                } else {
                    // ---- TUNE ----
                    boolean changed = (row != lastRow);
                    if (gamepad1.dpad_right && !pRight) { preset = (preset + 1) % 4; changed = true; }
                    if (gamepad1.dpad_left && !pLeft)   { preset = (preset + 3) % 4; changed = true; }
                    if (changed) servoPos = SERVO[row][preset];

                    if (gamepad1.dpad_up && !pUp) servoPos += 0.01;
                    if (gamepad1.dpad_down && !pDown) servoPos -= 0.01;
                    if (gamepad1.right_bumper && !pRB) servoPos += 0.05;
                    if (gamepad1.left_bumper && !pLB) servoPos -= 0.05;
                    servoPos = Math.max(SERVO_MIN, Math.min(SERVO_MAX, servoPos));
                    aim.setManual(servoPos);

                    if (gamepad1.a && !pA) {
                        if (fresh) {
                            SERVO[row][preset] = servoPos;
                            SPOT_X[row][preset] = x;
                            aim.validate();
                            lastSaved = String.format("%.0f° P%d: x %.1f, servo %.2f%s",
                                    HEADING_DEG[row], preset + 1, x, servoPos,
                                    offBy > HEADING_WARN_DEG ? "  (heading was off!)" : "");
                        } else {
                            lastSaved = "NOT saved: Pinpoint not ready (" + pose.getStatus() + ")";
                        }
                    }

                    telemetry.addData("Mode", "TUNE  (Y = run)");
                    telemetry.addData("Editing", "row %.0f°   P%d", HEADING_DEG[row], preset + 1);
                    telemetry.addData("Servo (manual)", "%.3f", servoPos);
                    if (offBy > HEADING_WARN_DEG) {
                        telemetry.addLine(String.format(">> Turn %.0f° to line up with %.0f° <<",
                                offBy, HEADING_DEG[row]));
                    }
                    telemetry.addData("Last saved", lastSaved);
                }
                lastRow = row;

                pUp = gamepad1.dpad_up;       pDown = gamepad1.dpad_down;
                pLeft = gamepad1.dpad_left;   pRight = gamepad1.dpad_right;
                pLB = gamepad1.left_bumper;   pRB = gamepad1.right_bumper;
                pA = gamepad1.a;              pX = gamepad1.x;
                pY = gamepad1.y;              pBack = gamepad1.back;

                // ---- Telemetry ----
                telemetry.addData("Shooter (X)", !shooterOn ? "OFF"
                        : String.format("%s  %.0f / %.0f rpm (%.0f%%)", upToSpeed ? "FIRING" : "SPINNING UP",
                                shooter.getOuttakeRPM(), targetRpm, FLYWHEEL_SPEED_SCALE * 100));
                telemetry.addData("Pinpoint", fresh ? "READY" : "HOLD (" + pose.getStatus()
                        + ", bad reads " + pose.getBadReads() + ")");
                telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f°", x, pose.getY(), heading);
                aim.addTelemetry(telemetry);

                telemetry.addLine("--- paste into TurretLookupConstants.SPOT_X ---");
                for (int r = 0; r < 4; r++) {
                    double[] s = SPOT_X[r];
                    telemetry.addLine(String.format("{ %.0f, %.0f, %.0f, %.0f },   // %.0f°",
                            s[0], s[1], s[2], s[3], HEADING_DEG[r]));
                }
                telemetry.addLine("--- paste into TurretLookupConstants.SERVO ---");
                for (int r = 0; r < 4; r++) {
                    double[] v = SERVO[r];
                    telemetry.addLine(String.format("{ %.2f, %.2f, %.2f, %.2f },   // %.0f°",
                            v[0], v[1], v[2], v[3], HEADING_DEG[r]));
                }
                telemetry.update();
            }
        } finally {
            drive.stop();
            intake.stop();
            shooter.stop();                       // also closes the stopper
        }
    }
}
