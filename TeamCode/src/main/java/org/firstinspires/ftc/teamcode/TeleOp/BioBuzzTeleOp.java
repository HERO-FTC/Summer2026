package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConstants.Controls;
import org.firstinspires.ftc.teamcode.components.Drive;
import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.components.Pinpoint;
import org.firstinspires.ftc.teamcode.components.Shooter;
import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotHardware;

/*
 * =====================================================================================
 *  BioBuzzTeleOp  (v3)          Driver Station: "-BioBuzzTeleOp V3"
 *  Buttons -> subsystems -> telemetry. All values live in RobotConstants; every device
 *  is owned by one subsystem (Drive, Intake, Shooter, Turret, Pinpoint; the flower bar is part of Intake).
 *
 *  PINPOINT: calibrates in INIT (keep the robot STILL until "ready" shows) and shows the
 *  robot position (X, Y, heading) in telemetry during INIT and the match.
 *  Start pose (2026-12-25): the pose the last auto saved (config/PoseStorage) if it is
 *  recent (RobotConstants.Pinpoint.HANDOFF_MAX_AGE_S), else START_X / START_Y /
 *  START_HEADING_DEG. Gamepad 1 Back (Share) resets it to the RESET spot
 *  (RobotConstants.Pinpoint RESET_X / RESET_Y / RESET_HEADING_DEG). The 12/30 four-corner
 *  reset is commented out for now. Telemetry "Pose from" shows which.
 *
 *  GAMEPAD 1 (driver)                     same as MainTeleOp11_20
 *    left stick           drive / strafe
 *    right stick X        turn
 *    right trigger        fast            left trigger   slow (wins)
 *    right bumper         flywheel speed +2%
 *    left bumper          flywheel speed -2%
 *    A (Cross)            flywheel speed reset to 50%
 *    Y (Triangle)         flywheel speed preset 52%
 *    Back (Share)         NEW: reset pose to the RESET spot (robot must be there)
 *
 *  GAMEPAD 2 (operator)
 *    A (Cross)            intake on / off (if reversing: switch to collecting)
 *    Y (Triangle)         intake reverse on / off
 *    X (Square)           flywheel on / off
 *    left trigger (hold)  gate open + intake2 at full power (same as MainTeleOp11_20).
 *                         No flywheel-speed check for now (shooting rule commented out)
 *    right trigger (hold) flower bar engaged (Intake)
 *    right bumper         brake on / off (by hand)
 *    B (Circle)           (unused) auto-brake commented out 2026-12-24
 *    dpad up/left/right/down   turret FRONT / LEFT / RIGHT / DOWN
 *    right stick X        nudge turret
 *    left stick up/down   NEW: hood one step up / down (hold to repeat)
 *    left bumper          NEW: hood back to default
 *
 *  While the brake is on (by hand or auto), the drive stops and ignores the sticks.
 *
 *  INIT MOVES NOTHING (FTC rule G403: no powered movement between AUTO and TELEOP, so
 *  INIT can be pressed during the transition). Motors are held at 0 and the Pinpoint
 *  calibrates; every servo gets its starting position in the first loop after PLAY.
 *
 *  LOOP ORDER: bulk read + Pinpoint read -> buttons -> shooting rule -> brake/drive lock -> update all
 *  subsystems -> telemetry.
 * =====================================================================================
 */
@TeleOp(name = "-BioBuzzTeleOp V3", group = "Competition")
public class BioBuzzTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {

        // ---------------- INIT ----------------
        // Nothing moves here: motors held at 0, servos only get their starting
        // positions in the first loop after PLAY (FTC rule G403).
        RobotHardware hw = new RobotHardware(hardwareMap);
        Drive drive = new Drive(hw);
        Intake intake = new Intake(hw);
        Shooter shooter = new Shooter(hw);
        Turret turret = new Turret(hw);
        Pinpoint pinpoint = new Pinpoint(hardwareMap);

        drive.init();
        intake.init();       // motors stopped; after PLAY: flower bar UP
        shooter.init();      // flywheel off; after PLAY: gate closed, brake off, hood default
        turret.init();       // after PLAY: FRONT

        telemetry.addLine("Calibrating Pinpoint - keep the robot STILL");
        telemetry.update();
        pinpoint.init();     // re-zero IMU, then start pose from RobotConstants.Pinpoint

        // Start pose: hand-off from the last auto if it is recent, else the default start
        String poseFrom;
        if (PoseStorage.isFresh(RobotConstants.Pinpoint.HANDOFF_MAX_AGE_S)) {
            pinpoint.setPose(PoseStorage.getX(), PoseStorage.getY(), PoseStorage.getHeadingDeg());
            poseFrom = String.format("auto \"%s\" (%.0f s ago)", PoseStorage.getSource(), PoseStorage.ageSeconds());
        } else {
            poseFrom = "default start (no recent auto)";
        }

        // Button edge detection (a press counts once)
        Edge g1Rb = new Edge(), g1Lb = new Edge(), g1A = new Edge(), g1Y = new Edge();
        Edge g1Back = new Edge();
        Edge g2A = new Edge(), g2Y = new Edge(), g2X = new Edge(), g2B = new Edge();
        Edge g2Rb = new Edge(), g2Lb = new Edge();
        StickRepeater hoodStick = new StickRepeater();

        // Wait for PLAY, showing the live position so drivers can check the Pinpoint
        while (opModeInInit()) {
            pinpoint.update();
            if (g1Back.pressed(gamepad1.back || gamepad1.share)) {
                poseFrom = resetPose(pinpoint);
            }
            telemetry.addLine("BioBuzz TeleOp V3 ready");
            hw.addTelemetry(telemetry);
            pinpoint.addTelemetry(telemetry);
            telemetry.addData("Pose from", poseFrom);
            telemetry.addLine("GP1 Back = reset pose (robot at the RESET spot)");
            telemetry.addLine("GP2: A intake, Y reverse, X flywheel, LT shoot, RB brake");
            telemetry.update();
        }
        if (isStopRequested()) return;
        PoseStorage.clear();     // used once: a later TeleOp run won't reuse this auto's pose

        // ---------------- LOOP ----------------
        try {
            while (opModeIsActive()) {
                // 1. Fresh sensor readings for this loop (one bulk read per hub)
                hw.clearBulkCache();
                pinpoint.update();   // robot position (display only for now)

                // 2. Driver (gamepad 1)
                drive.setInput(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        gamepad1.right_trigger, gamepad1.left_trigger);

                if (g1Rb.pressed(gamepad1.right_bumper)) shooter.adjustSpeedPercent(RobotConstants.Shooter.SPEED_STEP_PERCENT);
                if (g1Lb.pressed(gamepad1.left_bumper))  shooter.adjustSpeedPercent(-RobotConstants.Shooter.SPEED_STEP_PERCENT);
                if (g1A.pressed(gamepad1.a || gamepad1.cross))     shooter.setSpeedPercent(RobotConstants.Shooter.DEFAULT_SPEED_PERCENT);
                if (g1Y.pressed(gamepad1.y || gamepad1.triangle))  shooter.setSpeedPercent(RobotConstants.Shooter.PRESET_SPEED_PERCENT);
                if (g1Back.pressed(gamepad1.back || gamepad1.share)) poseFrom = resetPose(pinpoint);

                // 3. Operator (gamepad 2)
                if (g2A.pressed(gamepad2.a || gamepad2.cross))     intake.toggleCollect();
                if (g2Y.pressed(gamepad2.y || gamepad2.triangle))  intake.toggleReverse();
                if (g2X.pressed(gamepad2.x || gamepad2.square))    shooter.toggleFlywheel();
                // Auto-brake commented out 2026-12-24 (brake is by hand only, RB):
                // if (g2B.pressed(gamepad2.b || gamepad2.circle))    shooter.toggleAutoBrake();
                if (g2Rb.pressed(gamepad2.right_bumper))           shooter.toggleBrake();

                intake.setFlowerEngaged(gamepad2.right_trigger > Controls.TRIGGER_PRESSED);

                // Turret: a dpad preset wins over the stick
                if (gamepad2.dpad_up)          turret.goTo(Turret.Preset.FRONT);
                else if (gamepad2.dpad_left)   turret.goTo(Turret.Preset.LEFT);
                else if (gamepad2.dpad_right)  turret.goTo(Turret.Preset.RIGHT);
                else if (gamepad2.dpad_down)   turret.goTo(Turret.Preset.DOWN);
                else                           turret.nudgeFromStick(gamepad2.right_stick_x);

                // Hood: left stick up = one step up (stick Y is negative when pushed up)
                int hoodStep = hoodStick.step(-gamepad2.left_stick_y);
                if (hoodStep != 0) shooter.adjustHood(hoodStep);
                if (g2Lb.pressed(gamepad2.left_bumper)) shooter.resetHood();

                // 4. Gate, same as MainTeleOp11_20: while left trigger is held the gate
                //    is open and intake2 runs at full power (toward the flywheel, or full
                //    backwards if the intake is reversing). No flywheel-speed check.
                boolean gateOpen = gamepad2.left_trigger > Controls.TRIGGER_PRESSED;
                shooter.setGateOpen(gateOpen);
                intake.setFeeding(gateOpen);

                // Shooting rule: COMMENTED OUT FOR NOW, will be added back later.
                // It opened the gate and fed (intake2 at feed power) only while both
                // flywheel motors were at speed and the intake wasn't reversing.
                // boolean wantShot = gamepad2.left_trigger > Controls.TRIGGER_PRESSED;
                // boolean canShoot = shooter.isAtSpeed() && intake.getMode() != Intake.Mode.REVERSE;
                // boolean feeding = wantShot && canShoot;
                // shooter.setGateOpen(feeding);
                // intake.setFeeding(feeding);

                // 5. Brake holds the robot -> drive stops
                drive.setLocked(shooter.isBrakeOn());

                // 6. Send everything to the hardware
                drive.update();
                intake.update();
                shooter.update();
                turret.update();

                // 7. Telemetry
                // (Shooting rule telemetry, commented out with the rule above)
                // if (wantShot && !canShoot) {
                //     telemetry.addData("Shoot", intake.getMode() == Intake.Mode.REVERSE
                //             ? "WAIT: intake is reversing" : "WAIT: flywheel not at speed");
                // }
                shooter.addTelemetry(telemetry);
                pinpoint.addTelemetry(telemetry);
                telemetry.addData("Pose from", poseFrom);
                drive.addTelemetry(telemetry);
                intake.addTelemetry(telemetry);
                turret.addTelemetry(telemetry);
                if (!hw.allPresent()) hw.addTelemetry(telemetry);
                telemetry.update();
            }
        } finally {
            // ---------------- STOP ----------------
            drive.stop();
            intake.stop();       // motors off, flower bar UP
            shooter.stop();      // flywheel off, gate closed, brake released
            turret.stop();
        }
    }

    // =================================================================================
    //  Small helpers
    // =================================================================================

    /** Gamepad 1 Back: the robot is at the RESET spot, so set the pose there. */
    private static String resetPose(Pinpoint pinpoint) {
        // 12/30 corner reset COMMENTED OUT for now (the corner was picked from the stale pose).
        // return pinpoint.resetToCorner(null);
        pinpoint.setPose(RobotConstants.Pinpoint.RESET_X,
                RobotConstants.Pinpoint.RESET_Y,
                RobotConstants.Pinpoint.RESET_HEADING_DEG);
        return "RESET spot (gamepad 1 Back)";
    }

    /** Turns a held button into a single "pressed" event. */
    private static class Edge {
        private boolean last = false;

        boolean pressed(boolean now) {
            boolean p = now && !last;
            last = now;
            return p;
        }
    }

    /**
     * Turns a stick into +1 / -1 steps: one step per push, repeating while held.
     * Uses the same feel as the turret nudge (cutoffs and repeat time in Controls).
     */
    private static class StickRepeater {
        private int direction = 0;
        private long nextStepMs = 0;

        int step(double value) {
            int dir = direction;
            if (value >= Controls.TURRET_STICK_THRESHOLD)              dir = 1;
            else if (value <= -Controls.TURRET_STICK_THRESHOLD)        dir = -1;
            else if (Math.abs(value) <= Controls.TURRET_STICK_NEUTRAL) dir = 0;

            long now = System.currentTimeMillis();
            int out = 0;
            if (dir != 0 && (dir != direction || now >= nextStepMs)) {
                out = dir;
                nextStepMs = now + Controls.TURRET_NUDGE_REPEAT_MS;
            }
            direction = dir;
            return out;
        }
    }
}
