package org.firstinspires.ftc.teamcode.TeleOp.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.components.AimTable;
import org.firstinspires.ftc.teamcode.components.Drive;
import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.components.Pinpoint;
import org.firstinspires.ftc.teamcode.components.Shooter;
import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotConstants.Controls;
import org.firstinspires.ftc.teamcode.config.RobotHardware;

/*
 * =====================================================================================
 *  LookupAim  (v3 test, 2026-12-25)        Driver Station: "V3 lookupAim (teach red)"
 *  Teaches the RED turret lookup table (RobotConstants.Aim.RED_TABLE_FILE).
 *
 *  How to teach a spot:
 *   1. Start the pose: gamepad 1 Back with the robot in the reset corner (or run an
 *      auto first: the pose is handed over).
 *   2. Drive to a spot where you shoot (first two tile rows on either side; the middle
 *      two rows can't be saved).
 *   3. Aim with gamepad 2 right stick (fine steps) until shots go in. Shoot to check.
 *   4. Gamepad 1 X = save the spot. Gamepad 1 B = delete the last saved spot.
 *  Each save writes the file at once. "Table here" shows what auto-aim would do at the
 *  current spot, so you can check a taught area by driving around it.
 *
 *  GAMEPAD 1: drive like TeleOp (left stick move, right stick turn, triggers fast/slow),
 *             RB/LB flywheel speed +/-, A 50%, Y 52%,
 *             Back = reset pose, X = SAVE spot, B = DELETE last spot
 *  GAMEPAD 2: same as TeleOp (A intake, Y reverse, X flywheel, LT shoot, RT flower,
 *             RB brake, left stick hood, LB hood default, dpad turret presets),
 *             right stick = turret nudge in fine steps (RobotConstants.Aim.TEACH_NUDGE_STEP)
 *  Nothing moves in INIT.
 * =====================================================================================
 */
// 2026-12-27: hidden from the Driver Station (only the two AutoAim tests are shown).
// Delete the @Disabled line below to show it again.
@Disabled
@TeleOp(name = "V3 lookupAim (teach red)", group = "v3 Test")
public class LookupAim extends LinearOpMode {

    @Override
    public void runOpMode() {
        // ---------------- INIT ----------------
        RobotHardware hw = new RobotHardware(hardwareMap);
        Drive drive = new Drive(hw);
        Intake intake = new Intake(hw);
        Shooter shooter = new Shooter(hw);
        Turret turret = new Turret(hw);
        Pinpoint pinpoint = new Pinpoint(hardwareMap);
        AimTable table = new AimTable(RobotConstants.Aim.RED_TABLE_FILE);

        drive.init();
        intake.init();
        shooter.init();
        turret.init();

        telemetry.addLine("Calibrating Pinpoint - keep the robot STILL");
        telemetry.update();
        pinpoint.init();

        String poseFrom;
        if (PoseStorage.isFresh(RobotConstants.Pinpoint.HANDOFF_MAX_AGE_S)) {
            pinpoint.setPose(PoseStorage.getX(), PoseStorage.getY(), PoseStorage.getHeadingDeg());
            poseFrom = String.format("auto \"%s\"", PoseStorage.getSource());
        } else {
            poseFrom = "default start - press GP1 Back in the reset corner";
        }

        table.load();
        String message = table.getLastError() != null ? table.getLastError()
                : "Loaded " + table.size() + " spots";

        Edge g1Rb = new Edge(), g1Lb = new Edge(), g1A = new Edge(), g1Y = new Edge();
        Edge g1Back = new Edge(), g1X = new Edge(), g1B = new Edge();
        Edge g2A = new Edge(), g2Y = new Edge(), g2X = new Edge();
        Edge g2Rb = new Edge(), g2Lb = new Edge();
        StickRepeater hoodStick = new StickRepeater();

        while (opModeInInit()) {
            pinpoint.update();
            if (g1Back.pressed(gamepad1.back || gamepad1.share)) poseFrom = resetPose(pinpoint);
            telemetry.addLine("lookupAim: teach the RED turret table");
            pinpoint.addTelemetry(telemetry);
            telemetry.addData("Pose from", poseFrom);
            telemetry.addData("Table", "%s  (%d spots)", table.getPath(), table.size());
            telemetry.addData("Note", message);
            telemetry.addLine("GP1: Back reset pose | X save spot | B delete last");
            telemetry.update();
        }
        if (isStopRequested()) return;
        PoseStorage.clear();

        // ---------------- LOOP ----------------
        try {
            while (opModeIsActive()) {
                hw.clearBulkCache();
                boolean poseOk = pinpoint.update();

                // Gamepad 1: drive + flywheel speed (same as TeleOp)
                drive.setInput(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        gamepad1.right_trigger, gamepad1.left_trigger);
                if (g1Rb.pressed(gamepad1.right_bumper)) shooter.adjustSpeedPercent(RobotConstants.Shooter.SPEED_STEP_PERCENT);
                if (g1Lb.pressed(gamepad1.left_bumper))  shooter.adjustSpeedPercent(-RobotConstants.Shooter.SPEED_STEP_PERCENT);
                if (g1A.pressed(gamepad1.a || gamepad1.cross))    shooter.setSpeedPercent(RobotConstants.Shooter.DEFAULT_SPEED_PERCENT);
                if (g1Y.pressed(gamepad1.y || gamepad1.triangle)) shooter.setSpeedPercent(RobotConstants.Shooter.PRESET_SPEED_PERCENT);
                if (g1Back.pressed(gamepad1.back || gamepad1.share)) poseFrom = resetPose(pinpoint);

                // Gamepad 1: teaching
                if (g1X.pressed(gamepad1.x || gamepad1.square)) {
                    if (!poseOk) {
                        message = "NOT saved: Pinpoint not ready";
                    } else if (AimTable.zoneOf(pinpoint.getY()) == AimTable.Zone.HOLD) {
                        message = "NOT saved: middle two rows (hold zone)";
                    } else {
                        table.add(pinpoint.getX(), pinpoint.getY(), pinpoint.getHeadingDeg(),
                                turret.getAngleDeg(), turret.getPosition());
                        message = table.save()
                                ? String.format("Saved spot #%d (%s)", table.size(), AimTable.zoneOf(pinpoint.getY()))
                                : table.getLastError();
                    }
                }
                if (g1B.pressed(gamepad1.b || gamepad1.circle)) {
                    if (table.removeLast()) {
                        message = table.save() ? "Deleted last spot, " + table.size() + " left"
                                : table.getLastError();
                    } else {
                        message = "Nothing to delete";
                    }
                }

                // Gamepad 2: same as TeleOp, turret nudge in fine steps
                if (g2A.pressed(gamepad2.a || gamepad2.cross))    intake.toggleCollect();
                if (g2Y.pressed(gamepad2.y || gamepad2.triangle)) intake.toggleReverse();
                if (g2X.pressed(gamepad2.x || gamepad2.square))   shooter.toggleFlywheel();
                if (g2Rb.pressed(gamepad2.right_bumper))          shooter.toggleBrake();
                intake.setFlowerEngaged(gamepad2.right_trigger > Controls.TRIGGER_PRESSED);

                if (gamepad2.dpad_up)          turret.goTo(Turret.Preset.FRONT);
                else if (gamepad2.dpad_left)   turret.goTo(Turret.Preset.LEFT);
                else if (gamepad2.dpad_right)  turret.goTo(Turret.Preset.RIGHT);
                else if (gamepad2.dpad_down)   turret.goTo(Turret.Preset.DOWN);
                else turret.nudgeFromStick(gamepad2.right_stick_x, RobotConstants.Aim.TEACH_NUDGE_STEP);

                int hoodStep = hoodStick.step(-gamepad2.left_stick_y);
                if (hoodStep != 0) shooter.adjustHood(hoodStep);
                if (g2Lb.pressed(gamepad2.left_bumper)) shooter.resetHood();

                boolean gateOpen = gamepad2.left_trigger > Controls.TRIGGER_PRESSED;
                shooter.setGateOpen(gateOpen);
                intake.setFeeding(gateOpen);

                drive.setLocked(shooter.isBrakeOn());
                drive.update();
                intake.update();
                shooter.update();
                turret.update();

                // Telemetry
                double heading = pinpoint.getHeadingDeg();
                double turretDeg = turret.getAngleDeg();
                telemetry.addData("Note", message);
                pinpoint.addTelemetry(telemetry);
                telemetry.addData("Pose from", poseFrom);
                telemetry.addData("Zone", AimTable.zoneOf(pinpoint.getY()));
                telemetry.addData("Turret", "tr %.3f = %.1f deg   aim on field %.1f deg",
                        turret.getPosition(), turretDeg, AimTable.wrap360(heading + turretDeg));
                double tableDeg = table.turretAngleAt(pinpoint.getX(), pinpoint.getY(), heading);
                if (Double.isNaN(tableDeg)) {
                    telemetry.addData("Table here", "HOLD (middle rows or no spots in this zone)");
                } else {
                    telemetry.addData("Table here", "turret %.1f deg (now %.1f, diff %.1f)",
                            tableDeg, turretDeg, AimTable.diffDeg(tableDeg, turretDeg));
                }
                telemetry.addData("Spots", "%d  (audience %d / far %d)", table.size(),
                        table.count(AimTable.Zone.AUDIENCE), table.count(AimTable.Zone.FAR));
                shooter.addTelemetry(telemetry);
                telemetry.addLine("GP1: X save | B delete last | Back reset pose");
                telemetry.update();
            }
        } finally {
            drive.stop();
            intake.stop();
            shooter.stop();
            turret.stop();
        }
    }

    private static String resetPose(Pinpoint pinpoint) {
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

    /** Turns a stick into +1 / -1 steps: one step per push, repeating while held. */
    private static class StickRepeater {
        private int dir = 0;
        private long nextMs = 0;
        int step(double value) {
            int d = dir;
            if (value >= Controls.TURRET_STICK_THRESHOLD)        d = 1;
            else if (value <= -Controls.TURRET_STICK_THRESHOLD)  d = -1;
            else if (Math.abs(value) <= Controls.TURRET_STICK_NEUTRAL) d = 0;
            long now = System.currentTimeMillis();
            int out = 0;
            if (d != 0 && (d != dir || now >= nextMs)) {
                out = d;
                nextMs = now + Controls.TURRET_NUDGE_REPEAT_MS;
            }
            dir = d;
            return out;
        }
    }
}
