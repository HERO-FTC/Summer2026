package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.components.Shooter;
import org.firstinspires.ftc.teamcode.components.AimMath;
import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.RobotHardware;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import static org.firstinspires.ftc.teamcode.config.AutoConstants.*;

/*
 * 2026-12-28 (late): SHARED settings (robot size, preload timing / speed / trim, intake
 * powers, garden, drive and push powers, second-shot and flower settings) now come from
 * config/AutoConstants, the same values as the red autos: change them THERE. This file keeps
 * only the blue / this-auto specific values (positions, aim point, pipelines, switches).
 * Removed: the old crossing curve, the unused DRIVE_POWER 0.90 and PRELOAD_TEST_EXTRA_SECONDS.
 * The history below uses the old names in places.
 *
 * 1HB: shoot the preload, sweep the garden, cross the field.
 *
 * Ported to V3 on 2026-12-24 (was RoboInit + IntakeSubsystemV2 + ShooterTurretSubsystemV2):
 *  - Uses RobotHardware + components Intake / Shooter / Turret, and RobotConstants.Auto.
 *  - No servo moves in INIT. Gate, hood, brake and flower bar get their first command
 *    after PLAY (flower bar stays UP). Turret stays limp while RobotConstants.Turret.ENABLED
 *    is false.
 *  - No flywheel "boost"; the flywheel spins up under velocity control for SPINUP_SECONDS.
 *  - V3 parts move hardware only in update(), so loop() calls them every time.
 *
 * 2026-12-28 step 1: the preload is AIMED. From PLAY until the preload is fed, the turret
 * points at the BLUE aim point (RobotConstants.Aim, far point here) from the live Pedro
 * pose, with the same math and turret correction as the AutoAim TeleOp (components/AimMath).
 * From the start pose the hive is about 140 deg to the right, just past the turret's right
 * limit (about 136.5): the turret stops at the limit, about 3.5 deg short ("at limit").
 *
 * 2026-12-28 START POSE MEASURED on the field: facing the blue wall (heading 0), LEFT side
 * flush on the far wall, back edge on the tile seam 48 in from the blue wall (front of the
 * drive frame about 30 in from the blue wall). Robot 16.4 in wide, 17.8 in long:
 *   x = 144 - 48 + 8.9 = 104.9,  y = 144 - 8.2 = 135.8.
 * The old start (120.66, 131.01) was 15.76 in too far toward the blue wall and 4.79 in too
 * far from the far wall. Every path point moved by the same (-15.76, +4.79), so the robot
 * drives exactly the same moves as before; only the numbers now match the field (aim and
 * the TeleOp hand-off). From here the preload turret angle is about -124 deg (in reach).
 *
 * 2026-12-28 PRELOAD ONLY (for testing): spin up, aimed preload shot, then everything
 * stops and the robot stays at the start. Flower bar stays UP the whole time. The garden
 * sweep, garden hold and crossing are COMMENTED OUT in advancePhase() (paths are still
 * built, so turning them back on = un-commenting those lines).
 *
 * 2026-12-28 GARDEN PICKUP back on: after the preload, the garden sweep (forward 33.2 in, to
 * x 138.1; was 10.5 in, too short; GARDEN_END_FRONT_GAP_IN) at
 * GARDEN_PICKUP_POWER, intake collecting, flower bar UP) and the 2 s garden hold run, then
 * everything stops. The crossing is still commented out. PRELOAD_TEST_EXTRA_SECONDS set to 0.
 *
 * 2026-12-28 PARK back on (replaces the old crossing curve, which now bent toward the hive):
 * after the garden hold, always facing the blue wall (heading 0):
 *   1. back away from the blue wall to the lane x = PARK_LANE_X (clear of the stand on the
 *      blue wall),
 *   2. straight down the field to y = PARK_Y,
 *   3. WALL PUSH: forward at PARK_PUSH_POWER until the flower bar is against the blue wall
 *      (PARK_PUSH_SECONDS), then the pose X is SET to WALL_TOUCH_X, so the pose handed to
 *      TeleOp starts with an exact X (Y and heading stay from the odometry).
 * Built at the end of the garden hold from the robot's REAL pose (the sweep may stop at the
 * wall before its end point). Park spot from the field photos 12/28: next to the blue wall,
 * close to the original 1HB park (132.9, 47.6). Driven at PARK_POWER (0.95, as red, 12/28).
 *
 * 2026-12-28 preload trim: + RobotConstants.Auto.PRELOAD_TRIM_DEG (+10.5, to the left) on top
 * of the aim. Found in the blue AutoAim TeleOp at the 1HB start pose: trim +10.5 went in.
 */
@Autonomous(name = "BH - S", group = "Pedro Pathing")   // 12/30: was "1HB"
public class BHS extends OpMode {
    // ---- Shared values come from config/AutoConstants (robot size, preload, intake powers,
    //      garden, drive / push, second shot, flower). Change them THERE. ----

    // ---- Start (measured 12/28): facing the blue wall, left side on the far wall, back on
    //      the seam 48 in from the blue wall: x = 144 - 48 + 8.9, y = 144 - 8.2 ----
    private final Pose start = new Pose(104.9, 135.8, Math.toRadians(0.0));        // was (120.66, 131.01)
    /** Garden end: front of the drive frame GARDEN_END_FRONT_GAP_IN from the blue wall (past it
     *  on paper; SWEEP_MAX_S ends the sweep): x = 144 - gap - half length = 138.1. */
    private final Pose gardenEnd = new Pose(144.0 - GARDEN_END_FRONT_GAP_IN - HALF_LENGTH, 135.8,
            Math.toRadians(0.0));

    // ---- Park (2026-12-28) ----
    /** Lane for driving down the field: robot center x. Front of the flower bar about
     *  144 - (116 + 8.9 + 4.5) = 14.6 in from the blue wall, clear of the stand on that wall. */
    private static final double PARK_LANE_X = 116.0;
    /** Park: robot center y (in from the audience wall), as the original 1HB park (47.59). */
    private static final double PARK_Y = 47.6;
    /** Robot center x with the flower bar touching the blue wall. From the park photo 12/28:
     *  back of the robot about 21.7 in from the blue wall -> 144 - 21.7 + 8.9 = 131.2. */
    private static final double WALL_TOUCH_X = 131.2;

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private Follower follower;
    private RobotHardware hw;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private PathChain sweep;
    private Phase phase = Phase.READY;
    private String aimText = "not aimed yet";

    @Override
    public void init() {
        hw = new RobotHardware(hardwareMap);
        intake = new Intake(hw);
        shooter = new Shooter(hw);
        turret = new Turret(hw);
        intake.init();          // motors stopped; flower bar UP is sent after PLAY
        intake.setPowers(INTAKE_POWER, INTAKE2_COLLECT_FRACTION, INTAKE2_FEED_POWER);
        shooter.init();         // flywheel stopped; gate closed, brake off, hood default after PLAY
        turret.init();          // FRONT is sent after PLAY unless aimPreload() set a target first
        shooter.setSpeedPercent(SHOOTER_SPEED_PERCENT);

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        sweep = follower.pathBuilder()
                .addPath(new BezierLine(start, gardenEnd))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(500.0)
                .build();
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("1HB pose", follower.getPose());
        hw.addTelemetry(telemetry);     // lists any missing devices
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        phaseTimer.reset();
        shooter.setFlywheelOn(true);
        aimPreload();           // before the first update(): the turret goes straight to the aim
        phase = Phase.SPINUP;
    }

    @Override
    public void loop() {
        hw.clearBulkCache();

        if (phase != Phase.FINISHED && phase != Phase.TIMED_OUT) {
            if (autoTimer.seconds() >= AUTO_LIMIT_S) {
                finish(Phase.TIMED_OUT);
            } else {
                follower.update();
                savePose();                 // hand the pose to TeleOp (config/PoseStorage)
                if (phase == Phase.SPINUP || phase == Phase.PRELOAD_FEED) aimPreload();
                advancePhase();
            }
        }

        // Send this loop's commands to the hardware.
        shooter.update();
        intake.update();
        turret.update();

        telemetry.addData("1HB", phase);
        telemetry.addData("Pose", follower.getPose());
        telemetry.addData("Preload aim", aimText);
        telemetry.addData("Shooter RPM", "top %.0f / bottom %.0f  (target %.0f)",
                shooter.getRpmTop(), shooter.getRpmBottom(), shooter.getTargetRpm());
        intake.addTelemetry(telemetry);
        telemetry.update();
    }

    private void advancePhase() {
        switch (phase) {
            case SPINUP:
                if (phaseTimer.seconds() >= INTAKE_START_S) {
                    intake.setMode(Intake.Mode.COLLECT);     // intake 0.99, intake2 20%
                }
                if (phaseTimer.seconds() >= GATE_OPEN_S) {
                    shooter.setGateOpen(true);
                    intake.setFeeding(true);                 // intake2 full power
                    phaseTimer.reset();
                    phase = Phase.PRELOAD_FEED;
                }
                break;
            case PRELOAD_FEED:
                if (phaseTimer.seconds() >= FEED_S) {
                    shooter.setGateOpen(false);
                    shooter.setFlywheelOn(false);
                    intake.setFeeding(false);                // keep collecting during the sweep
                    follower.followPath(sweep, GARDEN_POWER, true);
                    phaseTimer.reset();                      // for SWEEP_MAX_S
                    phase = Phase.SWEEPING;
                }
                break;
            case SWEEPING:
                if (!follower.isBusy() || phaseTimer.seconds() >= SWEEP_MAX_S) {
                    if (follower.isBusy()) follower.breakFollowing();   // stopped by the wall
                    phaseTimer.reset();
                    phase = Phase.GARDEN_HOLD;
                }
                break;
            case GARDEN_HOLD:
                if (phaseTimer.seconds() >= GARDEN_HOLD_S) {
                    intake.setMode(Intake.Mode.OFF);         // done collecting
                    follower.followPath(buildPark(), DRIVE_POWER, true);
                    phase = Phase.CROSSING;                  // parking (drive to the park spot)
                }
                break;
            case CROSSING:
                if (!follower.isBusy()) {
                    follower.followPath(buildWallPush(), PUSH_POWER, true);
                    phaseTimer.reset();
                    phase = Phase.WALL_PUSH;
                }
                break;
            case WALL_PUSH:
                if (phaseTimer.seconds() >= PUSH_S || !follower.isBusy()) {
                    if (follower.isBusy()) follower.breakFollowing();
                    // Flower bar is on the blue wall: X is known exactly. Keep Y and heading.
                    Pose p = follower.getPose();
                    follower.setPose(new Pose(WALL_TOUCH_X, p.getY(), p.getHeading()));
                    finish(Phase.FINISHED);              // saves the corrected pose for TeleOp
                }
                break;
            default:
                break;
        }
    }

    private void finish(Phase finalPhase) {
        stop();
        phase = finalPhase;
    }

    private void stopMechanisms() {
        if (shooter != null) shooter.stop();    // flywheel off, gate closed, brake released
        if (intake != null) intake.stop();      // both motors off, flower bar UP
        if (turret != null) turret.stop();
    }

    /** Park path from where the robot really is now: back off, then down the lane. */
    private PathChain buildPark() {
        Pose now = follower.getPose();
        Pose heading0 = new Pose(now.getX(), now.getY(), Math.toRadians(0.0));
        Pose laneTop = new Pose(PARK_LANE_X, now.getY(), Math.toRadians(0.0));
        Pose laneBottom = new Pose(PARK_LANE_X, PARK_Y, Math.toRadians(0.0));
        return follower.pathBuilder()
                .addPath(new BezierLine(heading0, laneTop))
                .setConstantHeadingInterpolation(0.0)
                .addPath(new BezierLine(laneTop, laneBottom))
                .setConstantHeadingInterpolation(0.0)
                .setTimeoutConstraint(850.0)
                .build();
    }

    /** Last park leg: forward into the blue wall (aims a little past it, ended by time). */
    private PathChain buildWallPush() {
        Pose now = follower.getPose();
        Pose from = new Pose(now.getX(), now.getY(), Math.toRadians(0.0));
        Pose past = new Pose(WALL_TOUCH_X + PUSH_PAST_IN, now.getY(), Math.toRadians(0.0));
        return follower.pathBuilder()
                .addPath(new BezierLine(from, past))
                .setConstantHeadingInterpolation(0.0)
                .build();
    }

    /** Point the turret at the blue aim point from the current pose (preload shot). */
    private void aimPreload() {
        Pose p = follower.getPose();
        if (p == null) return;
        double x = p.getX(), y = p.getY(), h = Math.toDegrees(p.getHeading());
        double[] aim = AimMath.aimPoint(true, y);                     // 1HB = BLUE
        double real = AimMath.realTurretAngle(x, y, h, aim[0], aim[1])
                + PRELOAD_TRIM_DEG;                  // + = left
        double table = AimMath.tableAngleFor(real);
        double cmd = AimMath.clampToSafe(table);
        turret.setPosition(Turret.positionForAngle(cmd));
        aimText = String.format("(%.1f, %.1f)  turret %.1f deg real (trim %+.1f)  tr %.3f%s",
                aim[0], aim[1], real, PRELOAD_TRIM_DEG, turret.getPosition(),
                cmd != table ? "  AT LIMIT" : "");
    }

    /** Save the follower's pose for the TeleOp that runs next (inches, degrees). */
    private void savePose() {
        if (follower == null) return;
        Pose p = follower.getPose();
        if (p != null) PoseStorage.save(p.getX(), p.getY(), Math.toDegrees(p.getHeading()), "1HB");
    }

    @Override
    public void stop() {
        savePose();                         // final pose for TeleOp
        stopMechanisms();
        if (follower != null) {
            follower.breakFollowing();
        }
    }

    private enum Phase {
        READY, SPINUP, PRELOAD_FEED, SWEEPING, GARDEN_HOLD, CROSSING, WALL_PUSH, FINISHED, TIMED_OUT
    }
}
