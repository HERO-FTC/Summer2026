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
import org.firstinspires.ftc.teamcode.components.TagCamera;
import org.firstinspires.ftc.teamcode.components.AimMath;
import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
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
 * 2HB (2026-12-28): a copy of 1HB (preload, garden sweep, same timings and settings), but
 * instead of parking it drives straight down to the AUDIENCE side and SHOOTS the garden
 * balls into the blue audience hive.
 *
 *   - The flywheel keeps running after the preload (1HB turns it off).
 *   - After the garden hold: back off to the lane x = PARK_LANE_X, straight down to
 *     y = AUDIENCE_SHOT_Y (near the audience wall), facing the blue wall (heading 0).
 *     Flywheel stays at the preload speed (RobotConstants.Auto.SHOOTER_SPEED_PERCENT, 51%).
 *   - From the start of the drive down, the turret aims at the BLUE AUDIENCE aim point
 *     (AimMath, no trim); the Limelight (pipeline 2, tags 38-41) is shown and counted only,
 *     NOT used for aiming yet.
 *   - AUDIENCE_SPINUP: wait until the flywheel is at speed and the turret has stopped moving
 *     (at most AUDIENCE_READY_MAX_SECONDS), then AUDIENCE_FEED: gate open + feed for
 *     FEED_SECONDS.
 *   - TAGS REQUIRED (2026-12-28): the audience shot only starts once the Limelight has seen
 *     a blue audience hive tag in the last TAG_RECENT_SECONDS. Without tags it keeps waiting.
 *   - FAILSAFE: at PARK_DEADLINE_SECONDS (25 s, the last 5 s) the robot goes to park from
 *     wherever it is, whatever it was doing (shot skipped or cut short). It goes back to the
 *     lane x = PARK_LANE_X first, so it never cuts across toward the stand on the blue wall.
 *   - PARK (same spot as 1HB): gate closed, flywheel and intake off; up the lane to
 *     y = PARK_Y, then the same wall push as 1HB (flower bar on the blue wall, PARK_PUSH_*),
 *     pose X set to WALL_TOUCH_X for the TeleOp hand-off, then everything stops.
 *
 * Below: the 1HB notes this was copied from.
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
@Autonomous(name = "BH - 2S", group = "Pedro Pathing")   // 12/30: was "2HB"
public class BH2S extends OpMode {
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
    /** 2HB: where it shoots on the audience side: robot center y, on the lane x = PARK_LANE_X.
     *  From (116, 14) facing the blue wall the blue audience aim point is about 122 deg to the
     *  left (in reach) and 53.6 in away. */
    private static final double AUDIENCE_SHOT_Y = 14.0;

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
    private TagCamera tagCam;
    private double firstSeenAt = -1;     // auto time (s) the hive tags were first seen
    private double lastSeenAt = -1;      // auto time (s) the hive tags were last seen
    private String shotText = "not yet";
    private int mostTags = 0;            // most tags seen at once
    private String hiveAimText = "not yet";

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
        tagCam = new TagCamera(hardwareMap);
        tagCam.start(TagCamera.pipelineFor(true, false));   // blue audience (2); camera only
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
        telemetry.addData("2HB pose", follower.getPose());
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
                updateTags();               // fresh tag reading before deciding to shoot
                if (autoTimer.seconds() >= PARK_DEADLINE_S && !isParkingOrDone()) {
                    goParkNow();            // FAILSAFE: last 5 s
                } else {
                    advancePhase();
                }
            }
        }

        // Send this loop's commands to the hardware.
        shooter.update();
        intake.update();
        turret.update();

        telemetry.addData("2HB", phase);
        telemetry.addData("Pose", follower.getPose());
        telemetry.addData("Preload aim", aimText);
        telemetry.addData("Audience shot", shotText);
        telemetry.addData("Hive aim", hiveAimText);
        telemetry.addData("Hive tags", tagSummary());
        tagCam.addTelemetry(telemetry);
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
                    // 2HB: flywheel keeps running for the audience shot (1HB turns it off here)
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
                    follower.followPath(buildToAudience(), DRIVE_POWER, true);
                    phase = Phase.CROSSING;                  // driving down to the audience side
                }
                break;
            case CROSSING:
                aimAtAudienceHive();                     // turn the turret toward the hive early
                if (!follower.isBusy()) {
                    phaseTimer.reset();
                    phase = Phase.AUDIENCE_SPINUP;
                }
                break;
            case AUDIENCE_SPINUP:
                aimAtAudienceHive();
                if (!tagsRecent()) {
                    shotText = "WAITING for hive tags (parks at "
                            + String.format("%.0f s if none)", PARK_DEADLINE_S);
                } else if ((shooter.isAtSpeed() && !turret.isMoving())
                        || phaseTimer.seconds() >= READY_MAX_S) {
                    shotText = String.format("SHOOTING at %.1f s (tags %s)", autoTimer.seconds(), tagCam.getIds());
                    shooter.setGateOpen(true);
                    intake.setMode(Intake.Mode.COLLECT);     // front intake pushes balls up
                    intake.setFeeding(true);                 // intake2 full power
                    phaseTimer.reset();
                    phase = Phase.AUDIENCE_FEED;
                }
                break;
            case AUDIENCE_FEED:
                aimAtAudienceHive();
                if (phaseTimer.seconds() >= FEED_S) {
                    goParkNow();
                }
                break;
            case PARKING:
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
        if (tagCam != null) tagCam.stop();
    }

    /** 2HB: from where the robot really is now: back off to the lane, then straight down to
     *  the audience side. */
    private PathChain buildToAudience() {
        Pose now = follower.getPose();
        Pose heading0 = new Pose(now.getX(), now.getY(), Math.toRadians(0.0));
        Pose laneTop = new Pose(PARK_LANE_X, now.getY(), Math.toRadians(0.0));
        Pose laneBottom = new Pose(PARK_LANE_X, AUDIENCE_SHOT_Y, Math.toRadians(0.0));
        return follower.pathBuilder()
                .addPath(new BezierLine(heading0, laneTop))
                .setConstantHeadingInterpolation(0.0)
                .addPath(new BezierLine(laneTop, laneBottom))
                .setConstantHeadingInterpolation(0.0)
                .setTimeoutConstraint(850.0)
                .build();
    }

    private boolean isParkingOrDone() {
        return phase == Phase.PARKING || phase == Phase.WALL_PUSH
                || phase == Phase.FINISHED || phase == Phase.TIMED_OUT;
    }

    /** Stop shooting/collecting and drive to the park (used after the shot and by the failsafe). */
    private void goParkNow() {
        if (phase != Phase.AUDIENCE_FEED && phase.ordinal() < Phase.AUDIENCE_FEED.ordinal()
                && autoTimer.seconds() >= PARK_DEADLINE_S) {
            shotText = String.format("SKIPPED: failsafe park at %.1f s%s", autoTimer.seconds(),
                    firstSeenAt < 0 ? " (tags never seen)" : "");
        } else if (phase == Phase.AUDIENCE_FEED && phaseTimer.seconds() < FEED_S) {
            shotText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
        }
        if (follower.isBusy()) follower.breakFollowing();
        shooter.setGateOpen(false);
        shooter.setFlywheelOn(false);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.OFF);
        follower.followPath(buildToPark(), DRIVE_POWER, true);
        phase = Phase.PARKING;
    }

    /** true if a blue audience hive tag was seen in the last TAG_RECENT_S. */
    private boolean tagsRecent() {
        return lastSeenAt >= 0 && autoTimer.seconds() - lastSeenAt <= TAG_RECENT_S;
    }

    /** Park, first part: from where the robot is now, over to the lane (if not on it) and
     *  along the lane to y = PARK_Y. */
    private PathChain buildToPark() {
        Pose now = follower.getPose();
        Pose from = new Pose(now.getX(), now.getY(), Math.toRadians(0.0));
        Pose laneHere = new Pose(PARK_LANE_X, now.getY(), Math.toRadians(0.0));
        Pose laneAtPark = new Pose(PARK_LANE_X, PARK_Y, Math.toRadians(0.0));
        if (Math.abs(now.getX() - PARK_LANE_X) < 1.0) {      // already on the lane
            return follower.pathBuilder()
                    .addPath(new BezierLine(from, laneAtPark))
                    .setConstantHeadingInterpolation(0.0)
                    .setTimeoutConstraint(850.0)
                    .build();
        }
        return follower.pathBuilder()
                .addPath(new BezierLine(from, laneHere))
                .setConstantHeadingInterpolation(0.0)
                .addPath(new BezierLine(laneHere, laneAtPark))
                .setConstantHeadingInterpolation(0.0)
                .setTimeoutConstraint(850.0)
                .build();
    }

    /** Park, last part (same as 1HB): forward into the blue wall, ended by time. */
    private PathChain buildWallPush() {
        Pose now = follower.getPose();
        Pose from = new Pose(now.getX(), now.getY(), Math.toRadians(0.0));
        Pose past = new Pose(WALL_TOUCH_X + PUSH_PAST_IN, now.getY(), Math.toRadians(0.0));
        return follower.pathBuilder()
                .addPath(new BezierLine(from, past))
                .setConstantHeadingInterpolation(0.0)
                .build();
    }

    /** Turret at the BLUE AUDIENCE aim point from the current pose (no trim). */
    private void aimAtAudienceHive() {
        Pose p = follower.getPose();
        if (p == null) return;
        double x = p.getX(), y = p.getY(), h = Math.toDegrees(p.getHeading());
        double ax = RobotConstants.Aim.BLUE_AUDIENCE_AIM_X, ay = RobotConstants.Aim.BLUE_AUDIENCE_AIM_Y;
        double real = AimMath.realTurretAngle(x, y, h, ax, ay);
        double table = AimMath.tableAngleFor(real);
        double cmd = AimMath.clampToSafe(table);
        turret.setPosition(Turret.positionForAngle(cmd));
        hiveAimText = String.format("(%.1f, %.1f)  turret %.1f deg real  tr %.3f%s",
                ax, ay, real, turret.getPosition(), cmd != table ? "  AT LIMIT" : "");
    }

    /** Read the Limelight (blue audience pipeline) and remember when the tags were first seen. */
    private void updateTags() {
        tagCam.setPipeline(TagCamera.pipelineFor(true, false));
        tagCam.update();
        if (tagCam.hasTags()) {
            if (firstSeenAt < 0 && phase != Phase.READY) firstSeenAt = autoTimer.seconds();
            if (phase != Phase.READY) lastSeenAt = autoTimer.seconds();
            mostTags = Math.max(mostTags, tagCam.getCount());
        }
    }

    private String tagSummary() {
        String now = tagCam.hasTags()
                ? String.format("SEEING %d (%s) tx %+.1f ty %+.1f", tagCam.getCount(), tagCam.getIds(),
                        tagCam.getTx(), tagCam.getTy())
                : "none now";
        String first = firstSeenAt < 0 ? "never seen yet"
                : String.format("first seen at %.1f s, most %d at once", firstSeenAt, mostTags);
        return now + "  |  " + first;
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
        if (p != null) PoseStorage.save(p.getX(), p.getY(), Math.toDegrees(p.getHeading()), "2HB");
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
        READY, SPINUP, PRELOAD_FEED, SWEEPING, GARDEN_HOLD, CROSSING, AUDIENCE_SPINUP, AUDIENCE_FEED,
        PARKING, WALL_PUSH, FINISHED, TIMED_OUT
    }
}
