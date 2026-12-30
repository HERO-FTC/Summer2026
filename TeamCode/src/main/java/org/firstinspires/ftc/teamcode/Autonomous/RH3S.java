package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.AimMath;
import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.components.Shooter;
import org.firstinspires.ftc.teamcode.components.TagCamera;
import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotHardware;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import static org.firstinspires.ftc.teamcode.config.AutoConstants.*;

/*
 * =====================================================================================
 *  2HR FLOWER RETURN  (red, AUDIENCE side, 2026-12-29)  Driver Station: "RH - 3S^" (was "2HR Flower Return")
 *  Copy of 2HR: preload + garden as 2HR, but instead of driving up the field it comes back
 *  to the preload spot and shoots again, then picks up from flower 2 (as 2HR Flower), comes
 *  back to the preload spot once more and shoots, then parks as 2HR. Curves instead of
 *  strafe-and-corner moves. The robot faces the RED wall the whole auto (no turns).
 *
 *  SHARED settings are in config/AutoConstants (preload timing / speed / trim, intake,
 *  garden, drive / push, flower); aim points in RobotConstants; aiming uses AimMath.
 *  THIS file keeps only what is this-auto specific (SETTINGS below).
 *
 *  Field: x 0 = red wall, x 144 = blue wall, y 0 = audience wall, y 144 = far wall.
 *
 *  1. START (as 2HR): facing the RED wall, LEFT side flush on the AUDIENCE wall, back of the
 *     robot on the tile seam 48 in from the red wall. Robot center (39.1, 8.2).
 *  2. PRELOAD (as 2HR): flywheel on, turret aims at the RED AUDIENCE aim point
 *     (+ PRELOAD_TRIM_DEG); intake on at INTAKE_START_S, gate opens at GATE_OPEN_S, feed FEED_S.
 *  3. GARDEN (as 2HR): gate closes, flywheel keeps running, intake collects; forward toward
 *     the red wall (SWEEP_MAX_S at most), then GARDEN_HOLD_S.
 *  4. BACK TO THE PRELOAD SPOT + SHOT 2: straight back to the start pose; same aim as the
 *     preload, Limelight pipeline 1 (tags 34-37). Shoots once a tag was seen in the last
 *     TAG_RECENT_S and the flywheel is at speed (or READY_MAX_S): gate open, feed SHOT_FEED_S (2 s).
 *     No tag: waits until the failsafe (HR_PARK_DEADLINE_S, 26 s) and parks; it does NOT
 *     go to the flower without shooting (12/30; was: skip after 2 s and go to the flower).
 *  5. FLOWER 2 (as 2HR Flower; flywheel keeps running, intake collects): one curve to
 *     (FLOWER_STRAFE_X, FLOWER_Y), bar DOWN (FLOWER_BAR_DOWN_S), slowly in to FLOWER_STOP_X
 *     (FLOWER_MAX_S at most), hold FLOWER_HOLD_S, back out to FLOWER_STRAFE_X with the bar
 *     down, bar UP.
 *  6. BACK TO THE PRELOAD SPOT + SHOT 3: the flower curve in reverse to the start pose; same
 *     shot as step 4. No tag: waits until the failsafe (HR_PARK_DEADLINE_S, 26 s) and parks.
 *  7. PARK (2HR's spot): one curve onto the lane (x LANE_X), up the lane, bending into the
 *     red wall at y PARK_Y in the same drive (no stop); after PUSH_S at the wall the pose X
 *     is set to WALL_TOUCH_X for the TeleOp hand-off ("2HRFR").
 *  FAILSAFE: at HR_PARK_DEADLINE_S (26 s, this auto only) it parks from wherever it is. The timeline is tight:
 *  shot 3 will often be cut short by it (see the times on the Driver Station).
 * =====================================================================================
 */
@Autonomous(name = "RH - 3S^", group = "Pedro Pathing")   // 12/30: was "2HR Flower Return"
public class RH3S extends OpMode {

    // =================================================================================
    //  SETTINGS  (this auto only; shared ones: config/AutoConstants)
    // =================================================================================

    // ---- Start / preload spot (as 2HR) ----
    private static final double START_X = 48.0 - HALF_LENGTH;          // 39.1: back on the 48 in seam
    private static final double START_Y = HALF_WIDTH;                  // 8.2: left side on the audience wall
    private static final double HEADING_DEG = 180.0;                   // facing the red wall (whole auto)

    // ---- Garden: sweep toward the red wall (as 2HR) ----
    private static final double GARDEN_END_X = GARDEN_END_FRONT_GAP_IN + HALF_LENGTH;   // 5.9

    // ---- Shots 2 and 3 at the preload spot (RED AUDIENCE aim point, as the preload) ----
    private static final int    RED_AUDIENCE_PIPELINE = 1;  // Limelight pipeline, tags 34-37
    /** Feed time for shots 2 and 3 (12/29: 2 s; the preload keeps the shared FEED_S, 3 s). */
    private static final double SHOT_FEED_S = 2.0;

    // ---- Flower 2 (on the red wall, center 48 in from the audience wall; as 2HR Flower) ----
    private static final double FLOWER_Y = 48.0;
    /** Robot center x at the END of the slow drive-in: 6 - 3 + 4.5 + 8.9 = 16.4. */
    private static final double FLOWER_STOP_X = flowerCenterFromWall(RED_FLOWER_GAP_IN);
    /** Robot center x at the bar-down spot (12 in short): 6 + 12 + 4.5 + 8.9 = 31.4. */
    private static final double FLOWER_STRAFE_X = flowerCenterFromWall(FLOWER_STRAFE_GAP_IN);
    /** Slow drive into the flower (12/29: 0.50, this auto only; shared FLOWER_POWER is 0.30). */
    private static final double HR_FLOWER_POWER = 0.50;

    // ---- Park (2HR's spot) ----
    private static final double LANE_X = 26.0;              // robot center x on the lane (as 2HR)
    private static final double PARK_Y = 91.4;              // as 2HR
    /** Robot center x with the flower bar touching the red wall (as 2HR). */
    private static final double WALL_TOUCH_X = 12.8;
    /** The wall push (timer) starts once the robot center is within this of WALL_TOUCH_X. */
    private static final double PUSH_START_IN = 3.0;

    // ---- Failsafe (this auto only; the shared PARK_DEADLINE_S is 25 s) ----
    /** 12/29: park from wherever it is at 26 s (more time for shot 3). */
    private static final double HR_PARK_DEADLINE_S = 26.0;

    // =================================================================================

    private static final String NAME = "2HRFR";
    private final Pose start = pose(START_X, START_Y);

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private Follower follower;
    private RobotHardware hw;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private TagCamera tagCam;
    private Phase phase = Phase.READY;
    private String preloadAimText = "not aimed yet", shot2Text = "not yet", flowerText = "not yet",
            shot3Text = "not yet";
    private double firstSeenAt = -1, lastSeenAt = -1;
    private int mostTags = 0;

    private enum Phase {
        READY, SPINUP, PRELOAD_FEED, SWEEPING, GARDEN_HOLD,
        BACK_1, SHOT2_SPINUP, SHOT2_FEED,
        FLOWER_DRIVE, FLOWER_BAR, FLOWER_IN, FLOWER_HOLD, FLOWER_BACKOUT,
        BACK_2, SHOT3_SPINUP, SHOT3_FEED,
        PARKING, WALL_PUSH, FINISHED, TIMED_OUT
    }

    @Override
    public void init() {
        hw = new RobotHardware(hardwareMap);
        intake = new Intake(hw);
        shooter = new Shooter(hw);
        turret = new Turret(hw);
        intake.init();          // nothing moves in INIT; flower bar UP after PLAY
        intake.setPowers(INTAKE_POWER, INTAKE2_COLLECT_FRACTION, INTAKE2_FEED_POWER);
        shooter.init();
        turret.init();
        shooter.setSpeedPercent(SHOOTER_SPEED_PERCENT);
        tagCam = new TagCamera(hardwareMap);
        tagCam.start(RED_AUDIENCE_PIPELINE);     // camera only

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData(NAME + " pose", follower.getPose());
        hw.addTelemetry(telemetry);
        tagCam.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        phaseTimer.reset();
        shooter.setFlywheelOn(true);
        aimPreload();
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
                savePose();
                if (aimingPhase()) aimPreload();
                updateTags();
                if (autoTimer.seconds() >= HR_PARK_DEADLINE_S && !isParkingOrDone()) {
                    goParkNow();                        // FAILSAFE: last 5 s
                } else {
                    advancePhase();
                }
            }
        }
        shooter.update();
        intake.update();
        turret.update();

        telemetry.addData(NAME, "%s  (%.1f s)", phase, autoTimer.seconds());
        telemetry.addData("Pose", follower.getPose());
        telemetry.addData("Aim", preloadAimText);
        telemetry.addData("Shot 2", shot2Text);
        telemetry.addData("Flower", flowerText);
        telemetry.addData("Shot 3", shot3Text);
        telemetry.addData("Hive tags", tagSummary());
        tagCam.addTelemetry(telemetry);
        telemetry.addData("Shooter RPM", "top %.0f / bottom %.0f  (target %.0f)",
                shooter.getRpmTop(), shooter.getRpmBottom(), shooter.getTargetRpm());
        intake.addTelemetry(telemetry);
        telemetry.update();
    }

    private boolean aimingPhase() {
        return phase == Phase.SPINUP || phase == Phase.PRELOAD_FEED
                || phase == Phase.BACK_1 || phase == Phase.SHOT2_SPINUP || phase == Phase.SHOT2_FEED
                || phase == Phase.BACK_2 || phase == Phase.SHOT3_SPINUP || phase == Phase.SHOT3_FEED;
    }

    private void advancePhase() {
        switch (phase) {
            case SPINUP:                                         // step 2 (as 2HR)
                if (phaseTimer.seconds() >= INTAKE_START_S) intake.setMode(Intake.Mode.COLLECT);
                if (phaseTimer.seconds() >= GATE_OPEN_S) {
                    shooter.setGateOpen(true);
                    intake.setFeeding(true);
                    phaseTimer.reset();
                    phase = Phase.PRELOAD_FEED;
                }
                break;
            case PRELOAD_FEED:
                if (phaseTimer.seconds() >= FEED_S) {
                    shooter.setGateOpen(false);          // flywheel keeps running
                    intake.setFeeding(false);            // keep collecting for the garden
                    follower.followPath(line(follower.getPose(), pose(GARDEN_END_X, START_Y)),
                            GARDEN_POWER, true);
                    phaseTimer.reset();
                    phase = Phase.SWEEPING;              // step 3 (as 2HR)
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
                    // Step 4: straight back to the preload spot (a straight drive, no strafe).
                    follower.followPath(line(follower.getPose(), start), DRIVE_POWER, true);
                    shot2Text = String.format("driving back at %.1f s", autoTimer.seconds());
                    phase = Phase.BACK_1;
                }
                break;
            case BACK_1:
                if (!follower.isBusy()) {
                    shot2Text = String.format("at the spot at %.1f s, looking for hive tags 34-37",
                            autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.SHOT2_SPINUP;
                }
                break;
            case SHOT2_SPINUP:
                if (!tagsRecent()) {
                    // 12/30: no tag -> keep waiting (no flower without shooting); the failsafe parks.
                    shot2Text = String.format("WAITING for hive tags 34-37 (parks at %.0f s if none)",
                            HR_PARK_DEADLINE_S);
                } else if ((shooter.isAtSpeed() && !turret.isMoving()) || phaseTimer.seconds() >= READY_MAX_S) {
                    shot2Text = String.format("SHOOTING at %.1f s (tags %s)", autoTimer.seconds(), tagCam.getIds());
                    openGate();
                    phaseTimer.reset();
                    phase = Phase.SHOT2_FEED;
                }
                break;
            case SHOT2_FEED:
                if (phaseTimer.seconds() >= SHOT_FEED_S) {
                    shot2Text += String.format("  done at %.1f s", autoTimer.seconds());
                    goToFlower();
                }
                break;
            case FLOWER_DRIVE:                                   // step 5 (as 2HR Flower)
                if (!follower.isBusy()) {
                    intake.setFlowerEngaged(true);      // bar DOWN
                    flowerText = String.format("lowering the bar at %.1f s", autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.FLOWER_BAR;
                }
                break;
            case FLOWER_BAR:
                if (phaseTimer.seconds() >= FLOWER_BAR_DOWN_S) {
                    follower.followPath(line(follower.getPose(), pose(FLOWER_STOP_X, FLOWER_Y)),
                            HR_FLOWER_POWER, true);
                    flowerText = String.format("driving in at %.1f s (stop x %.1f)",
                            autoTimer.seconds(), FLOWER_STOP_X);
                    phaseTimer.reset();
                    phase = Phase.FLOWER_IN;
                }
                break;
            case FLOWER_IN:
                if (!follower.isBusy() || phaseTimer.seconds() >= FLOWER_MAX_S) {
                    if (follower.isBusy()) follower.breakFollowing();   // stopped short (base?)
                    flowerText = String.format("picking up at %.1f s", autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.FLOWER_HOLD;
                }
                break;
            case FLOWER_HOLD:
                if (phaseTimer.seconds() >= FLOWER_HOLD_S) {
                    // Back out to the bar-down spot with the bar still DOWN.
                    follower.followPath(line(follower.getPose(), pose(FLOWER_STRAFE_X, FLOWER_Y)),
                            FLOWER_BACKOUT_POWER, true);
                    flowerText = String.format("backing out at %.1f s", autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.FLOWER_BACKOUT;
                }
                break;
            case FLOWER_BACKOUT:
                if (!follower.isBusy() || phaseTimer.seconds() >= FLOWER_MAX_S) {
                    if (follower.isBusy()) follower.breakFollowing();
                    intake.setFlowerEngaged(false);     // clear of the flower: bar UP
                    flowerText = String.format("done at %.1f s", autoTimer.seconds());
                    goBackFromFlower();                 // step 6
                }
                break;
            case BACK_2:
                if (!follower.isBusy()) {
                    shot3Text = String.format("at the spot at %.1f s, looking for hive tags 34-37",
                            autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.SHOT3_SPINUP;
                }
                break;
            case SHOT3_SPINUP:
                if (!tagsRecent()) {
                    shot3Text = String.format("WAITING for hive tags 34-37 (parks at %.0f s if none)",
                            HR_PARK_DEADLINE_S);
                } else if ((shooter.isAtSpeed() && !turret.isMoving()) || phaseTimer.seconds() >= READY_MAX_S) {
                    shot3Text = String.format("SHOOTING at %.1f s (tags %s)", autoTimer.seconds(), tagCam.getIds());
                    openGate();
                    phaseTimer.reset();
                    phase = Phase.SHOT3_FEED;
                }
                break;
            case SHOT3_FEED:
                if (phaseTimer.seconds() >= SHOT_FEED_S) {
                    shot3Text += String.format("  done at %.1f s", autoTimer.seconds());
                    goParkNow();                        // step 7
                }
                break;
            case PARKING:
                // The park drive runs on into the wall; the push timer starts near the wall.
                if (follower.getPose().getX() <= WALL_TOUCH_X + PUSH_START_IN || !follower.isBusy()) {
                    phaseTimer.reset();
                    phase = Phase.WALL_PUSH;
                }
                break;
            case WALL_PUSH:
                if (phaseTimer.seconds() >= PUSH_S || !follower.isBusy()) {
                    if (follower.isBusy()) follower.breakFollowing();
                    Pose p = follower.getPose();     // flower bar on the red wall: X is known
                    follower.setPose(new Pose(WALL_TOUCH_X, p.getY(), p.getHeading()));
                    finish(Phase.FINISHED);
                }
                break;
            default:
                break;
        }
    }

    private void openGate() {
        shooter.setGateOpen(true);
        intake.setMode(Intake.Mode.COLLECT);
        intake.setFeeding(true);
    }

    // ---- Moves (always facing the red wall) -------------------------------------------

    /** Step 5: gate closed, flywheel KEEPS running, intake collects. One curve from the
     *  preload spot up to the bar-down spot (FLOWER_STRAFE_X, FLOWER_Y): first along the
     *  audience-wall side, then bending in toward the flower's x. Stays well left of the hive
     *  leg (45, 48): robot right edge at most 39.1 + 8.9 = 48.0 only near the audience wall
     *  (y below 24), 40.3 at the flower. */
    private void goToFlower() {
        shooter.setGateOpen(false);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.COLLECT);
        Pose now = follower.getPose();
        Pose spot = pose(FLOWER_STRAFE_X, FLOWER_Y);
        PathChain toFlower = follower.pathBuilder()
                .addPath(new BezierCurve(pose(now.getX(), now.getY()), pose(now.getX(), 24.0),
                        pose(FLOWER_STRAFE_X, 32.0), spot))
                .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
                .setTimeoutConstraint(850.0)
                .build();
        follower.followPath(toFlower, DRIVE_POWER, true);
        flowerText = String.format("to the flower at %.1f s", autoTimer.seconds());
        phase = Phase.FLOWER_DRIVE;
    }

    /** Step 6: the flower curve in reverse, back to the preload spot. */
    private void goBackFromFlower() {
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.COLLECT);
        Pose now = follower.getPose();
        PathChain back = follower.pathBuilder()
                .addPath(new BezierCurve(pose(now.getX(), now.getY()), pose(FLOWER_STRAFE_X, 32.0),
                        pose(START_X, 24.0), start))
                .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
                .setTimeoutConstraint(850.0)
                .build();
        follower.followPath(back, DRIVE_POWER, true);
        shot3Text = String.format("driving back at %.1f s", autoTimer.seconds());
        phase = Phase.BACK_2;
    }

    // ---- Park -----------------------------------------------------------------------

    private boolean isParkingOrDone() {
        return phase == Phase.PARKING || phase == Phase.WALL_PUSH
                || phase == Phase.FINISHED || phase == Phase.TIMED_OUT;
    }

    private void goParkNow() {
        String cut = String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
        switch (phase) {
            case SPINUP: case PRELOAD_FEED: case SWEEPING: case GARDEN_HOLD:
                shot2Text = "SKIPPED (failsafe park)";
                flowerText = "SKIPPED (failsafe park)";
                shot3Text = "SKIPPED (failsafe park)";
                break;
            case BACK_1: case SHOT2_SPINUP: case SHOT2_FEED:
                shot2Text += cut;
                flowerText = "SKIPPED (failsafe park)";
                shot3Text = "SKIPPED (failsafe park)";
                break;
            case FLOWER_DRIVE: case FLOWER_BAR: case FLOWER_IN: case FLOWER_HOLD: case FLOWER_BACKOUT:
                flowerText += cut;
                shot3Text = "SKIPPED (failsafe park)";
                break;
            case BACK_2: case SHOT3_SPINUP:
                shot3Text += cut + (firstSeenAt < 0 ? " (tags never seen)" : "");
                break;
            case SHOT3_FEED:
                if (phaseTimer.seconds() < SHOT_FEED_S) shot3Text += cut;
                break;
            default:
                break;
        }
        if (follower.isBusy()) follower.breakFollowing();
        shooter.setGateOpen(false);
        shooter.setFlywheelOn(false);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.OFF);
        intake.setFlowerEngaged(false);      // flower bar UP: it is what touches the wall
        follower.followPath(buildPark(), DRIVE_POWER, true);
        phase = Phase.PARKING;
    }

    /** From where the robot is: one curve onto the lane (x LANE_X), up the lane, then one
     *  curve bending into the red wall at y PARK_Y, straight on into the wall: one drive,
     *  no stops. From the preload spot the first curve keeps the robot's right edge left of
     *  the hive leg (45, 48). */
    private PathChain buildPark() {
        Pose now = follower.getPose();
        double x = now.getX(), y = now.getY();
        double laneStartY = Math.min(y + 32.0, PARK_Y - 12.0);
        com.pedropathing.paths.PathBuilder b = follower.pathBuilder();
        Pose wallEnd = pose(WALL_TOUCH_X - PUSH_PAST_IN, PARK_Y);       // past the wall: pushes
        if (laneStartY - y >= 12.0) {
            Pose laneStart = pose(LANE_X, laneStartY);
            Pose bendEnd = pose(LANE_X - 6.0, PARK_Y);
            b.addPath(new BezierCurve(pose(x, y), pose(x, y + 10.0), pose(LANE_X, y + 12.0), laneStart))
             .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
             .addPath(new BezierCurve(laneStart, pose(LANE_X, PARK_Y - 4.0), pose(LANE_X - 2.0, PARK_Y), bendEnd))
             .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
             .addPath(new BezierLine(bendEnd, wallEnd))
             .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG));
        } else {
            // Already high up the field (not expected in this auto): to the lane, up, into the wall.
            b.addPath(new BezierLine(pose(x, y), pose(LANE_X, PARK_Y)))
             .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
             .addPath(new BezierLine(pose(LANE_X, PARK_Y), wallEnd))
             .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG));
        }
        return b.setTimeoutConstraint(500.0).build();
    }

    private static Pose pose(double x, double y) {
        return new Pose(x, y, Math.toRadians(HEADING_DEG));
    }

    private PathChain line(Pose from, Pose to) {
        return follower.pathBuilder()
                .addPath(new BezierLine(pose(from.getX(), from.getY()), to))
                .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
                .setTimeoutConstraint(500.0)
                .build();
    }

    // ---- Aim (same math as the TeleOp) ------------------------------------------------

    private void aimPreload() {
        preloadAimText = aimAt(RobotConstants.Aim.RED_AUDIENCE_AIM_X, RobotConstants.Aim.RED_AUDIENCE_AIM_Y, PRELOAD_TRIM_DEG);
    }

    /** Points the turret at (ax, ay) from the current pose with AimMath (same math and
     *  RobotConstants numbers as the TeleOp); returns a telemetry line. */
    private String aimAt(double ax, double ay, double trimDeg) {
        Pose p = follower.getPose();
        if (p == null) return "no pose";
        double real = AimMath.realTurretAngle(p.getX(), p.getY(), Math.toDegrees(p.getHeading()), ax, ay)
                + trimDeg;                                                       // + = left
        double table = AimMath.tableAngleFor(real);
        double cmd = AimMath.clampToSafe(table);
        turret.setPosition(Turret.positionForAngle(cmd));
        return String.format("(%.1f, %.1f)  turret %.1f deg real (trim %+.1f)  tr %.3f%s",
                ax, ay, real, trimDeg, turret.getPosition(), cmd != table ? "  AT LIMIT" : "");
    }

    // ---- Tags -----------------------------------------------------------------------

    private void updateTags() {
        tagCam.setPipeline(RED_AUDIENCE_PIPELINE);
        tagCam.update();
        if (tagCam.hasTags() && phase != Phase.READY) {
            if (firstSeenAt < 0) firstSeenAt = autoTimer.seconds();
            lastSeenAt = autoTimer.seconds();
            mostTags = Math.max(mostTags, tagCam.getCount());
        }
    }

    private boolean tagsRecent() {
        return lastSeenAt >= 0 && autoTimer.seconds() - lastSeenAt <= TAG_RECENT_S;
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

    // ---- End ------------------------------------------------------------------------

    private void finish(Phase finalPhase) {
        stop();
        phase = finalPhase;
    }

    private void savePose() {
        if (follower == null) return;
        Pose p = follower.getPose();
        if (p != null) PoseStorage.save(p.getX(), p.getY(), Math.toDegrees(p.getHeading()), NAME);
    }

    @Override
    public void stop() {
        savePose();                          // final pose for the TeleOp
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
        if (turret != null) turret.stop();
        if (tagCam != null) tagCam.stop();
        if (follower != null) follower.breakFollowing();
    }
}
