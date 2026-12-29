package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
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
 *  1LR FLOWER  (red, FAR side, 2026-12-29) Driver Station: "1LR Flower"
 *  1LR + pickup from flower 1 after the preload: same start, same preload, same park.
 *  If the preload is skipped (no hive tag by LR_TAG_WAIT_DEADLINE_S), the flower is skipped
 *  too and it parks, as 1LR.
 *
 *  SHARED settings (robot size, preload timing, intake powers, drive and push powers, tag
 *  rules, failsafe) are in config/AutoConstants. Turret aim numbers and the aim points are
 *  in RobotConstants (shared with the TeleOps); aiming uses components/AimMath.
 *  THIS file keeps only what is 1LR specific (section SETTINGS below), including its own
 *  flywheel speed, preload trim and tag wait, so tuning 1LR never changes the HR autos.
 *
 *  Field: x 0 = red wall, x 144 = blue wall, y 0 = audience wall, y 144 = far wall.
 *
 *  1. START (changed 12/29 to 180 deg, as 1LR Flower): facing the RED wall, RIGHT side flush
 *     on the FAR wall, front of the drive frame touching the base of flower 1 (far wall, center
 *     48 in from the red wall). Robot center about (59.9, 135.8). The turret turns about
 *     95 deg left for the preload (about 46 in to the aim point).
 *  2. PRELOAD: flywheel on (LR_SHOOTER_SPEED_PERCENT), turret aims at the RED FAR aim point
 *     (+ LR_PRELOAD_TRIM_DEG); Limelight pipeline 0 (tags 30-33). Intake on at INTAKE_START_S.
 *     From GATE_OPEN_S on, it shoots as soon as a red far hive tag was seen in the last
 *     TAG_RECENT_S: gate open, feed FEED_S.
 *     No tag by LR_TAG_WAIT_DEADLINE_S: the preload is skipped and it parks.
 *  3. FLOWER 1 (after the preload; flywheel KEEPS running, intake collects):
 *     a. strafe toward the audience wall (facing the red wall) to y = CLEAR_Y, clear of the
 *        flower; then to (FLOWER_X, FLOWER_STRAFE_Y) = (48, 112.6) turning to face the FAR wall
 *        (90 deg; the front swings away from the hive), 12 in short of the flower base.
 *     b. flower bar DOWN, wait FLOWER_BAR_DOWN_S.
 *     c. slowly forward (FLOWER_POWER) to y = FLOWER_STOP_Y (127.6) (FLOWER_MAX_S at most).
 *     d. hold FLOWER_HOLD_S, intake running.
 *     e. back out to FLOWER_STRAFE_Y with the bar still down (FLOWER_BACKOUT_POWER), bar UP.
 *     Flower settings are shared with the other flower autos (AutoConstants).
 *  4. UNDER THE HIVE + SECOND SHOT (12/29): flywheel at LR_HIVE_SPEED_PERCENT, hood to
 *     LR_HIVE_SHOT_HOOD, intake collecting, still facing the far wall (90 deg):
 *     over to x = HIVE_PATH_X (58.5, halfway between the red hive leg x 45 and the CENTER
 *     LINE x 72; the robot never crosses x 72), then straight toward the audience under the
 *     hive to y = HIVE_SHOT_Y (30: tile row 2, moved toward row 1). Turret aims at the RED
 *     AUDIENCE aim point (+ LR_HIVE_TRIM_DEG), Limelight pipeline 1 (tags 34-37). Shoots as
 *     soon as a tag was seen in the last TAG_RECENT_S and the flywheel is at speed (or
 *     READY_MAX_S): gate open, feed FEED_S. No tag by LR_HIVE_TAG_WAIT_DEADLINE_S: skips it.
 *     The shot is close (about 23 in from the turret): raise the hood if it goes long.
 *  5. PARK (12/29: back UNDER the hive): from the hive shot spot straight back up the hive
 *     path (x 58.5, still facing the far wall) to y = PARK_Y, left above the far-side legs to
 *     x = TURN_X, then to (LANE_X, PARK_Y) turning to face the red wall.
 *     From the start area: strafe toward the audience wall (still facing the red wall) to
 *     y = CLEAR_Y, clear
 *     of the flower; then over to (LANE_X, PARK_Y); then forward into the
 *     red wall (flower bar on it) and the pose X is set to WALL_TOUCH_X for the TeleOp
 *     hand-off ("1LR"). PARK_Y = 2HR park y 91.4 + 17 in, so both red robots fit side by side.
 *  FAILSAFE: at PARK_DEADLINE_S (AutoConstants, 25 s) it parks from wherever it is.
 *  TIMING: the park takes about 6 s (two drives + up to PUSH_S of wall push). Parking at 25 s
 *  can be cut by the 30 s end before the push finishes; if that happens, lower
 *  LR_TAG_WAIT_DEADLINE_S (for example 22).
 *
 *  Not run yet. Guesses: FLOWER_HALF_WIDTH_IN (start x), LR_SHOOTER_SPEED_PERCENT (51%, tuned
 *  for 55-62 in; this shot is about 46 in, the TeleOp table uses about 50%), and
 *  LR_PRELOAD_TRIM_DEG (0).
 * =====================================================================================
 */
@Autonomous(name = "1LR Flower", group = "Pedro Pathing")
public class OneLRFlower extends OpMode {

    // =================================================================================
    //  SETTINGS  (this auto only; shared ones: config/AutoConstants)
    // =================================================================================

    // ---- Start: facing the red wall, right side on the far wall, front at flower 1's base ----
    private static final double FLOWER_X = 48.0;                 // flower 1 center, from the red wall
    /** Half the width of the flower's base along the far wall. GUESS (base about 6 in): measure. */
    private static final double FLOWER_HALF_WIDTH_IN = 3.0;
    private static final double START_X = FLOWER_X + FLOWER_HALF_WIDTH_IN + HALF_LENGTH;  // 59.9
    private static final double START_Y = 144.0 - HALF_WIDTH;                             // 135.8
    private static final double START_HEADING_DEG = 180.0;      // facing the red wall (12/29: was 270)

    // ---- Preload (1LR only; the HR autos keep theirs in AutoConstants) ----
    /** Flywheel speed for this auto. The shot is about 46 in; start at 51% and lower if long. */
    private static final int    LR_SHOOTER_SPEED_PERCENT = 51;
    /** Preload aim trim, + = left. NOT the HR preload trim (10.5, a different spot). */
    private static final double LR_PRELOAD_TRIM_DEG = 0.0;
    private static final int    RED_FAR_PIPELINE = 0;           // Limelight pipeline, tags 30-33
    /** Give up waiting for a hive tag at this time (seconds after PLAY) and park.
     *  1LR only: change it here without touching the HR failsafe. */
    private static final double LR_TAG_WAIT_DEADLINE_S = 25.0;

    // ---- Flower 1 pickup: line up at the flower, facing the far wall ----
    private static final double FLOWER_HEADING_DEG = 90.0;      // facing the far wall
    /** Robot center y at the strafe spot (12 in short): 144 - (6 + 12 + 4.5 + 8.9) = 112.6. */
    private static final double FLOWER_STRAFE_Y = 144.0 - flowerCenterFromWall(FLOWER_STRAFE_GAP_IN);
    /** Robot center y at the end of the drive-in: 144 - (6 - 3 + 4.5 + 8.9) = 127.6. */
    private static final double FLOWER_STOP_Y = 144.0 - flowerCenterFromWall(RED_FLOWER_GAP_IN);

    // ---- Under the hive to the audience side, second shot (red AUDIENCE aim point) ----
    /** Field center line: the robot must stay on the red side (x < 72) in auto. */
    private static final double CENTER_LINE_X = 72.0;
    /** Hive legs on the red side: x from the red wall, MEASURED 12/29. */
    private static final double HIVE_RED_LEG_X = 45.0;
    /** Hive legs along y: GUESSES (not measured). Used to route the park: it goes back up
     *  under the hive until the robot is clear above HIVE_FAR_LEG_Y. */
    private static final double HIVE_NEAR_LEG_Y = 48.0, HIVE_FAR_LEG_Y = 96.0;
    /** Path under the hive: halfway between the red leg and the center line = 58.5. Robot
     *  x 50.3 - 66.7: 5.3 in from the leg and 5.3 in from the center line. */
    private static final double HIVE_PATH_X = (HIVE_RED_LEG_X + CENTER_LINE_X) / 2.0;
    /** Second shot spot: tile row 2 (y 24-48), moved toward row 1. Robot y 21.1 - 38.9. */
    private static final double HIVE_SHOT_Y = 30.0;
    private static final int    RED_AUDIENCE_PIPELINE = 1;     // Limelight pipeline, tags 34-37
    /** Second shot aim trim, + = left. */
    private static final double LR_HIVE_TRIM_DEG = 0.0;
    /** Flywheel speed for the second shot (about 23 in from the turret). */
    private static final int    LR_HIVE_SPEED_PERCENT = 51;
    /** Hood for the second shot: 0.52 = all the way DOWN (as every shot so far), 0.00 = all the
     *  way UP (smaller = higher). 12/27 logs: 0.28 - 0.42 went in at 52 - 56 in. To raise it,
     *  try about 0.40, then 0.30. The hood goes back down for the park. */
    private static final double LR_HIVE_SHOT_HOOD = 0.52;
    /** Park: the robot only starts turning to face the red wall left of this x, so a corner
     *  can't swing into the red hive leg: 45 - 12.1 (robot center to corner) - 1 = 31.9. */
    private static final double TURN_X = HIVE_RED_LEG_X - Math.hypot(HALF_LENGTH, HALF_WIDTH) - 1.0;
    /** Give up waiting for a hive tag at the second spot at this time and park (this auto only). */
    private static final double LR_HIVE_TAG_WAIT_DEADLINE_S = 25.0;

    // ---- Park: red loading zone, 17 in toward the far wall from the 2HR park ----
    /** First leg: straight toward the audience wall to this y, so the robot is clear of the
     *  flower before it moves sideways or turns (robot edge at most 120 + 12.1 = 132.1, flower
     *  base from 138). */
    private static final double CLEAR_Y = 120.0;
    private static final double LANE_X = 26.0;      // where the turn ends, as the red lane
    private static final double PARK_Y = 91.4 + 17.0;   // 108.4: 2HR park y + 17 in
    private static final double PARK_HEADING_DEG = 180.0;   // facing the red wall
    /** Robot center x with the flower bar touching the red wall (as the HR autos). */
    private static final double WALL_TOUCH_X = 12.8;

    // =================================================================================

    private static final String NAME = "1LRF";
    private final Pose start = new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private Follower follower;
    private RobotHardware hw;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private TagCamera tagCam;
    private Phase phase = Phase.READY;
    private String preloadAimText = "not aimed yet", shotText = "not yet", flowerText = "not yet";
    private String hiveShotText = "not yet", hiveAimText = "not yet";
    private int tagPipeline = RED_FAR_PIPELINE;     // far (0) for the preload, audience (1) after
    private double firstSeenAt = -1, lastSeenAt = -1;
    private int mostTags = 0;

    private enum Phase {
        READY, SPINUP, PRELOAD_FEED, TO_FLOWER, FLOWER_BAR, FLOWER_IN, FLOWER_HOLD, FLOWER_BACKOUT,
        TO_HIVE_SHOT, HIVE_SPINUP, HIVE_FEED,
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
        shooter.setSpeedPercent(LR_SHOOTER_SPEED_PERCENT);
        tagCam = new TagCamera(hardwareMap);
        tagCam.start(RED_FAR_PIPELINE);     // camera only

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
                if (phase == Phase.SPINUP || phase == Phase.PRELOAD_FEED) aimPreload();
                updateTags();
                if (autoTimer.seconds() >= PARK_DEADLINE_S && !isParkingOrDone()) {
                    goParkNow();                        // FAILSAFE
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
        telemetry.addData("Preload", shotText);
        telemetry.addData("Preload aim", preloadAimText);
        telemetry.addData("Flower", flowerText);
        telemetry.addData("Hive shot", hiveShotText);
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
                if (phaseTimer.seconds() >= INTAKE_START_S) intake.setMode(Intake.Mode.COLLECT);
                if (autoTimer.seconds() >= LR_TAG_WAIT_DEADLINE_S) {
                    goParkNow();                        // no tag in time: skip the preload
                } else if (phaseTimer.seconds() < GATE_OPEN_S) {
                    shotText = "spinning up";
                } else if (!tagsRecent()) {
                    shotText = String.format("WAITING for hive tags 30-33 (parks at %.0f s if none)",
                            LR_TAG_WAIT_DEADLINE_S);
                } else {
                    shotText = String.format("SHOOTING at %.1f s (tags %s)", autoTimer.seconds(), tagCam.getIds());
                    shooter.setGateOpen(true);
                    intake.setMode(Intake.Mode.COLLECT);
                    intake.setFeeding(true);
                    phaseTimer.reset();
                    phase = Phase.PRELOAD_FEED;
                }
                break;
            case PRELOAD_FEED:
                if (phaseTimer.seconds() >= FEED_S) {
                    shotText += String.format("  done at %.1f s", autoTimer.seconds());
                    goToFlower();                        // shot done: flower 1
                }
                break;
            case TO_FLOWER:
                if (!follower.isBusy()) {
                    intake.setFlowerEngaged(true);      // bar DOWN
                    flowerText = String.format("lowering the bar at %.1f s", autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.FLOWER_BAR;
                }
                break;
            case FLOWER_BAR:
                if (phaseTimer.seconds() >= FLOWER_BAR_DOWN_S) {
                    follower.followPath(line(follower.getPose(), flowerPose(FLOWER_STOP_Y)), FLOWER_POWER, true);
                    flowerText = String.format("driving in at %.1f s (stop y %.1f)", autoTimer.seconds(), FLOWER_STOP_Y);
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
                    // Back out to the strafe spot with the bar still DOWN.
                    follower.followPath(line(follower.getPose(), flowerPose(FLOWER_STRAFE_Y)),
                            FLOWER_BACKOUT_POWER, true);
                    flowerText = String.format("backing out at %.1f s", autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.FLOWER_BACKOUT;
                }
                break;
            case FLOWER_BACKOUT:
                if (!follower.isBusy() || phaseTimer.seconds() >= FLOWER_MAX_S) {
                    if (follower.isBusy()) follower.breakFollowing();
                    intake.setFlowerEngaged(false);                 // clear of the flower: bar UP
                    flowerText = String.format("done at %.1f s", autoTimer.seconds());
                    goToHiveShot();                              // step 4
                }
                break;
            case TO_HIVE_SHOT:
                aimHive();
                if (!follower.isBusy()) {
                    hiveShotText = String.format("at the spot at %.1f s, looking for hive tags 34-37",
                            autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.HIVE_SPINUP;
                }
                break;
            case HIVE_SPINUP:
                aimHive();
                if (autoTimer.seconds() >= LR_HIVE_TAG_WAIT_DEADLINE_S) {
                    hiveShotText = String.format("SKIPPED: no hive tag by %.0f s", LR_HIVE_TAG_WAIT_DEADLINE_S);
                    goParkNow();
                } else if (!tagsRecent()) {
                    hiveShotText = String.format("WAITING for hive tags 34-37 (parks at %.0f s if none)",
                            LR_HIVE_TAG_WAIT_DEADLINE_S);
                } else if ((shooter.isAtSpeed() && !turret.isMoving()) || phaseTimer.seconds() >= READY_MAX_S) {
                    hiveShotText = String.format("SHOOTING at %.1f s (tags %s)", autoTimer.seconds(), tagCam.getIds());
                    shooter.setGateOpen(true);
                    intake.setMode(Intake.Mode.COLLECT);
                    intake.setFeeding(true);
                    phaseTimer.reset();
                    phase = Phase.HIVE_FEED;
                }
                break;
            case HIVE_FEED:
                aimHive();
                if (phaseTimer.seconds() >= FEED_S) {
                    hiveShotText += String.format("  done at %.1f s", autoTimer.seconds());
                    goParkNow();
                }
                break;
            case PARKING:
                if (!follower.isBusy()) {
                    Pose now = follower.getPose();
                    follower.followPath(line(now, new Pose(WALL_TOUCH_X - PUSH_PAST_IN, now.getY(),
                            Math.toRadians(PARK_HEADING_DEG))), PUSH_POWER, true);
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

    // ---- Park -----------------------------------------------------------------------

    private boolean isParkingOrDone() {
        return phase == Phase.PARKING || phase == Phase.WALL_PUSH
                || phase == Phase.FINISHED || phase == Phase.TIMED_OUT;
    }

    /** Preload done, skipped or cut by the failsafe: everything off, then the park drive. */
    private void goParkNow() {
        if (phase == Phase.PRELOAD_FEED && phaseTimer.seconds() < FEED_S) {
            shotText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
        } else if (phase == Phase.TO_FLOWER || phase == Phase.FLOWER_BAR || phase == Phase.FLOWER_IN
                || phase == Phase.FLOWER_HOLD || phase == Phase.FLOWER_BACKOUT) {
            flowerText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
            hiveShotText = "SKIPPED (failsafe park)";
        } else if (phase == Phase.TO_HIVE_SHOT || phase == Phase.HIVE_SPINUP) {
            hiveShotText = String.format("SKIPPED: failsafe park at %.1f s", autoTimer.seconds());
        } else if (phase == Phase.HIVE_FEED && phaseTimer.seconds() < FEED_S) {
            hiveShotText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
        } else if (phase == Phase.SPINUP) {
            hiveShotText = "SKIPPED (no preload shot)";
            flowerText = "SKIPPED (no preload shot)";
            shotText = String.format("SKIPPED: no hive tag, parked at %.1f s%s", autoTimer.seconds(),
                    firstSeenAt < 0 ? " (tags never seen)" : "");
        }
        if (follower.isBusy()) follower.breakFollowing();
        shooter.setGateOpen(false);
        shooter.setFlywheelOn(false);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.OFF);
        intake.setFlowerEngaged(false);      // flower bar UP: it is what touches the wall
        shooter.resetHood();                 // hood back down
        follower.followPath(buildPark(), DRIVE_POWER, true);
        phase = Phase.PARKING;
    }

    /** After the preload: gate closed, flywheel KEEPS running, intake collects. Strafe to
     *  CLEAR_Y (clear of the flower), then to (FLOWER_X, FLOWER_STRAFE_Y) turning to face the
     *  far wall (180 -> 90 deg: the front swings away from the hive). */
    private void goToFlower() {
        shooter.setGateOpen(false);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.COLLECT);
        Pose now = follower.getPose();
        double h = now.getHeading();
        Pose from = new Pose(now.getX(), now.getY(), h);
        Pose clear = new Pose(now.getX(), Math.min(now.getY(), CLEAR_Y), h);
        PathChain toFlower = follower.pathBuilder()
                .addPath(new BezierLine(from, clear))
                .setConstantHeadingInterpolation(h)
                .addPath(new BezierLine(clear, flowerPose(FLOWER_STRAFE_Y)))
                .setLinearHeadingInterpolation(h, Math.toRadians(FLOWER_HEADING_DEG))
                .setTimeoutConstraint(850.0)
                .build();
        follower.followPath(toFlower, DRIVE_POWER, true);
        flowerText = String.format("to the flower at %.1f s", autoTimer.seconds());
        phase = Phase.TO_FLOWER;
    }

    /** Step 4: flywheel to the second-shot speed, hood, Limelight to the audience pipeline;
     *  over to HIVE_PATH_X, then straight under the hive to HIVE_SHOT_Y, facing the far wall.
     *  Stays on the red side of the center line (robot right edge 66.7 < 72). */
    private void goToHiveShot() {
        shooter.setGateOpen(false);
        shooter.setSpeedPercent(LR_HIVE_SPEED_PERCENT);
        shooter.setHood(LR_HIVE_SHOT_HOOD);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.COLLECT);
        tagPipeline = RED_AUDIENCE_PIPELINE;
        Pose now = follower.getPose();
        double h = Math.toRadians(FLOWER_HEADING_DEG);
        Pose from = new Pose(now.getX(), now.getY(), h);
        Pose over = new Pose(HIVE_PATH_X, now.getY(), h);
        Pose spot = new Pose(HIVE_PATH_X, HIVE_SHOT_Y, h);
        PathChain path = follower.pathBuilder()
                .addPath(new BezierLine(from, over))
                .setConstantHeadingInterpolation(h)
                .addPath(new BezierLine(over, spot))
                .setConstantHeadingInterpolation(h)
                .setTimeoutConstraint(850.0)
                .build();
        follower.followPath(path, DRIVE_POWER, true);
        hiveShotText = String.format("driving under the hive at %.1f s", autoTimer.seconds());
        phase = Phase.TO_HIVE_SHOT;
    }

    /** In front of flower 1, facing the far wall, at robot center y. */
    private static Pose flowerPose(double y) {
        return new Pose(FLOWER_X, y, Math.toRadians(FLOWER_HEADING_DEG));
    }

    /** Park path from where the robot is, ending at (LANE_X, PARK_Y) facing the red wall:
     *   - near the far wall (y > CLEAR_Y): straight toward the audience wall to CLEAR_Y first;
     *   - in the hive's column and not above its far-side legs (e.g. the hive shot spot):
     *     straight back UNDER the hive (same x, same heading) up to y = PARK_Y;
     *   - left at that y to TURN_X (above the far-side legs, no turning yet);
     *   - to (LANE_X, PARK_Y), turning to 180 deg on this last short leg.
     *  Never crosses the center line (it only moves left of the robot's x). */
    private PathChain buildPark() {
        Pose now = follower.getPose();
        double h = now.getHeading();
        double x = now.getX(), y = now.getY();
        double reach = Math.max(HALF_LENGTH, HALF_WIDTH) + 2.0;   // robot half size + margin
        java.util.List<Pose> pts = new java.util.ArrayList<>();
        pts.add(new Pose(x, y, h));
        if (y > CLEAR_Y + 1.0) {
            y = CLEAR_Y;
            pts.add(new Pose(x, y, h));
        }
        if (x + reach > HIVE_RED_LEG_X && y - reach < HIVE_FAR_LEG_Y) {   // under / below the hive
            y = Math.max(PARK_Y, HIVE_FAR_LEG_Y + reach);
            pts.add(new Pose(x, y, h));                                    // back up under the hive
        }
        if (x > TURN_X + 1.0) {
            pts.add(new Pose(TURN_X, y, h));                               // left, above the legs
        }
        pts.add(new Pose(LANE_X, PARK_Y, Math.toRadians(PARK_HEADING_DEG)));
        com.pedropathing.paths.PathBuilder b = follower.pathBuilder();
        for (int i = 1; i < pts.size(); i++) {
            b.addPath(new BezierLine(pts.get(i - 1), pts.get(i)));
            if (i == pts.size() - 1) b.setLinearHeadingInterpolation(h, Math.toRadians(PARK_HEADING_DEG));
            else b.setConstantHeadingInterpolation(h);
        }
        return b.setTimeoutConstraint(850.0).build();
    }

    private PathChain line(Pose from, Pose to) {
        return follower.pathBuilder()
                .addPath(new BezierLine(new Pose(from.getX(), from.getY(), to.getHeading()), to))
                .setConstantHeadingInterpolation(to.getHeading())
                .setTimeoutConstraint(500.0)
                .build();
    }

    // ---- Aim (AimMath: same math and RobotConstants numbers as the TeleOp) -------------

    private void aimPreload() {
        preloadAimText = aimAt(RobotConstants.Aim.RED_FAR_AIM_X, RobotConstants.Aim.RED_FAR_AIM_Y,
                LR_PRELOAD_TRIM_DEG);
    }

    private void aimHive() {
        hiveAimText = aimAt(RobotConstants.Aim.RED_AUDIENCE_AIM_X, RobotConstants.Aim.RED_AUDIENCE_AIM_Y,
                LR_HIVE_TRIM_DEG);
    }

    /** Points the turret at (ax, ay) from the current pose; returns a telemetry line. */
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
        tagCam.setPipeline(tagPipeline);     // far (0) for the preload, audience (1) for the hive shot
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
        savePose();                          // final pose for the red TeleOp
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
        if (turret != null) turret.stop();
        if (tagCam != null) tagCam.stop();
        if (follower != null) follower.breakFollowing();
    }
}
