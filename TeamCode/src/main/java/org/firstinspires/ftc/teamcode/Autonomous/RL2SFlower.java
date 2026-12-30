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
 *  1LR FLOWER RETURN  (red, FAR side, 2026-12-29) Driver Station: "RL - 2S + Flower" (was "1LR Flower Return")
 *  Copy of 1LR Flower, but NOT under the hive: preload, flower 1 pickup, then back to the
 *  SAME start / preload spot and a second shot from there (same aim, speed and trim as the
 *  preload). Then the 1LR park.
 *
 *  SHARED settings are in config/AutoConstants; turret aim numbers and the aim points in
 *  RobotConstants; aiming uses components/AimMath. This file keeps only what is its own
 *  (SETTINGS below), so tuning it never changes 1LR, 1LR Flower or the HR autos.
 *
 *  Field: x 0 = red wall, x 144 = blue wall, y 0 = audience wall, y 144 = far wall.
 *
 *  1. START (as 1LR / 1LR Flower): facing the RED wall, RIGHT side flush on the FAR wall,
 *     BACK of the robot on the center line. Robot center (63.1, 135.8), heading 180.
 *  2. PRELOAD: flywheel on (LR_SHOOTER_SPEED_PERCENT), turret aims at the RED FAR aim point
 *     (+ LR_PRELOAD_TRIM_DEG); Limelight pipeline 0 (tags 30-33). From LR_GATE_OPEN_S on, it
 *     shoots as soon as a red far hive tag was seen in the last TAG_RECENT_S: gate open, feed
 *     FEED_S. No tag by LR_TAG_WAIT_DEADLINE_S: preload, flower and second shot are skipped.
 *  3. FLOWER 1 (flywheel KEEPS running, intake collects), as 1LR Flower:
 *     a. curve to (FLOWER_X, FLOWER_STRAFE_Y) = (45, 112.6), turning to face the FAR wall.
 *     b. bar DOWN, c. slowly in to y FLOWER_STOP_Y, c2. (12/29) back 0.5 in, still in the
 *     flower (FLOWER_POWER, 1 s at most), d. hold FLOWER_HOLD_S,
 *     e. back out to FLOWER_STRAFE_Y with the bar down, bar UP.
 *  4. BACK TO THE START SPOT + SECOND SHOT: the flower curve in reverse (turning back to face
 *     the red wall on its first part, so no corner crosses the center line or touches the
 *     flower), to the start pose. Same shot as the preload: red FAR aim point, pipeline 0,
 *     LR_SHOOTER_SPEED_PERCENT, its own trim LR_SECOND_TRIM_DEG. Shoots when a tag was seen in the last
 *     TAG_RECENT_S and the flywheel is at speed (or READY_MAX_S): gate open, feed FEED_S.
 *     No tag by LR_SECOND_TAG_WAIT_DEADLINE_S: skips it.
 *  5. PARK (12/29: same as 1LR): from the start spot one smooth curve off the far wall,
 *     bending left to (LANE_X, PARK_Y) facing the red wall, then on into the red wall in the
 *     same drive (no stop); after PUSH_S at the wall the pose x is set to WALL_TOUCH_X.
 *     From anywhere else (failsafe at the flower): to y CLEAR_Y, left to TURN_X, to the lane,
 *     then on into the wall.
 *  FAILSAFE: at PARK_DEADLINE_S (AutoConstants, 25 s) it parks from wherever it is.
 * =====================================================================================
 */
@Autonomous(name = "RL - 2S + Flower", group = "Pedro Pathing")   // 12/30: was "1LR Flower Return"
public class RL2SFlower extends OpMode {

    // =================================================================================
    //  SETTINGS  (this auto only; shared ones: config/AutoConstants)
    // =================================================================================

    // ---- Start: facing the red wall, right side on the far wall, back on the center line ----
    private static final double FLOWER_X = 45.0;                 // robot line at the flower: 3 in left of flower 1 center (48) (12/29: back to 45, away from the center line)
    /** Back of the robot on the 72 in seam (center line), measured 12/29: 72 - 8.9 = 63.1.
     *  (Was 59.9 from a guess of the flower base width.) */
    private static final double START_X = 72.0 - HALF_LENGTH;                             // 63.1
    private static final double START_Y = 144.0 - HALF_WIDTH;                             // 135.8
    private static final double START_HEADING_DEG = 180.0;      // facing the red wall (12/29: was 270)

    // ---- Preload (1LR only; the HR autos keep theirs in AutoConstants) ----
    /** Flywheel speed for this auto. The shot is about 46 in; start at 51% and lower if long. */
    private static final int    LR_SHOOTER_SPEED_PERCENT = 48;   // 12/29: 50 -> 45 -> 48
    /** Preload aim trim, + = left. NOT the HR preload trim (10.5, a different spot). */
    private static final double LR_PRELOAD_TRIM_DEG = -12.0;   // 12/30: -18 -> -12 (as 1LR Flower Hive; -18 went right of the hive)
    /** Earliest preload shot, seconds after PLAY (this auto only; the shared GATE_OPEN_S is 3). */
    private static final double LR_GATE_OPEN_S = 6.0;           // 12/29: 3 -> 5 -> 6
    private static final int    RED_FAR_PIPELINE = 0;           // Limelight pipeline, tags 30-33
    /** Give up waiting for a hive tag at this time (seconds after PLAY) and park.
     *  1LR only: change it here without touching the HR failsafe. */
    private static final double LR_TAG_WAIT_DEADLINE_S = 25.0;

    // ---- Flower 1 pickup: line up at the flower, facing the far wall ----
    /** The curve to the flower: no turning before this point (12.1 in robot corner reach:
     *  56 + 12.1 = 68.1 < 72 center line; 120 + 12.1 = 132.1 < 138 flower base). */
    private static final double TURN_START_X = 56.0, TURN_START_Y = 120.0;
    private static final double FLOWER_HEADING_DEG = 90.0;      // facing the far wall
    /** Robot center y at the strafe spot (12 in short): 144 - (6 + 12 + 4.5 + 8.9) = 112.6. */
    private static final double FLOWER_STRAFE_Y = 144.0 - flowerCenterFromWall(FLOWER_STRAFE_GAP_IN);
    /** Robot center y at the end of the drive-in: 144 - (6 - 3 + 4.5 + 8.9) = 127.6. */
    private static final double FLOWER_STOP_Y = 144.0 - flowerCenterFromWall(RED_FLOWER_GAP_IN - 2.0);  // 2 in further in than 2HR Flower (12/29): 129.6

    // ---- Second shot: back at the start / preload spot, same aim as the preload ----
    /** Give up waiting for a hive tag at the second shot at this time (this auto only). */
    private static final double LR_SECOND_TAG_WAIT_DEADLINE_S = 25.0;
    /** Second shot aim trim, + = left (12/29: own trim, 2 deg left of the preload's -18). */
    private static final double LR_SECOND_TRIM_DEG = -16.0;
    /** Second shot hood: 0.52 = all the way DOWN, 0.00 = all the way UP (smaller = higher).
     *  12/29: 1/3 of the way up: 0.52 - 0.52 / 3 = 0.35. Back down for the park. */
    private static final double LR_SHOT_HOOD = 0.26;  // 12/29: 50% up: 0.52 - 0.50 * 0.52 = 0.26 (tried 3/4 up 0.13, 60% up 0.21)
    /** Preload hood (12/29: 0.35 -> 0.25, own setting; the second shot keeps LR_SHOT_HOOD). */
    private static final double LR_PRELOAD_HOOD = 0.26;  // 12/29: 50% up: 0.52 - 0.50 * 0.52 = 0.26 (tried 3/4 up 0.13, 60% up 0.21)

    // ---- Hive legs (only to route the park around them) ----
    /** Hive legs on the red side: x from the red wall, MEASURED 12/29. */
    private static final double HIVE_RED_LEG_X = 45.0;
    /** Far-side hive legs y: GUESS (not measured). */
    private static final double HIVE_FAR_LEG_Y = 96.0;
    /** Park: the robot only starts turning to face the red wall left of this x, so a corner
     *  can't swing into the red hive leg: 45 - 12.1 (robot center to corner) - 1 = 31.9. */
    private static final double TURN_X = HIVE_RED_LEG_X - Math.hypot(HALF_LENGTH, HALF_WIDTH) - 1.0;

    // ---- Park: red loading zone, 17 in toward the far wall from the 2HR park ----
    /** First leg: straight toward the audience wall to this y, so the robot is clear of the
     *  flower before it moves sideways or turns (robot edge at most 120 + 12.1 = 132.1, flower
     *  base from 138). */
    private static final double CLEAR_Y = 120.0;
    private static final double LANE_X = 26.0;      // where the turn ends, as the red lane
    private static final double PARK_Y = 91.4 + 30.0;   // 121.4: 2HR park y + 30 in (12/29: +17 -> +20 -> +25 -> +30, further right)
    private static final double PARK_HEADING_DEG = 180.0;   // facing the red wall
    /** Robot center x with the flower bar touching the red wall (as the HR autos). */
    private static final double WALL_TOUCH_X = 12.8;
    /** 1LR park curve from the start spot (as 1LR): first pull toward the audience wall to
     *  this y, then bend in toward the red wall through this x. */
    private static final double CURVE_DOWN_Y = 112.0;
    private static final double CURVE_IN_X = 50.0;
    /** The wall-push timer starts when the robot is this close to WALL_TOUCH_X (as 1LR). */
    private static final double PUSH_START_IN = 3.0;

    // =================================================================================

    private static final String NAME = "1LRFR";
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
    private String secondShotText = "not yet", secondAimText = "not yet";
    private final int tagPipeline = RED_FAR_PIPELINE;   // far (0) for both shots
    private double firstSeenAt = -1, lastSeenAt = -1;
    private int mostTags = 0;

    private enum Phase {
        READY, SPINUP, PRELOAD_FEED, TO_FLOWER, FLOWER_BAR, FLOWER_IN, FLOWER_NUDGE, FLOWER_HOLD, FLOWER_BACKOUT,
        TO_SECOND_SHOT, SECOND_SPINUP, SECOND_FEED,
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
        shooter.setHood(LR_PRELOAD_HOOD);    // 12/29: preload hood 0.25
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
                if (phase == Phase.TO_SECOND_SHOT || phase == Phase.SECOND_SPINUP
                        || phase == Phase.SECOND_FEED) aimSecond();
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
        telemetry.addData("Second shot", secondShotText);
        telemetry.addData("Second aim", secondAimText);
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
                } else if (phaseTimer.seconds() < LR_GATE_OPEN_S) {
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
                    double startDeg = Math.toDegrees(follower.getPose().getHeading());
                    follower.followPath(line(follower.getPose(), flowerPose(FLOWER_STOP_Y)), FLOWER_POWER, true);
                    flowerText = String.format("driving in at %.1f s (stop y %.1f), heading %.1f deg at the spot",
                            autoTimer.seconds(), FLOWER_STOP_Y, startDeg);
                    phaseTimer.reset();
                    phase = Phase.FLOWER_IN;
                }
                break;
            case FLOWER_IN:
                if (!follower.isBusy() || phaseTimer.seconds() >= FLOWER_MAX_S) {
                    if (follower.isBusy()) follower.breakFollowing();   // stopped short (base?)
                    flowerText = String.format("%s -> in the flower at %.1f s, heading %.1f deg",
                            flowerText, autoTimer.seconds(), Math.toDegrees(follower.getPose().getHeading()));
                    // 12/29: then back 0.5 in (was 1 in), still in the flower (bar down, intake running).
                    Pose now = follower.getPose();
                    follower.followPath(line(now, flowerPose(now.getY() - 0.5)), FLOWER_POWER, true);
                    phaseTimer.reset();
                    phase = Phase.FLOWER_NUDGE;
                }
                break;
            case FLOWER_NUDGE:
                if (!follower.isBusy() || phaseTimer.seconds() >= 1.0) {
                    if (follower.isBusy()) follower.breakFollowing();
                    flowerText = String.format("%s -> back 0.5 in, picking up at %.1f s", flowerText, autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.FLOWER_HOLD;
                }
                break;
            case FLOWER_HOLD:
                if (phaseTimer.seconds() >= FLOWER_HOLD_S) {
                    // Back out to the strafe spot with the bar still DOWN.
                    follower.followPath(line(follower.getPose(), flowerPose(FLOWER_STRAFE_Y)),
                            FLOWER_BACKOUT_POWER, true);
                    flowerText = String.format("%s -> backing out at %.1f s", flowerText, autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.FLOWER_BACKOUT;
                }
                break;
            case FLOWER_BACKOUT:
                if (!follower.isBusy() || phaseTimer.seconds() >= FLOWER_MAX_S) {
                    if (follower.isBusy()) follower.breakFollowing();
                    intake.setFlowerEngaged(false);                 // clear of the flower: bar UP
                    flowerText = String.format("%s -> done at %.1f s", flowerText, autoTimer.seconds());
                    goToSecondShot();                            // step 4
                }
                break;
            case TO_SECOND_SHOT:
                if (!follower.isBusy()) {
                    secondShotText = String.format("back at the spot at %.1f s, looking for hive tags 30-33",
                            autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.SECOND_SPINUP;
                }
                break;
            case SECOND_SPINUP:
                if (autoTimer.seconds() >= LR_SECOND_TAG_WAIT_DEADLINE_S) {
                    secondShotText = String.format("SKIPPED: no hive tag by %.0f s", LR_SECOND_TAG_WAIT_DEADLINE_S);
                    goParkNow();
                } else if (!tagsRecent()) {
                    secondShotText = String.format("WAITING for hive tags 30-33 (parks at %.0f s if none)",
                            LR_SECOND_TAG_WAIT_DEADLINE_S);
                } else if ((shooter.isAtSpeed() && !turret.isMoving()) || phaseTimer.seconds() >= READY_MAX_S) {
                    secondShotText = String.format("SHOOTING at %.1f s (tags %s)", autoTimer.seconds(), tagCam.getIds());
                    shooter.setGateOpen(true);
                    intake.setMode(Intake.Mode.COLLECT);
                    intake.setFeeding(true);
                    phaseTimer.reset();
                    phase = Phase.SECOND_FEED;
                }
                break;
            case SECOND_FEED:
                if (phaseTimer.seconds() >= FEED_S) {
                    secondShotText += String.format("  done at %.1f s", autoTimer.seconds());
                    goParkNow();
                }
                break;
            case PARKING:
                // The park drive runs on into the wall; the push timer starts near the wall (as 1LR).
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
                || phase == Phase.FLOWER_NUDGE || phase == Phase.FLOWER_HOLD || phase == Phase.FLOWER_BACKOUT) {
            flowerText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
            secondShotText = "SKIPPED (failsafe park)";
        } else if (phase == Phase.TO_SECOND_SHOT || phase == Phase.SECOND_SPINUP) {
            secondShotText = String.format("SKIPPED: failsafe park at %.1f s", autoTimer.seconds());
        } else if (phase == Phase.SECOND_FEED && phaseTimer.seconds() < FEED_S) {
            secondShotText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
        } else if (phase == Phase.SPINUP) {
            secondShotText = "SKIPPED (no preload shot)";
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
        double x = now.getX(), y = now.getY();
        Pose from = new Pose(x, y, h);
        Pose turnStart = new Pose(TURN_START_X, TURN_START_Y, h);
        Pose spot = flowerPose(FLOWER_STRAFE_Y);
        // Part 1: curve off the far wall and toward the flower side, no turning yet.
        // Part 2: curve on to the pickup spot, turning to face the far wall. The two parts
        // meet in the same direction, so the robot does not stop between them.
        PathChain toFlower = follower.pathBuilder()
                .addPath(new BezierCurve(from, new Pose(x, (y + TURN_START_Y) / 2.0 - 0.5, h),
                        new Pose(TURN_START_X + 3.0, TURN_START_Y + 1.0, h), turnStart))
                .setConstantHeadingInterpolation(h)
                .addPath(new BezierCurve(turnStart, new Pose(TURN_START_X - 6.0, TURN_START_Y - 2.0, h),
                        new Pose(FLOWER_X, FLOWER_STRAFE_Y + 5.4, h), spot))
                .setLinearHeadingInterpolation(h, Math.toRadians(FLOWER_HEADING_DEG))
                .setTimeoutConstraint(850.0)
                .build();
        follower.followPath(toFlower, DRIVE_POWER, true);
        flowerText = String.format("to the flower at %.1f s", autoTimer.seconds());
        phase = Phase.TO_FLOWER;
    }

    /** Step 4: back to the start / preload spot for the second shot (same aim as the
     *  preload). The flower curve in reverse: first part turns back to face the red wall
     *  while curving to (TURN_START_X, TURN_START_Y); second part, already facing the red
     *  wall, curves back to the start pose. The two parts meet in the same direction (no stop). */
    private void goToSecondShot() {
        shooter.setGateOpen(false);
        shooter.setSpeedPercent(LR_SHOOTER_SPEED_PERCENT);
        shooter.setHood(LR_SHOT_HOOD);       // 12/29: second shot hood 0.35 (1/3 up)
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.COLLECT);
        Pose now = follower.getPose();
        double h = Math.toRadians(FLOWER_HEADING_DEG);
        double hs = Math.toRadians(START_HEADING_DEG);
        double x = now.getX(), y = now.getY();
        Pose from = new Pose(x, y, h);
        Pose turnEnd = new Pose(TURN_START_X, TURN_START_Y, hs);
        PathChain back = follower.pathBuilder()
                .addPath(new BezierCurve(from, new Pose(x, y + 5.4, h),
                        new Pose(TURN_START_X - 6.0, TURN_START_Y - 2.0, h), turnEnd))
                .setLinearHeadingInterpolation(h, hs)
                .addPath(new BezierCurve(turnEnd, new Pose(TURN_START_X + 3.0, TURN_START_Y + 1.0, hs),
                        new Pose(START_X, (START_Y + TURN_START_Y) / 2.0 - 0.5, hs), start))
                .setConstantHeadingInterpolation(hs)
                .setTimeoutConstraint(850.0)
                .build();
        follower.followPath(back, DRIVE_POWER, true);
        secondShotText = String.format("driving back to the start spot at %.1f s", autoTimer.seconds());
        phase = Phase.TO_SECOND_SHOT;
    }

    /** In front of flower 1, facing the far wall, at robot center y. */
    private static Pose flowerPose(double y) {
        return new Pose(FLOWER_X, y, Math.toRadians(FLOWER_HEADING_DEG));
    }

    /** Park path from where the robot is, ending in the red wall at y PARK_Y, facing it:
     *   - at the start / second-shot spot (near the far wall, facing the red wall): the 1LR
     *     curve to (LANE_X, PARK_Y);
     *   otherwise (failsafe):
     *   - near the far wall (y > CLEAR_Y): straight toward the audience wall to CLEAR_Y first;
     *   - in the hive's column and not above its far-side legs: straight back up (same x,
     *     same heading) to y = PARK_Y;
     *   - left at that y to TURN_X (above the far-side legs, no turning yet);
     *   - to (LANE_X, PARK_Y), turning to 180 deg on this last short leg;
     *  then straight on into the red wall in the same drive.
     *  Never crosses the center line (it only moves left of the robot's x). */
    private PathChain buildPark() {
        Pose now = follower.getPose();
        double h = now.getHeading();
        double park = Math.toRadians(PARK_HEADING_DEG);
        double x = now.getX(), y = now.getY();
        Pose lane = new Pose(LANE_X, PARK_Y, park);
        Pose wall = new Pose(WALL_TOUCH_X - PUSH_PAST_IN, PARK_Y, park);   // past the wall: pushes
        com.pedropathing.paths.PathBuilder b = follower.pathBuilder();
        boolean facingRed = Math.abs(Math.toDegrees(h) - PARK_HEADING_DEG) < 30.0
                || Math.abs(Math.toDegrees(h) + PARK_HEADING_DEG) < 30.0;
        if (y > CLEAR_Y + 1.0 && x > CURVE_IN_X && facingRed) {
            // At the start / second-shot spot: the 1LR park, one curve off the far wall first,
            // bending left to the lane.
            b.addPath(new BezierCurve(new Pose(x, y, h), new Pose(x, CURVE_DOWN_Y, h),
                            new Pose(CURVE_IN_X, PARK_Y, park), lane))
             .setLinearHeadingInterpolation(h, park);
        } else {
            // Anywhere else (failsafe): to CLEAR_Y, left above the hive legs to TURN_X, to the
            // lane turning to face the red wall on that last short leg.
            double reach = Math.max(HALF_LENGTH, HALF_WIDTH) + 2.0;   // robot half size + margin
            java.util.List<Pose> pts = new java.util.ArrayList<>();
            pts.add(new Pose(x, y, h));
            if (y > CLEAR_Y + 1.0) {
                y = CLEAR_Y;
                pts.add(new Pose(x, y, h));
            }
            if (x + reach > HIVE_RED_LEG_X && y - reach < HIVE_FAR_LEG_Y) {   // below the far legs
                y = Math.max(PARK_Y, HIVE_FAR_LEG_Y + reach);
                pts.add(new Pose(x, y, h));
            }
            if (x > TURN_X + 1.0) pts.add(new Pose(TURN_X, y, h));
            pts.add(lane);
            for (int i = 1; i < pts.size(); i++) {
                b.addPath(new BezierLine(pts.get(i - 1), pts.get(i)));
                if (i == pts.size() - 1) b.setLinearHeadingInterpolation(h, park);
                else b.setConstantHeadingInterpolation(h);
            }
        }
        // Straight on into the red wall in the same drive (same direction: no stop).
        b.addPath(new BezierLine(lane, wall))
         .setConstantHeadingInterpolation(park);
        return b.setTimeoutConstraint(500.0).build();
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

    /** Second shot: same aim point as the preload (same spot), its own trim. */
    private void aimSecond() {
        secondAimText = aimAt(RobotConstants.Aim.RED_FAR_AIM_X, RobotConstants.Aim.RED_FAR_AIM_Y,
                LR_SECOND_TRIM_DEG);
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
        tagCam.setPipeline(tagPipeline);     // far (0) for both shots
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
