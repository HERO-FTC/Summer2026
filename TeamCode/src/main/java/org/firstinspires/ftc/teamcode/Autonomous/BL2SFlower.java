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
 *  1LB FLOWER RETURN  (BLUE, AUDIENCE side, 2026-12-29)  Driver Station: "BL - 2S + Flower" (was "1LB Flower Return")
 *  Blue copy of 1LR Flower Return: preload, pickup from the blue AUDIENCE-wall flower, back
 *  to the same start / preload spot, second shot, then the 1LB park. Blue is NOT a mirror:
 *  every position is 1LR Flower Return's turned 180 deg around the field center
 *  (x -> 144 - x, y -> 144 - y, heading + 180), so the robot moves and turns the same way
 *  relative to itself, and the turret turns the same way, as in the red auto.
 *
 *  SHARED settings are in config/AutoConstants; aim points in RobotConstants; aiming uses
 *  components/AimMath. This file keeps only what is its own (SETTINGS below).
 *
 *  Field: x 0 = red wall, x 144 = blue wall, y 0 = audience wall, y 144 = far wall.
 *
 *  1. START (as 1LB): facing the BLUE wall (0 deg), RIGHT side flush on the AUDIENCE wall,
 *     BACK of the robot on the center line. Robot center (80.9, 8.2). The flower (audience
 *     wall, center 48 in from the blue wall, x 96) is in front of the robot.
 *  2. PRELOAD: flywheel on (LR_SHOOTER_SPEED_PERCENT), hood LR_PRELOAD_HOOD, turret aims at
 *     the BLUE AUDIENCE aim point (+ LR_PRELOAD_TRIM_DEG); Limelight pipeline 2 (tags 38-41).
 *     From LR_GATE_OPEN_S on, it shoots as soon as a tag was seen in the last TAG_RECENT_S:
 *     gate open, feed FEED_S. No tag by LR_TAG_WAIT_DEADLINE_S: everything skipped, parks.
 *  3. FLOWER (flywheel KEEPS running, intake collects), as 1LR Flower Return:
 *     a. curve to (FLOWER_X, FLOWER_STRAFE_Y) = (99, 31.4), turning to face the AUDIENCE
 *        wall (-90 deg); the turn only starts at (TURN_START_X, TURN_START_Y).
 *     b. bar DOWN, c. slowly in to y FLOWER_STOP_Y, c2. back 0.5 in, still in the flower
 *     (FLOWER_POWER, 1 s at most), d. hold FLOWER_HOLD_S,
 *     e. back out to FLOWER_STRAFE_Y with the bar down, bar UP.
 *  4. BACK TO THE START SPOT + SECOND SHOT: the flower curve in reverse, to the start pose.
 *     Blue audience aim point, pipeline 2, LR_SHOOTER_SPEED_PERCENT, LR_SHOT_HOOD,
 *     LR_SECOND_TRIM_DEG. Shoots when a tag was seen in the last TAG_RECENT_S and the
 *     flywheel is at speed (or READY_MAX_S): gate open, feed FEED_S.
 *     No tag by LR_SECOND_TAG_WAIT_DEADLINE_S: skips it.
 *  5. PARK (as 1LB): one smooth curve off the audience wall, bending right to
 *     (LANE_X, PARK_Y) facing the blue wall, then on into the blue wall in the same drive
 *     (blue loading zone, white lines); after PUSH_S at the wall the pose x is set to
 *     WALL_TOUCH_X. From anywhere else (failsafe at the flower): to y CLEAR_Y, right to
 *     TURN_X (clear of the blue hive legs), to the lane, then on into the wall.
 *  FAILSAFE: at PARK_DEADLINE_S (AutoConstants, 25 s) it parks from wherever it is.
 *
 *  First version 12/29: speed / hood / trims copied from red; the shot is about 55 in (red
 *  about 46 in). Flower depth uses the red flower numbers. Blue hive leg x (99) is red's
 *  measured 45 turned around, NOT measured.
 * =====================================================================================
 */
@Autonomous(name = "BL - 2S + Flower", group = "Pedro Pathing")   // 12/30: was "1LB Flower Return"
public class BL2SFlower extends OpMode {

    // =================================================================================
    //  SETTINGS  (this auto only; shared ones: config/AutoConstants)
    // =================================================================================

    // ---- Start (as 1LB): facing the blue wall, right side on the audience wall, back on the center line ----
    private static final double START_X = 72.0 + HALF_LENGTH;                             // 80.9
    private static final double START_Y = HALF_WIDTH;                                     // 8.2
    private static final double START_HEADING_DEG = 0.0;        // facing the blue wall

    // ---- Preload ----
    /** Flywheel speed for both shots. Copied from red (48%); this shot is about 55 in. */
    private static final int    LR_SHOOTER_SPEED_PERCENT = 48;
    /** Preload aim trim, + = left. -18 as red (the turret turns left here too). */
    private static final double LR_PRELOAD_TRIM_DEG = -6.0;   // 12/29: -18 shot about 5 in right of the hive (1LB): 12 deg left
    /** Earliest preload shot, seconds after PLAY. */
    private static final double LR_GATE_OPEN_S = 6.0;
    private static final int    BLUE_AUDIENCE_PIPELINE = 2;     // Limelight pipeline, tags 38-41
    /** Give up waiting for a hive tag at this time (seconds after PLAY) and park. */
    private static final double LR_TAG_WAIT_DEADLINE_S = 25.0;

    // ---- Flower pickup: the blue audience-wall flower (center x 96), facing the audience wall ----
    /** Robot line at the flower: 3 in toward the blue wall from the flower center, as red's
     *  45 (3 in toward the red wall from 48) turned around. */
    private static final double FLOWER_X = 99.0;
    /** The curve to the flower: no turning before this point (red's (56, 120) turned around:
     *  88 - 12.1 = 75.9 > 72 center line; 24 - 12.1 = 11.9 > 6 flower base). */
    private static final double TURN_START_X = 88.0, TURN_START_Y = 24.0;
    /** Facing the AUDIENCE wall. -90 (not 270) so every turn is the short 90 deg one. */
    private static final double FLOWER_HEADING_DEG = -90.0;
    /** Robot center y at the strafe spot (12 in short): 6 + 12 + 4.5 + 8.9 = 31.4. */
    private static final double FLOWER_STRAFE_Y = flowerCenterFromWall(FLOWER_STRAFE_GAP_IN);
    /** Robot center y at the end of the drive-in (red flower numbers, 2 in further in): 14.4. */
    private static final double FLOWER_STOP_Y = flowerCenterFromWall(RED_FLOWER_GAP_IN - 2.0);

    // ---- Second shot: back at the start / preload spot, same aim as the preload ----
    /** Give up waiting for a hive tag at the second shot at this time. */
    private static final double LR_SECOND_TAG_WAIT_DEADLINE_S = 25.0;
    /** Second shot aim trim, + = left (as red: 2 deg left of the preload's -18). */
    private static final double LR_SECOND_TRIM_DEG = -4.0;    // 12/29: -16 -> -4, moved with the preload (12 deg left)
    /** Hoods: 0.52 = all the way DOWN, 0.00 = all the way UP. 50% up, as red. */
    private static final double LR_SHOT_HOOD = 0.26;            // second shot
    private static final double LR_PRELOAD_HOOD = 0.26;

    // ---- Blue hive legs (only to route the failsafe park around them) ----
    /** Hive legs on the blue side: x 99 = red's measured 45 turned around (NOT measured). */
    private static final double HIVE_BLUE_LEG_X = 144.0 - 45.0;
    /** Audience-side hive legs y: GUESS (not measured; red's far legs 96 turned around). */
    private static final double HIVE_NEAR_LEG_Y = 48.0;
    /** Park: the robot only starts turning to face the blue wall right of this x:
     *  99 + 12.1 (robot center to corner) + 1 = 112.1. */
    private static final double TURN_X = HIVE_BLUE_LEG_X + Math.hypot(HALF_LENGTH, HALF_WIDTH) + 1.0;

    // ---- Park (as 1LB): blue loading zone along the blue wall ----
    /** First the robot moves off the audience wall to at least this y, clear of the flower. */
    private static final double CLEAR_Y = 24.0;
    private static final double LANE_X = 118.0;
    private static final double PARK_Y = 144.0 - (91.4 + 30.0); // 22.6: 1LR's 121.4 turned around
    private static final double PARK_HEADING_DEG = 0.0;         // facing the blue wall
    /** Robot center x with the flower bar touching the blue wall. */
    private static final double WALL_TOUCH_X = 144.0 - 12.8;    // 131.2
    /** 1LB park curve from the start spot: first off the audience wall to this y, then bend
     *  in toward the blue wall through this x. */
    private static final double CURVE_UP_Y = 32.0;
    private static final double CURVE_IN_X = 94.0;
    /** The wall-push timer starts when the robot is this close to WALL_TOUCH_X. */
    private static final double PUSH_START_IN = 3.0;

    // =================================================================================

    private static final String NAME = "1LBFR";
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
    private final int tagPipeline = BLUE_AUDIENCE_PIPELINE;   // blue audience (2) for both shots
    private double firstSeenAt = -1, lastSeenAt = -1;
    private int mostTags = 0;
    private double nudgeStartY = 0;   // y where the 0.5 in back-up in the flower started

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
        tagCam.start(BLUE_AUDIENCE_PIPELINE);   // camera only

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
                    shotText = String.format("WAITING for hive tags 38-41 (parks at %.0f s if none)",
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
                    // 12/29: then back 0.5 in, still in the flower (bar down, intake running).
                    // A 0.5 in path is too short for Pedro (it counts as already there and does
                    // not move), so aim 3 in back and STOP once the robot has moved 0.5 in.
                    Pose now = follower.getPose();
                    nudgeStartY = now.getY();
                    follower.followPath(line(now, flowerPose(now.getY() + 3.0)), FLOWER_POWER, true);   // back = away from the audience wall
                    phaseTimer.reset();
                    phase = Phase.FLOWER_NUDGE;
                }
                break;
            case FLOWER_NUDGE:
                if (Math.abs(follower.getPose().getY() - nudgeStartY) >= 0.5
                        || !follower.isBusy() || phaseTimer.seconds() >= 1.0) {
                    if (follower.isBusy()) follower.breakFollowing();
                    flowerText = String.format("%s -> back %.1f in, picking up at %.1f s", flowerText,
                            Math.abs(follower.getPose().getY() - nudgeStartY), autoTimer.seconds());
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
                    secondShotText = String.format("back at the spot at %.1f s, looking for hive tags 38-41",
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
                    secondShotText = String.format("WAITING for hive tags 38-41 (parks at %.0f s if none)",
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
                if (follower.getPose().getX() >= WALL_TOUCH_X - PUSH_START_IN || !follower.isBusy()) {
                    phaseTimer.reset();
                    phase = Phase.WALL_PUSH;
                }
                break;
            case WALL_PUSH:
                if (phaseTimer.seconds() >= PUSH_S || !follower.isBusy()) {
                    if (follower.isBusy()) follower.breakFollowing();
                    Pose p = follower.getPose();     // flower bar on the blue wall: X is known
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

    /** After the preload: gate closed, flywheel KEEPS running, intake collects. Curve off
     *  the audience wall to (TURN_START_X, TURN_START_Y), then on to (FLOWER_X, FLOWER_STRAFE_Y)
     *  turning to face the audience wall (0 -> -90 deg: the front swings away from the hive). */
    private void goToFlower() {
        shooter.setGateOpen(false);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.COLLECT);
        Pose now = follower.getPose();
        double h = Math.toRadians(START_HEADING_DEG);
        double x = now.getX(), y = now.getY();
        Pose from = new Pose(x, y, h);
        Pose turnStart = new Pose(TURN_START_X, TURN_START_Y, h);
        Pose spot = flowerPose(FLOWER_STRAFE_Y);
        // Part 1: curve off the audience wall and toward the flower side, no turning yet.
        // Part 2: curve on to the pickup spot, turning to face the audience wall. The two
        // parts meet in the same direction, so the robot does not stop between them.
        PathChain toFlower = follower.pathBuilder()
                .addPath(new BezierCurve(from, new Pose(x, (y + TURN_START_Y) / 2.0 + 0.5, h),
                        new Pose(TURN_START_X - 3.0, TURN_START_Y - 1.0, h), turnStart))
                .setConstantHeadingInterpolation(h)
                .addPath(new BezierCurve(turnStart, new Pose(TURN_START_X + 6.0, TURN_START_Y + 2.0, h),
                        new Pose(FLOWER_X, FLOWER_STRAFE_Y - 5.4, h), spot))
                .setLinearHeadingInterpolation(h, Math.toRadians(FLOWER_HEADING_DEG))
                .setTimeoutConstraint(850.0)
                .build();
        follower.followPath(toFlower, DRIVE_POWER, true);
        flowerText = String.format("to the flower at %.1f s", autoTimer.seconds());
        phase = Phase.TO_FLOWER;
    }

    /** Step 4: back to the start / preload spot for the second shot (same aim as the
     *  preload). The flower curve in reverse: first part turns back to face the blue wall
     *  while curving to (TURN_START_X, TURN_START_Y); second part, already facing the blue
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
                .addPath(new BezierCurve(from, new Pose(x, y - 5.4, h),
                        new Pose(TURN_START_X + 6.0, TURN_START_Y + 2.0, h), turnEnd))
                .setLinearHeadingInterpolation(h, hs)
                .addPath(new BezierCurve(turnEnd, new Pose(TURN_START_X - 3.0, TURN_START_Y - 1.0, hs),
                        new Pose(START_X, (START_Y + TURN_START_Y) / 2.0 + 0.5, hs), start))
                .setConstantHeadingInterpolation(hs)
                .setTimeoutConstraint(850.0)
                .build();
        follower.followPath(back, DRIVE_POWER, true);
        secondShotText = String.format("driving back to the start spot at %.1f s", autoTimer.seconds());
        phase = Phase.TO_SECOND_SHOT;
    }

    /** In front of the flower, facing the audience wall, at robot center y. */
    private static Pose flowerPose(double y) {
        return new Pose(FLOWER_X, y, Math.toRadians(FLOWER_HEADING_DEG));
    }

    /** Park path from where the robot is, ending in the blue wall at y PARK_Y, facing it:
     *   - at the start / second-shot spot (near the audience wall, facing the blue wall): the
     *     1LB curve to (LANE_X, PARK_Y);
     *   otherwise (failsafe):
     *   - near the audience wall (y < CLEAR_Y): straight off it to CLEAR_Y first;
     *   - in the hive's column and above its audience-side legs: straight down (same x, same
     *     heading) to y = PARK_Y;
     *   - right at that y to TURN_X (clear of the blue hive legs, no turning yet);
     *   - to (LANE_X, PARK_Y), turning to 0 deg on this last short leg;
     *  then straight on into the blue wall in the same drive.
     *  Never crosses the center line (it only moves right of the robot's x). */
    private PathChain buildPark() {
        Pose now = follower.getPose();
        double h = wrap(now.getHeading());
        double park = Math.toRadians(PARK_HEADING_DEG);
        double x = now.getX(), y = now.getY();
        Pose lane = new Pose(LANE_X, PARK_Y, park);
        Pose wall = new Pose(WALL_TOUCH_X + PUSH_PAST_IN, PARK_Y, park);   // past the wall: pushes
        com.pedropathing.paths.PathBuilder b = follower.pathBuilder();
        boolean facingBlue = Math.abs(Math.toDegrees(h) - PARK_HEADING_DEG) < 30.0;
        if (y < CLEAR_Y - 1.0 && x < CURVE_IN_X && facingBlue) {
            // At the start / second-shot spot: the 1LB park, one curve off the audience wall
            // first, bending right to the lane.
            b.addPath(new BezierCurve(new Pose(x, y, h), new Pose(x, CURVE_UP_Y, h),
                            new Pose(CURVE_IN_X, PARK_Y, park), lane))
             .setLinearHeadingInterpolation(h, park);
        } else {
            // Anywhere else (failsafe): to CLEAR_Y, right past the blue hive legs to TURN_X, to
            // the lane turning to face the blue wall on that last short leg.
            double reach = Math.max(HALF_LENGTH, HALF_WIDTH) + 2.0;   // robot half size + margin
            java.util.List<Pose> pts = new java.util.ArrayList<>();
            pts.add(new Pose(x, y, h));
            if (y < CLEAR_Y - 1.0) {
                y = CLEAR_Y;
                pts.add(new Pose(x, y, h));
            }
            if (x - reach < HIVE_BLUE_LEG_X && y + reach > HIVE_NEAR_LEG_Y) {   // above the near legs
                y = Math.min(PARK_Y, HIVE_NEAR_LEG_Y - reach);
                pts.add(new Pose(x, y, h));
            }
            if (x < TURN_X - 1.0) pts.add(new Pose(TURN_X, y, h));
            pts.add(lane);
            for (int i = 1; i < pts.size(); i++) {
                b.addPath(new BezierLine(pts.get(i - 1), pts.get(i)));
                if (i == pts.size() - 1) b.setLinearHeadingInterpolation(h, park);
                else b.setConstantHeadingInterpolation(h);
            }
        }
        // Straight on into the blue wall in the same drive (same direction: no stop).
        b.addPath(new BezierLine(lane, wall))
         .setConstantHeadingInterpolation(park);
        return b.setTimeoutConstraint(500.0).build();
    }

    /** Heading in -180..180 deg (radians), so a turn to 0 is never the long way round. */
    private static double wrap(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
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
        preloadAimText = aimAt(RobotConstants.Aim.BLUE_AUDIENCE_AIM_X, RobotConstants.Aim.BLUE_AUDIENCE_AIM_Y,
                LR_PRELOAD_TRIM_DEG);
    }

    /** Second shot: same aim point as the preload (same spot), its own trim. */
    private void aimSecond() {
        secondAimText = aimAt(RobotConstants.Aim.BLUE_AUDIENCE_AIM_X, RobotConstants.Aim.BLUE_AUDIENCE_AIM_Y,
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
        savePose();                          // final pose for the TeleOp
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
        if (turret != null) turret.stop();
        if (tagCam != null) tagCam.stop();
        if (follower != null) follower.breakFollowing();
    }
}
