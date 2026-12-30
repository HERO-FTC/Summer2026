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
 *  1LB FLOWER HIVE  (blue, AUDIENCE side, 2026-12-30)  Driver Station: "BL - 2S + Flower Cross under" (was "1LB Flower Hive")
 *  Blue copy of 1LR Flower Hive with the BLUE positions and angles of 1LB / 1LB Flower
 *  Return (NOT a mirror): red turned 180 deg around the field center
 *  (x -> 144 - x, y -> 144 - y, heading + 180). Preload, the blue audience-wall flower,
 *  then under the hive to the FAR wall (row 1) for a second shot, then park around the hive.
 *  If the preload is skipped (no hive tag by LR_TAG_WAIT_DEADLINE_S), it parks.
 *
 *  SHARED settings are in config/AutoConstants; aim points in RobotConstants; AimMath aims.
 *  THIS file keeps only what is this-auto specific (SETTINGS below).
 *
 *  Field: x 0 = red wall, x 144 = blue wall, y 0 = audience wall, y 144 = far wall.
 *
 *  1. START (as 1LB): facing the BLUE wall, RIGHT side flush on the AUDIENCE wall, BACK of the
 *     robot on the center line. Robot center (80.9, 8.2).
 *  2. PRELOAD (as 1LB): flywheel LR_SHOOTER_SPEED_PERCENT, hood LR_PRELOAD_HOOD, turret at
 *     the BLUE AUDIENCE aim point (+ LR_PRELOAD_TRIM_DEG), Limelight pipeline 2 (tags 38-41).
 *     From LR_GATE_OPEN_S on it shoots once a tag was seen in the last TAG_RECENT_S: feed FEED_S.
 *  3. FLOWER (blue audience-wall flower, center x 96; as 1LB Flower Return): one curve off
 *     the audience wall to (TURN_START_X, TURN_START_Y), then on to (FLOWER_X, FLOWER_STRAFE_Y)
 *     = (102, 31.4) turning to face the AUDIENCE wall (-90). Bar down, in to FLOWER_STOP_Y,
 *     back 0.5 in (aims 3 in, stops after 0.5 in), hold FLOWER_HOLD_S, back out, bar up.
 *  4. UNDER THE HIVE + SECOND SHOT: flywheel LR_HIVE_SPEED_PERCENT, hood LR_HIVE_SHOT_HOOD;
 *     one curve over to x = HIVE_PATH_X (91.5, 12/30; robot stays on the
 *     blue side of the center line), then straight under the hive to the FAR wall, tile row 1,
 *     (91.5, 134.1), still facing the audience wall: NO turn. Turret at the BLUE FAR aim point
 *     (+ LR_HIVE_TRIM_DEG), Limelight pipeline 3 (tags 42-45); feed FEED_S.
 *  5. PARK (as 1LR Flower Hive, turned around): AROUND the hive, never between the legs and
 *     the center line: a curve along the far wall over to x = AROUND_X (119, right of the blue
 *     hive legs), straight down the blue side to y = PARK_Y (22.6), then to (LANE_X, PARK_Y)
 *     turning to face the blue wall, then into the blue wall; pose X set to WALL_TOUCH_X
 *     (131.2) for the TeleOp hand-off ("1LBFH"). Same park spot as 1LB / 1LB Flower Return.
 *  FAILSAFE: at PARK_DEADLINE_S (AutoConstants, 25 s) it parks from wherever it is.
 *
 *  First version 12/30: speeds / hoods / gate time as 1LR Flower Hive, preload trim as 1LB
 *  (-6); hive trim START GUESS 0 (tune on the field). Blue hive legs (x 99, y 48 / 96) are
 *  red's turned around, NOT measured.
 * =====================================================================================
 */
@Autonomous(name = "BL - 2S + Flower Cross under", group = "Pedro Pathing")   // 12/30: was "1LB Flower Hive"
public class BL2SFlowerCrossUnder extends OpMode {

    // =================================================================================
    //  SETTINGS  (this auto only; shared ones: config/AutoConstants)
    // =================================================================================

    // ---- Start (as 1LB): facing the blue wall, right side on the audience wall, back on the center line ----
    private static final double START_X = 72.0 + HALF_LENGTH;                             // 80.9
    private static final double START_Y = HALF_WIDTH;                                     // 8.2
    private static final double START_HEADING_DEG = 0.0;        // facing the blue wall

    // ---- Preload ----
    /** Flywheel speed for the preload (as 1LR Flower Hive). */
    private static final int    LR_SHOOTER_SPEED_PERCENT = 48;
    /** Preload aim trim, + = left (as 1LB: -18 shot about 5 in right, 12/29). */
    private static final double LR_PRELOAD_TRIM_DEG = -6.0;
    /** Earliest preload shot, seconds after PLAY (as 1LR Flower Hive). */
    private static final double LR_GATE_OPEN_S = 4.0;
    /** Preload hood: 0.52 = all the way DOWN, 0.00 = all the way UP. 50% up, as red. */
    private static final double LR_PRELOAD_HOOD = 0.26;
    private static final int    BLUE_AUDIENCE_PIPELINE = 2;     // Limelight pipeline, tags 38-41
    /** Give up waiting for a hive tag at this time (seconds after PLAY) and park. */
    private static final double LR_TAG_WAIT_DEADLINE_S = 25.0;

    // ---- Flower: the blue audience-wall flower (center x 96), facing the audience wall ----
    /** Robot line at the flower: 3 in toward the blue wall from the flower center (as 1LB Flower Return). */
    private static final double FLOWER_X = 102.0;   // 12/30: 99 -> 102 (3 in toward the blue wall = robot's left)
    /** The curve to the flower: no turning before this point (88 - 12.1 = 75.9 > 72 center line). */
    private static final double TURN_START_X = 88.0, TURN_START_Y = 24.0;
    /** Facing the AUDIENCE wall. -90 (not 270) so every turn is the short 90 deg one. */
    private static final double FLOWER_HEADING_DEG = -90.0;
    /** Robot center y at the strafe spot (12 in short): 6 + 12 + 4.5 + 8.9 = 31.4. */
    private static final double FLOWER_STRAFE_Y = flowerCenterFromWall(FLOWER_STRAFE_GAP_IN);
    /** Robot center y at the end of the drive-in (red flower numbers, 2 in further in): 14.4. */
    private static final double FLOWER_STOP_Y = flowerCenterFromWall(RED_FLOWER_GAP_IN - 2.0);

    // ---- Under the hive to the FAR side, second shot (blue FAR aim point) ----
    /** Field center line: the robot must stay on the blue side (x > 72) in auto. */
    private static final double CENTER_LINE_X = 72.0;
    /** Hive legs on the blue side: x 99 = red's measured 45 turned around (NOT measured). */
    private static final double HIVE_BLUE_LEG_X = 144.0 - 45.0;
    /** Hive legs along y: GUESSES (not measured). */
    private static final double HIVE_AUDIENCE_LEG_Y = 48.0, HIVE_FAR_LEG_Y = 96.0;
    /** Path under the hive: red's 49.5 turned around. ON PAPER robot x 83.3 - 99.7 overlaps
     *  the blue hive legs (x 99); on red the robot runs about 8 in toward the center from its
     *  pose, so it clears them. Check on the field. */
    private static final double HIVE_PATH_X = 91.5;   // 12/30: 94.5 -> 92.5 -> 91.5 (toward the field center, away from the legs)
    /** Second shot spot: tile row 1 at the FAR wall, back of the robot 1 in from the far wall. */
    private static final double HIVE_SHOT_Y = 144.0 - (HALF_LENGTH + 1.0);   // 134.1
    private static final int    BLUE_FAR_PIPELINE = 3;          // Limelight pipeline, tags 42-45
    /** Second shot aim trim, + = left. START GUESS 0 (red's +6 does not carry over). */
    private static final double LR_HIVE_TRIM_DEG = -1.5;   // 12/30: 0 -> -1.5 (about 1 in right at the 43 in shot)
    /** Flywheel speed for the second shot (as 1LR Flower Hive). */
    private static final int    LR_HIVE_SPEED_PERCENT = 48;
    /** Hood for the second shot: 50% up (as 1LR Flower Hive). The hood goes back down for the park. */
    private static final double LR_HIVE_SHOT_HOOD = 0.26;
    /** Park: the robot only starts turning to face the blue wall right of this x:
     *  99 + 12.1 (robot center to corner) + 1 = 112.1. */
    private static final double TURN_X = HIVE_BLUE_LEG_X + Math.hypot(HALF_LENGTH, HALF_WIDTH) + 1.0;
    /** Give up waiting for a hive tag at the second spot at this time and park. */
    private static final double LR_HIVE_TAG_WAIT_DEADLINE_S = 25.0;

    // ---- Park (as 1LB): blue loading zone along the blue wall ----
    /** Failsafe from the start area: first off the audience wall to at least this y. */
    private static final double CLEAR_Y = 24.0;
    private static final double LANE_X = 118.0;
    /** Park from the hive shot spot goes AROUND the hive: along the far wall to this x, then
     *  down the blue side, right of the blue hive legs. 12/30: 111 hit a leg -> 116 -> 117 -> 118 -> 119
     *  (1 in past LANE_X). Robot (facing the audience wall) x 110.8 - 127.2: 11.8 in from the
     *  legs (x 99); ON PAPER it overlaps a 2HB partner parked on the blue wall at y 47.6 (its
     *  back at x 122.3) by 4.9 in. */
    private static final double AROUND_X = 119.0;
    private static final double PARK_Y = 144.0 - (91.4 + 30.0); // 22.6: 1LR's 121.4 turned around
    private static final double PARK_HEADING_DEG = 0.0;         // facing the blue wall
    /** Robot center x with the flower bar touching the blue wall. */
    private static final double WALL_TOUCH_X = 144.0 - 12.8;    // 131.2

    /** 12/30: park drive power for this auto (as 1LR Flower Hive; shared DRIVE_POWER is 0.95,
     *  which slid past the turn on red). To the flower and under the hive use DRIVE_POWER. */
    private static final double LB_PARK_POWER = 0.8;

    // =================================================================================

    private static final String NAME = "1LBFH";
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
    private int tagPipeline = BLUE_AUDIENCE_PIPELINE;   // audience (2) for the preload, far (3) after
    private double firstSeenAt = -1, lastSeenAt = -1;
    private int mostTags = 0;
    private double nudgeStartY = 0;   // y where the 0.5 in back-up in the flower started

    private enum Phase {
        READY, SPINUP, PRELOAD_FEED, TO_FLOWER, FLOWER_BAR, FLOWER_IN, FLOWER_NUDGE, FLOWER_HOLD, FLOWER_BACKOUT,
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
        shooter.setHood(LR_PRELOAD_HOOD);    // preload hood 50% up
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
                // ---- PARK 3 s BEFORE THE END (12/29: OFF, to be added later) ----
                // If the hive shot is still going 3 s before the auto ends (AUTO_LIMIT_S - 3 = 27 s),
                // stop shooting and park. TO TURN ON: uncomment the next 5 lines, turn the park ON
                // (12/30: the park and the hive shot are already back to normal.)
                // NOTE: from the row-1 spot the park drive is long (back up under the hive), so
                // check that it fits in 3 s before relying on it.
                // if (autoTimer.seconds() >= AUTO_LIMIT_S - 3.0
                //         && (phase == Phase.TO_HIVE_SHOT || phase == Phase.HIVE_SPINUP || phase == Phase.HIVE_FEED)) {
                //     hiveShotText += String.format("  (stopped at %.1f s to park)", autoTimer.seconds());
                //     goParkNow();
                // }
                // 12/30: the turret-test exemption is OFF: the failsafe also stops the hive shot.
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
                    goToFlower();                        // shot done: the flower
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
                    // Then back 0.5 in, still in the flower (bar down, intake running). A 0.5 in
                    // path is too short for Pedro (it counts as already there and does not move),
                    // so aim 3 in back and STOP once the robot has moved 0.5 in (as 1LB Flower Return).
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
                    goToHiveShot();                              // step 4
                }
                break;
            case TO_HIVE_SHOT:
                aimHive();
                if (!follower.isBusy()) {
                    hiveShotText = String.format("at the spot at %.1f s, looking for hive tags 42-45",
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
                    hiveShotText = String.format("WAITING for hive tags 42-45 (parks at %.0f s if none)",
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
                // 12/30: turret test OFF: feed FEED_S, then park.
                if (phaseTimer.seconds() >= FEED_S) {
                    hiveShotText += String.format("  done at %.1f s", autoTimer.seconds());
                    goParkNow();
                }
                break;
            case PARKING:
                if (!follower.isBusy()) {
                    Pose now = follower.getPose();
                    follower.followPath(line(now, new Pose(WALL_TOUCH_X + PUSH_PAST_IN, now.getY(),
                            Math.toRadians(PARK_HEADING_DEG))), PUSH_POWER, true);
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

        // 12/30: PARK is ON (was OFF for testing).
        follower.followPath(buildPark(), LB_PARK_POWER, true);   // 12/30: 0.8 (as 1LR Flower Hive)
        phase = Phase.PARKING;
    }

    /** After the preload: gate closed, flywheel KEEPS running, intake collects. Curve off the
     *  audience wall to (TURN_START_X, TURN_START_Y), then on to (FLOWER_X, FLOWER_STRAFE_Y)
     *  turning to face the audience wall (0 -> -90 deg), as 1LB Flower Return. */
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

    /** Step 4: flywheel to the second-shot speed, hood, Limelight to the far pipeline;
     *  over to HIVE_PATH_X, then straight under the hive to the far wall (tile row 1,
     *  y HIVE_SHOT_Y), facing the audience wall (-90) the whole way: no turn. */
    private void goToHiveShot() {
        shooter.setGateOpen(false);
        shooter.setSpeedPercent(LR_HIVE_SPEED_PERCENT);
        shooter.setHood(LR_HIVE_SHOT_HOOD);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.COLLECT);
        tagPipeline = BLUE_FAR_PIPELINE;
        Pose now = follower.getPose();
        double h = Math.toRadians(FLOWER_HEADING_DEG);
        double x = now.getX(), y = now.getY();
        Pose from = new Pose(x, y, h);
        // One smooth curve onto the hive path (slide toward the center line, bending in 12.6 in
        // further up, below the audience-side hive leg), then straight under the hive to the
        // far wall (row 1). No turn (red: turning hit the legs / crossed the center line).
        Pose onPath = new Pose(HIVE_PATH_X, y + 12.6, h);
        Pose spot = new Pose(HIVE_PATH_X, HIVE_SHOT_Y, h);
        PathChain path = follower.pathBuilder()
                .addPath(new BezierCurve(from, new Pose(x - 5.0, y, h),
                        new Pose(HIVE_PATH_X, y + 1.6, h), onPath))
                .setConstantHeadingInterpolation(h)
                .addPath(new BezierLine(onPath, spot))
                .setConstantHeadingInterpolation(h)
                .setTimeoutConstraint(850.0)
                .build();
        follower.followPath(path, DRIVE_POWER, true);
        hiveShotText = String.format("driving under the hive at %.1f s", autoTimer.seconds());
        phase = Phase.TO_HIVE_SHOT;
    }

    /** In front of the flower, facing the audience wall, at robot center y. */
    private static Pose flowerPose(double y) {
        return new Pose(FLOWER_X, y, Math.toRadians(FLOWER_HEADING_DEG));
    }

    /** Park path from where the robot is, ending at (LANE_X, PARK_Y) facing the blue wall:
     *   - on the far side above the hive (the hive shot spot): AROUND the hive, along the far
     *     wall to AROUND_X, down the blue side, then to the lane;
     *   - otherwise (failsafe): off the audience wall to CLEAR_Y first; if in the hive's
     *     column above its audience-side legs, straight back under the hive down to PARK_Y;
     *     right at that y to TURN_X (no turning yet); then to (LANE_X, PARK_Y), turning to
     *     0 deg on this last short leg.
     *  Never crosses the center line (it only moves right of the robot's x). */
    private PathChain buildPark() {
        Pose now = follower.getPose();
        double h = wrap(now.getHeading());           // -90, not 270: the short turn to 0
        double x = now.getX(), y = now.getY();
        double park = Math.toRadians(PARK_HEADING_DEG);
        if (y > HIVE_FAR_LEG_Y && x < AROUND_X - 1.0) {
            // FAR side (the hive shot spot): go AROUND the hive. Curve along the far wall over
            // to AROUND_X (no corner stop), straight down the blue side to PARK_Y, then to the
            // lane turning to face the blue wall.
            Pose from = new Pose(x, y, h);
            Pose down = new Pose(AROUND_X, y - 20.0, h);
            // 12/30: the straight run down stops 16 in short of PARK_Y (as 1LR Flower Hive): AROUND_X
            // is next to LANE_X, so the turn to the blue wall needs a longer leg.
            Pose bottom = new Pose(AROUND_X, PARK_Y + 16.0, h);
            return follower.pathBuilder()
                    .addPath(new BezierCurve(from, new Pose(AROUND_X, y, h), down))
                    .setConstantHeadingInterpolation(h)
                    .addPath(new BezierLine(down, bottom))
                    .setConstantHeadingInterpolation(h)
                    .addPath(new BezierLine(bottom, new Pose(LANE_X, PARK_Y, park)))
                    .setLinearHeadingInterpolation(h, park)
                    .setTimeoutConstraint(850.0)
                    .build();
        }
        double reach = Math.max(HALF_LENGTH, HALF_WIDTH) + 2.0;   // robot half size + margin
        java.util.List<Pose> pts = new java.util.ArrayList<>();
        pts.add(new Pose(x, y, h));
        if (y < CLEAR_Y - 1.0) {
            y = CLEAR_Y;
            pts.add(new Pose(x, y, h));
        }
        if (x - reach < HIVE_BLUE_LEG_X && y + reach > HIVE_AUDIENCE_LEG_Y) {   // under / above the hive
            y = Math.min(PARK_Y, HIVE_AUDIENCE_LEG_Y - reach);
            pts.add(new Pose(x, y, h));                                         // back down under the hive
        }
        if (x < TURN_X - 1.0) {
            pts.add(new Pose(TURN_X, y, h));                                    // right, below the legs
        }
        pts.add(new Pose(LANE_X, PARK_Y, park));
        com.pedropathing.paths.PathBuilder b = follower.pathBuilder();
        for (int i = 1; i < pts.size(); i++) {
            b.addPath(new BezierLine(pts.get(i - 1), pts.get(i)));
            if (i == pts.size() - 1) b.setLinearHeadingInterpolation(h, park);
            else b.setConstantHeadingInterpolation(h);
        }
        return b.setTimeoutConstraint(850.0).build();
    }

    /** Angle in radians wrapped to -pi..pi. */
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

    private void aimHive() {
        hiveAimText = aimAt(RobotConstants.Aim.BLUE_FAR_AIM_X, RobotConstants.Aim.BLUE_FAR_AIM_Y,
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
        tagCam.setPipeline(tagPipeline);     // audience (2) for the preload, far (3) for the hive shot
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
        savePose();                          // final pose for the blue TeleOp
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
        if (turret != null) turret.stop();
        if (tagCam != null) tagCam.stop();
        if (follower != null) follower.breakFollowing();
    }
}
