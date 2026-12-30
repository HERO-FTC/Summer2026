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
 *  1LR FLOWER HIVE  (red, FAR side, 2026-12-29) Driver Station: "RL - 2S + Flower Cross under" (was "1LR Flower Hive")
 *  (12/29: renamed from OneLRFlower / "1LR Flower": preload, flower 1, then under the hive.)
 *  1LR + pickup from flower 1 after the preload: same start, same preload, same park.
 *  12/30: PARK ON again; the hive shot feeds FEED_S and then parks (turret test OFF);
 *  the failsafe (25 s) also stops the hive shot. Flower pickup still being tuned: robot stops a few degrees
 *  turned and left of the flower; to fix later.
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
 *     on the FAR wall, BACK of the robot on the center line (the 72 in tile seam, end of the
 *     3rd tile from the red wall; measured 12/29). Flower 1 (far wall, center 48 in from the
 *     red wall) is in front of the robot. Robot center (63.1, 135.8). The turret turns about
 *     91 deg left for the preload (about 46 in to the aim point).
 *  2. PRELOAD: flywheel on (LR_SHOOTER_SPEED_PERCENT), turret aims at the RED FAR aim point
 *     (+ LR_PRELOAD_TRIM_DEG); Limelight pipeline 0 (tags 30-33). Intake on at INTAKE_START_S.
 *     From LR_GATE_OPEN_S on, it shoots as soon as a red far hive tag was seen in the last
 *     TAG_RECENT_S: gate open, feed FEED_S.
 *     No tag by LR_TAG_WAIT_DEADLINE_S: the preload is skipped and it parks.
 *  3. FLOWER 1 (after the preload; flywheel KEEPS running, intake collects):
 *     a. (12/29: one smooth curve, no stop) curve off the far wall still facing the red wall
 *        to (TURN_START_X, TURN_START_Y), then on to (FLOWER_X, FLOWER_STRAFE_Y) = (45, 112.6)
 *        turning to face the FAR wall (90 deg; the front swings away from the hive), 12 in
 *        short of the flower base. The turn only starts at the turn point, so no corner
 *        crosses the center line (x 72) or touches flower 1 / the far wall.
 *     b. flower bar DOWN, wait FLOWER_BAR_DOWN_S.
 *     c. slowly forward (FLOWER_POWER) to y = FLOWER_STOP_Y (129.6) (FLOWER_MAX_S at most).
 *     c2. (12/29, as 1LR Flower Return) back 0.5 in, still in the flower (FLOWER_POWER, 1 s at most).
 *     d. hold FLOWER_HOLD_S, intake running.
 *     e. back out to FLOWER_STRAFE_Y with the bar still down (FLOWER_BACKOUT_POWER), bar UP.
 *     Flower settings are shared with the other flower autos (AutoConstants).
 *  4. UNDER THE HIVE + SECOND SHOT (12/29): flywheel at LR_HIVE_SPEED_PERCENT, hood to
 *     LR_HIVE_SHOT_HOOD, intake collecting, facing the far wall (90 deg) at first:
 *     (12/29: one smooth curve, no corner) over to x = HIVE_PATH_X (50.5; was 58.5, halfway between the
 *     red hive leg x 45 and the CENTER LINE x 72; the robot never crosses x 72) by about
 *     y 100, above the far hive leg, then straight toward the audience under the
 *     hive to the AUDIENCE wall: tile row 1, (HIVE_PATH_X, HIVE_SHOT_Y) = (50.5, 9.9),
 *     still facing the far wall (90): NO turn (12/29: turning to 180 hit the hive legs and
 *     crossed the center line). Turret aims at the RED
 *     AUDIENCE aim point (+ LR_HIVE_TRIM_DEG), Limelight pipeline 1 (tags 34-37). Shoots as
 *     soon as a tag was seen in the last TAG_RECENT_S and the flywheel is at speed (or
 *     READY_MAX_S): gate open, feed FEED_S. No tag by LR_HIVE_TAG_WAIT_DEADLINE_S: skips it.
 *     The shot is about 45 in from the turret (like the preload); speed / hood / trim are
 *     start guesses (12/29), tune on the field.
 *  5. PARK (12/30: AROUND the hive; back up under it hit a leg): from the hive shot spot a
 *     curve along the audience wall over to x = AROUND_X (27, left of the red hive legs),
 *     straight up the red side (still facing the far wall) to y = PARK_Y, then to
 *     (LANE_X, PARK_Y) turning to face the red wall. (Failsafe from under the hive: still
 *     back up under it to PARK_Y, left to TURN_X, then to the lane.)
 *     From the start area: strafe toward the audience wall (still facing the red wall) to
 *     y = CLEAR_Y, clear
 *     of the flower; then over to (LANE_X, PARK_Y); then forward into the
 *     red wall (flower bar on it) and the pose X is set to WALL_TOUCH_X for the TeleOp
 *     hand-off ("1LR"). PARK_Y = 2HR park y 91.4 + 30 in (12/29), so both red robots fit side by side.
 *  FAILSAFE: at PARK_DEADLINE_S (AutoConstants, 25 s) it parks from wherever it is.
 *  TIMING: the park takes about 6 s (two drives + up to PUSH_S of wall push). Parking at 25 s
 *  can be cut by the 30 s end before the push finishes; if that happens, lower
 *  LR_TAG_WAIT_DEADLINE_S (for example 22).
 *
 *  Guesses: LR_SHOOTER_SPEED_PERCENT (51%, tuned
 *  for 55-62 in; this shot is about 46 in, the TeleOp table uses about 50%), and
 *  LR_PRELOAD_TRIM_DEG (0).
 * =====================================================================================
 */
@Autonomous(name = "RL - 2S + Flower Cross under", group = "Pedro Pathing")   // 12/30: was "1LR Flower Hive"
public class RL2SFlowerCrossUnder extends OpMode {

    // =================================================================================
    //  SETTINGS  (this auto only; shared ones: config/AutoConstants)
    // =================================================================================

    // ---- Start: facing the red wall, right side on the far wall, back on the center line ----
    private static final double FLOWER_X = 39.0;                 // robot line at the flower (flower 1 center 48). 12/30: 45 -> 42 -> 39 (robot stopped right of the flower)
    /** Back of the robot on the 72 in seam (center line), measured 12/29: 72 - 8.9 = 63.1.
     *  (Was 59.9 from a guess of the flower base width.) */
    private static final double START_X = 72.0 - HALF_LENGTH;                             // 63.1
    private static final double START_Y = 144.0 - HALF_WIDTH;                             // 135.8
    private static final double START_HEADING_DEG = 180.0;      // facing the red wall (12/29: was 270)

    // ---- Preload (1LR only; the HR autos keep theirs in AutoConstants) ----
    /** Flywheel speed for this auto. The shot is about 46 in; start at 51% and lower if long. */
    private static final int    LR_SHOOTER_SPEED_PERCENT = 48;   // 12/29: 50 -> 45 -> 48
    /** Preload aim trim, + = left. NOT the HR preload trim (10.5, a different spot). */
    private static final double LR_PRELOAD_TRIM_DEG = -12.0;   // 12/30: -18 -> -12 (preload went right of the hive; ~5 in left at 45 in)
    /** Earliest preload shot, seconds after PLAY (LR only; the shared GATE_OPEN_S is 3). */
    private static final double LR_GATE_OPEN_S = 4.0;           // 12/29: 3 -> 4 (1 s more)
    /** Preload hood: 0.52 = all the way DOWN, 0.00 = all the way UP (smaller = higher).
     *  12/29: 1/3 up (0.35), as 1LR. The hive shot uses LR_HIVE_SHOT_HOOD. */
    private static final double LR_PRELOAD_HOOD = 0.26;  // 12/29: 50% up: 0.52 - 0.50 * 0.52 = 0.26 (tried 3/4 up 0.13, 60% up 0.21)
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

    // ---- Under the hive to the audience side, second shot (red AUDIENCE aim point) ----
    /** Field center line: the robot must stay on the red side (x < 72) in auto. */
    private static final double CENTER_LINE_X = 72.0;
    /** Hive legs on the red side: x from the red wall, MEASURED 12/29. */
    private static final double HIVE_RED_LEG_X = 45.0;
    /** Hive legs along y: GUESSES (not measured). Used to route the park: it goes back up
     *  under the hive until the robot is clear above HIVE_FAR_LEG_Y. */
    private static final double HIVE_NEAR_LEG_Y = 48.0, HIVE_FAR_LEG_Y = 96.0;
    /** Path under the hive (12/29: 58.5 -> 55.5 -> 51.5 -> 50.5; 12/30: 49.5 -> 50.0 -> 50.5; at 51.5 it still crossed the
     *  center line slightly at the start of the curve). ON PAPER robot x 42.3 - 58.7 overlaps
     *  the red hive legs (x 45); on the
     *  field the robot runs about 8+ in right of its Pose, so it clears them. If the heading /
     *  Pinpoint tracking gets fixed, move this back to about 55.5 or the robot will hit a leg. */
    private static final double HIVE_PATH_X = 50.5;   // 12/30: 50.5 -> 49.5 (away from the center line) -> 50.0 -> 50.5 (away from the hive legs)
    /** Second shot spot (12/29: tile row 1, at the audience wall; no turn, still facing the
     *  far wall 90 deg): x HIVE_PATH_X, back of the robot 1 in from the audience wall.
     *  (Was (61.1, 34.6) facing 180: the turn hit the hive legs / crossed the center line.) */
    private static final double HIVE_SHOT_Y = HALF_LENGTH + 1.0;   // 9.9
    private static final int    RED_AUDIENCE_PIPELINE = 1;     // Limelight pipeline, tags 34-37
    /** Second shot aim trim, + = left. 12/29 row-1 spot: START GUESS 0 (the +20 was for the
     *  old spot facing 180). 12/30: 0 shot right of the hive -> +6 (about 5.5 in left at the
     *  53 in shot). Tune on the field. */
    private static final double LR_HIVE_TRIM_DEG = 9.0;   // 12/30: 0 -> +6 -> +9 (about 3 in further left at the 53 in shot)
    /** Flywheel speed for the second shot. 12/29 row-1 spot: about 45 in from the turret, like
     *  the preload, so START GUESS = the preload's 50% (44% was for the old 27 in spot). */
    private static final int    LR_HIVE_SPEED_PERCENT = 48;   // 12/29: 50 -> 45 -> 48
    /** Hood for the second shot: 0.52 = all the way DOWN (as every shot so far), 0.00 = all the
     *  way UP (smaller = higher). 12/27 logs: 0.28 - 0.42 went in at 52 - 56 in. To raise it,
     *  try about 0.40, then 0.30. The hood goes back down for the park. */
    private static final double LR_HIVE_SHOT_HOOD = 0.26;  // 12/29: 50% up: 0.52 - 0.50 * 0.52 = 0.26 (tried 3/4 up 0.13, 60% up 0.21)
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
    /** 12/30: park from the hive shot spot goes AROUND the hive (the drive back up under it hit
     *  a leg): along the audience wall to this x, then up the red side, left of the hive legs.
     *  12/30 run 2: 33 still hit the legs -> 28 -> 27. Robot (facing the far wall) x 18.8 - 35.2:
     *  9.8 in from the red hive legs (x 45); ON PAPER it overlaps a 2HR partner parked on the
     *  red wall at y 91.4 (its back at x 21.7) by 2.9 in. */
    private static final double AROUND_X = 27.0;
    private static final double PARK_Y = 91.4 + 30.0;   // 121.4: 2HR park y + 30 in (12/29: +17 -> +20 -> +25 -> +30, further right)
    private static final double PARK_HEADING_DEG = 180.0;   // facing the red wall
    /** 12/30: park drive power for this auto (shared DRIVE_POWER is 0.95): at 0.95 the robot
     *  sometimes slid into the far wall at the end of the long run up the red side. */
    private static final double LR_PARK_POWER = 0.8;   // 12/30: 0.6 -> 0.8
    /** Robot center x with the flower bar touching the red wall (as the HR autos). */
    private static final double WALL_TOUCH_X = 12.8;

    // =================================================================================

    private static final String NAME = "1LRFH";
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
        // TESTING 12/29: flower bar DOWN at 0.50 for this auto only (shared value 0.70).
        // OFF (12/29: back to the shared 0.70). TO TURN ON: uncomment the next line.
        // intake.setFlowerEngagedPos(0.50);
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
        shooter.setHood(LR_PRELOAD_HOOD);    // 12/29: preload hood 1/3 up (was down)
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
                // 12/30: turret test OFF: feed FEED_S, then park.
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
        follower.followPath(buildPark(), LR_PARK_POWER, true);   // 12/30: 0.8 (was DRIVE_POWER 0.95)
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

    /** Step 4: flywheel to the second-shot speed, hood, Limelight to the audience pipeline;
     *  over to HIVE_PATH_X, then straight under the hive to the audience wall (tile row 1,
     *  y HIVE_SHOT_Y), facing the far wall (90) the whole way: no turn. */
    private void goToHiveShot() {
        shooter.setGateOpen(false);
        shooter.setSpeedPercent(LR_HIVE_SPEED_PERCENT);
        shooter.setHood(LR_HIVE_SHOT_HOOD);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.COLLECT);
        tagPipeline = RED_AUDIENCE_PIPELINE;
        Pose now = follower.getPose();
        double h = Math.toRadians(FLOWER_HEADING_DEG);
        double x = now.getX(), y = now.getY();
        Pose from = new Pose(x, y, h);
        // One smooth curve onto the hive path (slide right, bending in 12.6 in further down,
        // above the far hive leg), then straight under the hive to the audience wall (row 1).
        // 12/29: no turn any more (turning to 180 hit the legs / crossed the center line).
        Pose onPath = new Pose(HIVE_PATH_X, y - 12.6, h);
        Pose spot = new Pose(HIVE_PATH_X, HIVE_SHOT_Y, h);
        PathChain path = follower.pathBuilder()
                .addPath(new BezierCurve(from, new Pose(x + 5.0, y, h),
                        new Pose(HIVE_PATH_X, y - 1.6, h), onPath))
                .setConstantHeadingInterpolation(h)
                .addPath(new BezierLine(onPath, spot))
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
     *   - (12/30) on the audience side below the hive (the hive shot spot): AROUND the hive,
     *     along the audience wall to AROUND_X, up the red side, then to the lane;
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
        double park = Math.toRadians(PARK_HEADING_DEG);
        if (y < HIVE_NEAR_LEG_Y && x > AROUND_X + 1.0) {
            // 12/30: AUDIENCE side (the hive shot spot): go AROUND the hive, never between the
            // legs and the center line. Curve along the audience wall over to AROUND_X (no
            // corner stop), straight up the red side to PARK_Y, then to the lane turning to
            // face the red wall.
            Pose from = new Pose(x, y, h);
            Pose up = new Pose(AROUND_X, y + 20.0, h);
            // 12/30: the straight run up stops 16 in short of PARK_Y (was 6): 10 in less full-speed
            // travel (it slid into the far wall) and the turn to the red wall starts earlier.
            Pose top = new Pose(AROUND_X, PARK_Y - 16.0, h);
            return follower.pathBuilder()
                    .addPath(new BezierCurve(from, new Pose(AROUND_X, y, h), up))
                    .setConstantHeadingInterpolation(h)
                    .addPath(new BezierLine(up, top))
                    .setConstantHeadingInterpolation(h)
                    .addPath(new BezierLine(top, new Pose(LANE_X, PARK_Y, park)))
                    .setLinearHeadingInterpolation(h, park)
                    .setTimeoutConstraint(850.0)
                    .build();
        }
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
