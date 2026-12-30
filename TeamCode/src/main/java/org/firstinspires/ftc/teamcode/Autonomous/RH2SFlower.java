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
 *  2HR FLOWER  (red, 2026-12-28)          Driver Station: "RH - 2S + Flower" (was "2HR Flower")
 *  A copy of 2HR that picks up from FLOWER 2 after the far shot, before parking.
 *  Steps 1-5 are exactly as 2HR; steps 6-9 are new; step 10 is the 2HR park.
 *  ON now: 1-8b and 10. OFF: 9 (search for "TO TURN ON"). Each step that can be switched has a
 *  "TO TURN ON" / "TO TURN OFF" note: swap which lines are commented out there.
 *
 *  2HR is the RED copy of 2HB. In the game red starts on the AUDIENCE side, so every position is
 *  the blue one turned 180 deg around the field center (x -> 144 - x, y -> 144 - y,
 *  heading + 180), as the team's original 1HR was. Tested and tuned on the field 2026-12-28.
 *  The blue autos (1HB / 2HB) are this code turned 180 deg, with the same settings.
 *
 *  SHARED settings (robot size, preload timing / speed / trim, intake powers, garden, drive
 *  and push powers, second-shot and flower settings) are in config/AutoConstants: one change
 *  there changes all six autos. Turret aim numbers and the aim points are in RobotConstants
 *  (shared with the TeleOps); aiming uses components/AimMath.
 *  THIS file keeps only what is red / this-auto specific (section SETTINGS below).
 *
 *  Field: x 0 = red wall, x 144 = blue wall, y 0 = audience wall, y 144 = far wall.
 *
 *  1. START: facing the RED wall, LEFT side flush on the AUDIENCE wall, back of the robot on
 *     the tile seam 48 in from the red wall (front of the drive frame about 30 in from it).
 *  2. PRELOAD: flywheel on, turret aims at the RED AUDIENCE aim point (+ PRELOAD_TRIM_DEG);
 *     intake on at INTAKE_START_S, gate opens at GATE_OPEN_S, feeds FEED_S.
 *  3. GARDEN: gate closes, flywheel keeps running, intake collects; forward toward the red
 *     wall (SWEEP_MAX_S at most), then GARDEN_HOLD_S.
 *  4. DRIVE UP: back off to the lane x = LANE_X, straight up the field to y = FAR_SHOT_Y;
 *     turret aims at the RED FAR aim point; Limelight pipeline RED_FAR_PIPELINE (tags 30-33).
 *  5. FAR SHOT: only once a red far hive tag (30-33) was seen in the last TAG_RECENT_S;
 *     then flywheel at speed + turret still (or READY_MAX_S), gate open, feed.
 *  6. FLOWER 2 (ON): gate closes, flywheel KEEPS running, intake collects; STRAFE (no forward
 *     move) straight to (FLOWER_STRAFE_X, FLOWER_Y), 12 in short of the flower base.
 *     Flower 2 = on the red wall, center 48 in from the audience wall.
 *  7. FLOWER BAR DOWN (ON): flower bar to ENGAGED, wait FLOWER_BAR_DOWN_S.
 *     7b. SLOW DRIVE-IN (ON): slowly forward (FLOWER_POWER) to FLOWER_STOP_X (FLOWER_MAX_S
 *     at most).
 *  8. HOLD (ON): robot still, intake running, FLOWER_HOLD_S.
 *     8b. BACK OUT (ON): with the bar still DOWN, back out to (FLOWER_STRAFE_X, FLOWER_Y) at
 *     FLOWER_BACKOUT_POWER, then flower bar UP. Runs after step 8 (with step 8 OFF, the bar
 *     goes up at the flower).
 *  9. BACK TO THE FIRST SHOT SPOT + SHOOT (OFF): back to the lane, then to the start / preload
 *     spot; turret aims at the RED AUDIENCE aim point (+ PRELOAD_TRIM_DEG); Limelight pipeline
 *     RED_AUDIENCE_PIPELINE (tags 34-37). Shoots only if a hive tag is seen within
 *     RETURN_TAG_WAIT_S; if not, it skips the shot and parks.
 *  10. PARK (ON): back to the lane, up to y = PARK_Y, then forward into the red wall (flower
 *     bar on it) and the pose X is set to WALL_TOUCH_X for the TeleOp hand-off ("2HRF").
 *     When OFF, the robot stops where it is and everything turns off.
 *  FAILSAFE: at PARK_DEADLINE_S (last 5 s) it parks from wherever it is (with the park OFF:
 *  it stops where it is), also from the flower. The timeline is tight: with step 9 on as well,
 *  it will not all fit.
 *
 *  Tuned 2026-12-28: PRELOAD_TRIM_DEG 10.5, drive/garden/push power 0.95, lane x 26,
 *  park y 91.4, RED_FLOWER_GAP_IN -3. FAR_TRIM_DEG still 0.
 * =====================================================================================
 */
@Autonomous(name = "RH - 2S + Flower", group = "Pedro Pathing")   // 12/30: was "2HR Flower"
public class RH2SFlower extends OpMode {

    // =================================================================================
    //  SETTINGS  (this auto only; shared ones: config/AutoConstants)
    // =================================================================================

    // ---- Shared values come from config/AutoConstants (robot size, preload, intake powers,
    //      garden, drive / push, second shot, flower). Change them THERE. ----

    // ---- Start (red: blue start turned 180 deg) ----
    private static final double START_X = 48.0 - HALF_LENGTH;          // 39.1: back on the 48 in seam
    private static final double START_Y = HALF_WIDTH;                  // 8.2: left side on the audience wall
    private static final double HEADING_DEG = 180.0;                   // facing the red wall (whole auto)

    // ---- Garden: sweep toward the red wall ----
    private static final double GARDEN_END_X = GARDEN_END_FRONT_GAP_IN + HALF_LENGTH;   // 5.9

    // ---- Lane ----
    private static final double LANE_X = 26.0;              // robot center x on the lane. Tuned 12/28 (was 28)

    // ---- Drive up, far shot (aims at the RED FAR point, RobotConstants.Aim) ----
    private static final double FAR_SHOT_Y = 130.0;         // shot spot y on the lane (blue 14 turned)
    private static final double FAR_TRIM_DEG = 0.0;         // + = left. Tune on the field.
    private static final int    RED_FAR_PIPELINE = 0;       // Limelight pipeline, tags 30-33

    // ---- Flower 2 (on the red wall, center 48 in from the audience wall) ----
    private static final double FLOWER_Y = 48.0;
    /** Robot center x at the END of the slow drive-in: 6 - 3 + 4.5 + 8.9 = 16.4. */
    private static final double FLOWER_STOP_X = flowerCenterFromWall(RED_FLOWER_GAP_IN);
    /** Robot center x at the strafe spot (12 in short): 6 + 12 + 4.5 + 8.9 = 31.4. */
    private static final double FLOWER_STRAFE_X = flowerCenterFromWall(FLOWER_STRAFE_GAP_IN);

    // ---- Back to the first shot spot (step 9, OFF): START, RED AUDIENCE aim point ----
    private static final int    RED_AUDIENCE_PIPELINE = 1;   // Limelight pipeline, tags 34-37

    // ---- Park ----
    private static final double PARK_Y = 91.4;   //93.4    //96.4        // tuned 12/28; blue 47.6 turned was 96.4
    /** Robot center x with the flower bar touching the red wall (back of the robot about
     *  21.7 in from the red wall): 21.7 - 8.9 = 12.8 (blue 131.2 turned). */
    private static final double WALL_TOUCH_X = 12.8;

    // =================================================================================

    private static final String NAME = "2HRF";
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
    private String preloadAimText = "not aimed yet", farAimText = "not yet", shotText = "not yet";
    private String flowerText = "not yet", returnText = "OFF (step 9)";
    private int tagPipeline = RED_FAR_PIPELINE;
    private double firstSeenAt = -1, lastSeenAt = -1;
    private int mostTags = 0;

    private enum Phase {
        READY, SPINUP, PRELOAD_FEED, SWEEPING, GARDEN_HOLD, DRIVE_UP, SHOT_SPINUP,
        SHOT_FEED, FLOWER_DRIVE, FLOWER_BAR, FLOWER_IN, FLOWER_HOLD, FLOWER_BACKOUT, RETURN_DRIVE, RETURN_SPINUP, RETURN_FEED,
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
        telemetry.addData("Preload aim", preloadAimText);
        telemetry.addData("Far shot", shotText);
        telemetry.addData("Far aim", farAimText);
        telemetry.addData("Flower 2", flowerText);
        telemetry.addData("Back shot", returnText);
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
                    intake.setMode(Intake.Mode.OFF);
                    follower.followPath(viaLane(FAR_SHOT_Y), DRIVE_POWER, true);
                    phase = Phase.DRIVE_UP;
                }
                break;
            case DRIVE_UP:
                aimFarShot();
                if (!follower.isBusy()) {
                    phaseTimer.reset();
                    phase = Phase.SHOT_SPINUP;
                }
                break;
            case SHOT_SPINUP:
                aimFarShot();
                if (!tagsRecent()) {
                    shotText = String.format("WAITING for hive tags (parks at %.0f s if none)", PARK_DEADLINE_S);
                } else if ((shooter.isAtSpeed() && !turret.isMoving()) || phaseTimer.seconds() >= READY_MAX_S) {
                    shotText = String.format("SHOOTING at %.1f s (tags %s)", autoTimer.seconds(), tagCam.getIds());
                    shooter.setGateOpen(true);
                    intake.setMode(Intake.Mode.COLLECT);
                    intake.setFeeding(true);
                    phaseTimer.reset();
                    phase = Phase.SHOT_FEED;
                }
                break;
            case SHOT_FEED:
                aimFarShot();
                if (phaseTimer.seconds() >= FEED_S) goToFlower();
                break;
            case FLOWER_DRIVE:
                if (!follower.isBusy()) {
                    // Change 3: at the strafe spot, lower the flower bar, then wait for it.
                    intake.setFlowerEngaged(true);      // bar DOWN (comment out to keep it up)
                    flowerText = String.format("lowering the bar at %.1f s", autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.FLOWER_BAR;
                }
                break;
            case FLOWER_BAR:
                if (phaseTimer.seconds() >= FLOWER_BAR_DOWN_S) {
                    // ---- Step 7b: SLOW DRIVE-IN to (FLOWER_STOP_X, FLOWER_Y) (ON) ----
                    // TO TURN OFF: comment out the next 6 lines and uncomment the 2 under them.
                    Pose now = follower.getPose();
                    follower.followPath(line(now, pose(FLOWER_STOP_X, FLOWER_Y)), FLOWER_POWER, true);
                    flowerText = String.format("driving in at %.1f s (stop x %.1f)",
                            autoTimer.seconds(), FLOWER_STOP_X);
                    phaseTimer.reset();
                    phase = Phase.FLOWER_IN;
                    // flowerText = String.format("bar down at %.1f s (drive-in OFF)", autoTimer.seconds());
                    // goParkNow();
                }
                break;
            case FLOWER_IN:
                if (!follower.isBusy() || phaseTimer.seconds() >= FLOWER_MAX_S) {
                    if (follower.isBusy()) follower.breakFollowing();   // stopped short (base?)
                    flowerText = String.format("at the flower at %.1f s", autoTimer.seconds());

                    // ---- Step 8: HOLD with the intake running (ON) ----
                    // TO TURN OFF: comment out the next line and uncomment goParkNow() under it.
                    startFlowerHold();
                    // goParkNow();
                }
                break;
            case FLOWER_HOLD:
                if (phaseTimer.seconds() >= FLOWER_HOLD_S) {
                    // Step 8b: back out to the strafe spot with the bar still DOWN.
                    Pose now = follower.getPose();
                    follower.followPath(line(now, pose(FLOWER_STRAFE_X, FLOWER_Y)), FLOWER_BACKOUT_POWER, true);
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

                    // ---- Step 9: BACK TO THE FIRST SHOT SPOT, shoot if the hive is up (OFF) ----
                    // TO TURN ON: uncomment the next line and comment out goParkNow() under it.
                    // goToFirstShotSpot();
                    goParkNow();
                }
                break;
            case RETURN_DRIVE:
                aimPreload();
                if (!follower.isBusy()) {
                    returnText = String.format("at the spot at %.1f s, looking for hive tags 34-37",
                            autoTimer.seconds());
                    phaseTimer.reset();
                    phase = Phase.RETURN_SPINUP;
                }
                break;
            case RETURN_SPINUP:
                aimPreload();
                if (!tagsRecent()) {
                    if (phaseTimer.seconds() >= RETURN_TAG_WAIT_S) {
                        returnText = String.format("SKIPPED: hive not seen in %.1f s", RETURN_TAG_WAIT_S);
                        goParkNow();
                    }
                } else if ((shooter.isAtSpeed() && !turret.isMoving()) || phaseTimer.seconds() >= READY_MAX_S) {
                    returnText = String.format("SHOOTING at %.1f s (tags %s)", autoTimer.seconds(), tagCam.getIds());
                    shooter.setGateOpen(true);
                    intake.setMode(Intake.Mode.COLLECT);
                    intake.setFeeding(true);
                    phaseTimer.reset();
                    phase = Phase.RETURN_FEED;
                }
                break;
            case RETURN_FEED:
                aimPreload();
                if (phaseTimer.seconds() >= FEED_S) goParkNow();
                break;
            case PARKING:
                if (!follower.isBusy()) {
                    Pose now = follower.getPose();
                    follower.followPath(line(now, pose(WALL_TOUCH_X - PUSH_PAST_IN, now.getY())),
                            PUSH_POWER, true);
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

    /** Step 6, after the far shot: gate closed, flywheel KEEPS running, keep collecting,
     *  strafe down to (FLOWER_STRAFE_X, FLOWER_Y). */
    private void goToFlower() {
        shooter.setGateOpen(false);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.COLLECT);
        // Change 2: strafe straight down to the strafe spot (not via the lane).
        follower.followPath(line(follower.getPose(), pose(FLOWER_STRAFE_X, FLOWER_Y)), DRIVE_POWER, true);
        flowerText = String.format("strafing down at %.1f s", autoTimer.seconds());
        phase = Phase.FLOWER_DRIVE;
    }

    /** Step 8 (OFF until called): robot still at the flower, intake running. */
    private void startFlowerHold() {
        flowerText = String.format("picking up at %.1f s", autoTimer.seconds());
        phaseTimer.reset();
        phase = Phase.FLOWER_HOLD;
    }

    /** Step 9 (OFF until called): back to the lane, then to the start / preload spot, still
     *  facing the red wall. Flywheel is still running; Limelight to the red audience pipeline. */
    private void goToFirstShotSpot() {
        intake.setFlowerEngaged(false);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.COLLECT);
        tagPipeline = RED_AUDIENCE_PIPELINE;
        Pose now = follower.getPose();
        Pose from = pose(now.getX(), now.getY());
        Pose laneHere = pose(LANE_X, now.getY());
        PathChain back = Math.abs(now.getX() - LANE_X) < 1.0
                ? line(from, start)
                : follower.pathBuilder()
                        .addPath(new BezierLine(from, laneHere))
                        .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
                        .addPath(new BezierLine(laneHere, start))
                        .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
                        .setTimeoutConstraint(850.0)
                        .build();
        follower.followPath(back, DRIVE_POWER, true);
        returnText = String.format("driving back at %.1f s", autoTimer.seconds());
        phase = Phase.RETURN_DRIVE;
    }

    private void goParkNow() {
        if (phase == Phase.FLOWER_DRIVE || phase == Phase.FLOWER_BAR || phase == Phase.FLOWER_IN
                || phase == Phase.FLOWER_BACKOUT
                || (phase == Phase.FLOWER_HOLD && phaseTimer.seconds() < FLOWER_HOLD_S)) {
            flowerText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
        } else if (phase == Phase.RETURN_DRIVE || phase == Phase.RETURN_SPINUP
                || (phase == Phase.RETURN_FEED && phaseTimer.seconds() < FEED_S)) {
            returnText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
        } else if (phase.ordinal() < Phase.SHOT_FEED.ordinal()) {
            flowerText = "SKIPPED (failsafe park)";
            shotText = String.format("SKIPPED: failsafe park at %.1f s%s", autoTimer.seconds(),
                    firstSeenAt < 0 ? " (tags never seen)" : "");
        } else if (phase == Phase.SHOT_FEED) {
            flowerText = "SKIPPED (failsafe park)";
            if (phaseTimer.seconds() < FEED_S) {
                shotText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
            }
        }
        if (follower.isBusy()) follower.breakFollowing();
        shooter.setGateOpen(false);
        shooter.setFlywheelOn(false);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.OFF);
        intake.setFlowerEngaged(false);      // flower bar UP: it is what touches the wall

        // ---- Step 10: PARK as 2HR (ON) ----
        // TO TURN OFF (robot just stops where it is): comment out the next 2 lines and
        // uncomment finish(...) under them.
        follower.followPath(viaLane(PARK_Y), DRIVE_POWER, true);
        phase = Phase.PARKING;
        // finish(Phase.FINISHED);
    }

    // ---- Paths (always facing the red wall) --------------------------------------------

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

    /** From where the robot is now: over to the lane (if not on it), then along it to y. */
    private PathChain viaLane(double y) {
        Pose now = follower.getPose();
        Pose from = pose(now.getX(), now.getY());
        Pose laneHere = pose(LANE_X, now.getY());
        Pose laneEnd = pose(LANE_X, y);
        if (Math.abs(now.getX() - LANE_X) < 1.0) {
            return follower.pathBuilder()
                    .addPath(new BezierLine(from, laneEnd))
                    .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
                    .setTimeoutConstraint(850.0)
                    .build();
        }
        return follower.pathBuilder()
                .addPath(new BezierLine(from, laneHere))
                .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
                .addPath(new BezierLine(laneHere, laneEnd))
                .setConstantHeadingInterpolation(Math.toRadians(HEADING_DEG))
                .setTimeoutConstraint(850.0)
                .build();
    }

    // ---- Aim (same math as the TeleOp, with this file's numbers) -------------------

    private void aimPreload() {
        preloadAimText = aimAt(RobotConstants.Aim.RED_AUDIENCE_AIM_X, RobotConstants.Aim.RED_AUDIENCE_AIM_Y, PRELOAD_TRIM_DEG);
    }

    private void aimFarShot() {
        farAimText = aimAt(RobotConstants.Aim.RED_FAR_AIM_X, RobotConstants.Aim.RED_FAR_AIM_Y, FAR_TRIM_DEG);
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
        tagCam.setPipeline(tagPipeline);     // far (0) until step 9 switches to audience (1)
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
