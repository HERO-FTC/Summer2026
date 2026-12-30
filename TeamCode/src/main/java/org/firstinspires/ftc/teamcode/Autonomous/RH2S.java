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
 *  2HR  (red, 2026-12-28)                 Driver Station: "RH - 2S" (was "2HR")
 *  The RED copy of 2HB. In the game red starts on the AUDIENCE side, so every position is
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
 *  6. PARK: back down the lane to y = PARK_Y, then forward into the red wall (flower bar on
 *     it) and the pose X is set to WALL_TOUCH_X for the TeleOp hand-off ("2HR").
 *  FAILSAFE: at PARK_DEADLINE_S (last 5 s) it parks from wherever it is.
 *
 *  Tuned 2026-12-28: PRELOAD_TRIM_DEG 10.5, drive/garden/push power 0.95, lane x 26,
 *  park y 91.4. FAR_TRIM_DEG still 0.
 * =====================================================================================
 */
@Autonomous(name = "RH - 2S", group = "Pedro Pathing")   // 12/30: was "2HR"
public class RH2S extends OpMode {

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

    // ---- Park ----
    private static final double PARK_Y = 91.4;   //93.4    //96.4        // tuned 12/28; blue 47.6 turned was 96.4
    /** Robot center x with the flower bar touching the red wall (back of the robot about
     *  21.7 in from the red wall): 21.7 - 8.9 = 12.8 (blue 131.2 turned). */
    private static final double WALL_TOUCH_X = 12.8;

    // =================================================================================

    private static final String NAME = "2HR";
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
    private double firstSeenAt = -1, lastSeenAt = -1;
    private int mostTags = 0;

    private enum Phase {
        READY, SPINUP, PRELOAD_FEED, SWEEPING, GARDEN_HOLD, DRIVE_UP, SHOT_SPINUP,
        SHOT_FEED, PARKING, WALL_PUSH, FINISHED, TIMED_OUT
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

    private void goParkNow() {
        if (phase.ordinal() < Phase.SHOT_FEED.ordinal()) {
            shotText = String.format("SKIPPED: failsafe park at %.1f s%s", autoTimer.seconds(),
                    firstSeenAt < 0 ? " (tags never seen)" : "");
        } else if (phase == Phase.SHOT_FEED && phaseTimer.seconds() < FEED_S) {
            shotText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
        }
        if (follower.isBusy()) follower.breakFollowing();
        shooter.setGateOpen(false);
        shooter.setFlywheelOn(false);
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.OFF);
        follower.followPath(viaLane(PARK_Y), DRIVE_POWER, true);
        phase = Phase.PARKING;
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
        tagCam.setPipeline(RED_FAR_PIPELINE);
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
