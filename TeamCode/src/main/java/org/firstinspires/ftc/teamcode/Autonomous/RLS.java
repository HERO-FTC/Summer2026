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
 *  1LR  (red, FAR side, 2026-12-29)        Driver Station: "RL - S" (was "1LR")
 *  Red low-side auto: preload only (if the hive is seen), then park.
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
 *  3. PARK (12/29: one smooth drive, no stops): from the start it first moves away from the far
 *     wall (clear of the flower) and curves left to (LANE_X, PARK_Y), then carries straight on
 *     into the red wall in the same drive (DRIVE_POWER). Once it is within PUSH_START_IN of the
 *     wall it pushes for up to PUSH_S, then the pose X is set to WALL_TOUCH_X for the TeleOp
 *     hand-off ("1LR"). PARK_Y = 2HR park y 91.4 + 30 in (12/29), so both red robots fit side by side.
 *  FAILSAFE: at PARK_DEADLINE_S (AutoConstants, 25 s) it parks from wherever it is.
 *  TIMING: the park takes about 5 s (the drive + up to PUSH_S of wall push). Parking at 25 s
 *  can be cut by the 30 s end before the push finishes; if that happens, lower
 *  LR_TAG_WAIT_DEADLINE_S (for example 22).
 *
 *  Guesses: LR_SHOOTER_SPEED_PERCENT (51%, tuned
 *  for 55-62 in; this shot is about 46 in, the TeleOp table uses about 50%), and
 *  LR_PRELOAD_TRIM_DEG (0).
 * =====================================================================================
 */
@Autonomous(name = "RL - S", group = "Pedro Pathing")   // 12/30: was "1LR"
public class RLS extends OpMode {

    // =================================================================================
    //  SETTINGS  (this auto only; shared ones: config/AutoConstants)
    // =================================================================================

    // ---- Start: facing the red wall, right side on the far wall, back on the center line ----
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
    /** Earliest preload shot, seconds after PLAY (LR only; the shared GATE_OPEN_S is 3). */
    private static final double LR_GATE_OPEN_S = 6.0;           // 12/29: 3 -> 4 -> 6
    /** Preload hood: 0.52 = all the way DOWN, 0.00 = all the way UP (smaller = higher).
     *  12/29: 1/3 up (0.35), as 1LR Flower Return. Back down for the park. */
    private static final double LR_SHOT_HOOD = 0.26;  // 12/29: 50% up: 0.52 - 0.50 * 0.52 = 0.26 (tried 3/4 up 0.13, 60% up 0.21)
    private static final int    RED_FAR_PIPELINE = 0;           // Limelight pipeline, tags 30-33
    /** Give up waiting for a hive tag at this time (seconds after PLAY) and park.
     *  1LR only: change it here without touching the HR failsafe. */
    private static final double LR_TAG_WAIT_DEADLINE_S = 25.0;

    // ---- Park: red loading zone, 17 in toward the far wall from the 2HR park ----
    /** First leg: straight toward the audience wall to this y, so the robot is clear of the
     *  flower before it moves sideways or turns (robot edge at most 120 + 12.1 = 132.1, flower
     *  base from 138). */
    private static final double CLEAR_Y = 120.0;
    private static final double LANE_X = 26.0;      // where the curve ends, as the red lane
    /** Park curve shape (from the start): first control point straight off the far wall at
     *  y = CURVE_DOWN_Y, second at (CURVE_IN_X, PARK_Y). Keeps the robot about 7 in clear of
     *  flower 1 and never below y 119.6. */
    private static final double CURVE_DOWN_Y = 112.0;
    private static final double CURVE_IN_X = 50.0;
    /** The wall push (timer) starts once the robot center is within this of WALL_TOUCH_X.
     *  The push is part of the park drive, so it runs at DRIVE_POWER (PUSH_POWER is not used
     *  in 1LR; both are 0.95 now). */
    private static final double PUSH_START_IN = 3.0;
    private static final double PARK_Y = 91.4 + 30.0;   // 121.4: 2HR park y + 30 in (12/29: +17 -> +20 -> +25 -> +30, further right)
    private static final double PARK_HEADING_DEG = 180.0;   // facing the red wall
    /** Robot center x with the flower bar touching the red wall (as the HR autos). */
    private static final double WALL_TOUCH_X = 12.8;

    // =================================================================================

    private static final String NAME = "1LR";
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
    private String preloadAimText = "not aimed yet", shotText = "not yet";
    private double firstSeenAt = -1, lastSeenAt = -1;
    private int mostTags = 0;

    private enum Phase {
        READY, SPINUP, PRELOAD_FEED, PARKING, WALL_PUSH, FINISHED, TIMED_OUT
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
        shooter.setHood(LR_SHOT_HOOD);       // 12/29: preload hood 1/3 up (was down)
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
                    goParkNow();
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

    // ---- Park -----------------------------------------------------------------------

    private boolean isParkingOrDone() {
        return phase == Phase.PARKING || phase == Phase.WALL_PUSH
                || phase == Phase.FINISHED || phase == Phase.TIMED_OUT;
    }

    /** Preload done, skipped or cut by the failsafe: everything off, then the park drive. */
    private void goParkNow() {
        if (phase == Phase.PRELOAD_FEED && phaseTimer.seconds() < FEED_S) {
            shotText += String.format("  (cut short at %.1f s by the failsafe)", autoTimer.seconds());
        } else if (phase == Phase.SPINUP) {
            shotText = String.format("SKIPPED: no hive tag, parked at %.1f s%s", autoTimer.seconds(),
                    firstSeenAt < 0 ? " (tags never seen)" : "");
        }
        if (follower.isBusy()) follower.breakFollowing();
        shooter.setGateOpen(false);
        shooter.setFlywheelOn(false);
        shooter.resetHood();                 // hood back down for the park
        intake.setFeeding(false);
        intake.setMode(Intake.Mode.OFF);
        follower.followPath(buildPark(), DRIVE_POWER, true);
        phase = Phase.PARKING;
    }

    /** From where the robot is: straight toward the audience wall to CLEAR_Y (same heading,
     *  clear of the flower), then to (LANE_X, PARK_Y) turning to face the red wall. */
    private PathChain buildPark() {
        Pose now = follower.getPose();
        double h = now.getHeading();
        double park = Math.toRadians(PARK_HEADING_DEG);
        Pose from = new Pose(now.getX(), now.getY(), h);
        Pose lane = new Pose(LANE_X, PARK_Y, park);
        Pose wall = new Pose(WALL_TOUCH_X - PUSH_PAST_IN, PARK_Y, park);   // past the wall: pushes
        com.pedropathing.paths.PathBuilder b = follower.pathBuilder();
        if (now.getY() > CLEAR_Y + 1.0) {
            // From the start area: one curve, off the far wall first, bending left to the lane.
            b.addPath(new BezierCurve(from, new Pose(now.getX(), CURVE_DOWN_Y, h),
                            new Pose(CURVE_IN_X, PARK_Y, park), lane))
             .setLinearHeadingInterpolation(h, park);
        } else {
            b.addPath(new BezierLine(from, lane))
             .setLinearHeadingInterpolation(h, park);
        }
        // Straight on into the red wall in the same drive (same direction: no stop).
        b.addPath(new BezierLine(lane, wall))
         .setConstantHeadingInterpolation(park);
        return b.setTimeoutConstraint(500.0).build();
    }

    // ---- Aim (AimMath: same math and RobotConstants numbers as the TeleOp) -------------

    private void aimPreload() {
        preloadAimText = aimAt(RobotConstants.Aim.RED_FAR_AIM_X, RobotConstants.Aim.RED_FAR_AIM_Y,
                LR_PRELOAD_TRIM_DEG);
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
