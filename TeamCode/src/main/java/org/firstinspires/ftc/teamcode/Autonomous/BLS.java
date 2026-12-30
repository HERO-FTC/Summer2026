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
 *  1LB  (BLUE, AUDIENCE side, 2026-12-29)   Driver Station: "BL - S" (was "1LB")
 *  Blue copy of 1LR: preload only (if the hive is seen), then park. Blue is NOT a mirror of
 *  red: every position here is 1LR's turned 180 deg around the field center
 *  (x -> 144 - x, y -> 144 - y, heading + 180), so the robot moves the same way relative
 *  to itself and the turret turns the same way as in 1LR.
 *
 *  SHARED settings are in config/AutoConstants; aim points in RobotConstants; aiming uses
 *  components/AimMath. THIS file keeps only what is 1LB specific (SETTINGS below).
 *
 *  Field: x 0 = red wall, x 144 = blue wall, y 0 = audience wall, y 144 = far wall.
 *
 *  1. START (photo 12/29): facing the BLUE wall (0 deg), RIGHT side flush on the AUDIENCE
 *     wall, BACK of the robot on the center line (x 72). The blue audience-wall flower
 *     (center 48 in from the blue wall, x 96) is in front of the robot. Robot center (80.9, 8.2).
 *  2. PRELOAD: flywheel on (LR_SHOOTER_SPEED_PERCENT), hood LR_SHOT_HOOD, turret aims at the
 *     BLUE AUDIENCE aim point (+ LR_PRELOAD_TRIM_DEG); Limelight pipeline 2 (tags 38-41).
 *     Intake on at INTAKE_START_S. From LR_GATE_OPEN_S on, it shoots as soon as a blue
 *     audience hive tag was seen in the last TAG_RECENT_S: gate open, feed FEED_S.
 *     No tag by LR_TAG_WAIT_DEADLINE_S: the preload is skipped and it parks.
 *  3. PARK (as 1LR, one smooth drive): off the audience wall (clear of the flower), curving
 *     right to (LANE_X, PARK_Y), then straight on into the BLUE wall in the same drive, in
 *     the blue loading zone (white lines along the blue wall). Once within PUSH_START_IN of
 *     the wall it pushes for up to PUSH_S, then the pose X is set to WALL_TOUCH_X for the
 *     TeleOp hand-off ("1LB").
 *  FAILSAFE: at PARK_DEADLINE_S (AutoConstants, 25 s) it parks from wherever it is.
 *
 *  First version 12/29: speed / hood / trim copied from 1LR; the shot is about 55 in (1LR's
 *  is about 46 in), so it may need more speed. PARK_Y is 1LR's turned around: check it
 *  against the white lines.
 * =====================================================================================
 */
@Autonomous(name = "BL - S", group = "Pedro Pathing")   // 12/30: was "1LB"
public class BLS extends OpMode {

    // =================================================================================
    //  SETTINGS  (this auto only; shared ones: config/AutoConstants)
    // =================================================================================

    // ---- Start: facing the blue wall, right side on the audience wall, back on the center line ----
    private static final double START_X = 72.0 + HALF_LENGTH;                             // 80.9
    private static final double START_Y = HALF_WIDTH;                                     // 8.2
    private static final double START_HEADING_DEG = 0.0;        // facing the blue wall

    // ---- Preload (1LB only) ----
    /** Flywheel speed. Copied from 1LR (48%); this shot is about 55 in, 1LR's about 46 in. */
    private static final int    LR_SHOOTER_SPEED_PERCENT = 48;
    /** Preload aim trim, + = left. -18 as 1LR: the turret turns about 77 deg LEFT here, like
     *  1LR's about 81 deg left (the start is 1LR's turned around, not mirrored). */
    private static final double LR_PRELOAD_TRIM_DEG = -6.0;   // 12/29: -18 shot about 5 in right of the hive: 12 deg (about 12 in) left
    /** Earliest preload shot, seconds after PLAY (as 1LR). */
    private static final double LR_GATE_OPEN_S = 6.0;
    /** Preload hood: 0.52 = all the way DOWN, 0.00 = all the way UP. 50% up, as 1LR. */
    private static final double LR_SHOT_HOOD = 0.26;
    private static final int    BLUE_AUDIENCE_PIPELINE = 2;     // Limelight pipeline, tags 38-41
    /** Give up waiting for a hive tag at this time (seconds after PLAY) and park. */
    private static final double LR_TAG_WAIT_DEADLINE_S = 25.0;

    // ---- Park: blue loading zone along the blue wall (1LR's park turned around) ----
    /** First the robot moves off the audience wall to at least this y, clear of the flower. */
    private static final double CLEAR_Y = 24.0;                 // 1LR: 120
    private static final double LANE_X = 118.0;                 // 1LR: 26
    /** Park curve shape from the start: first control point straight off the audience wall
     *  at y CURVE_UP_Y, second at (CURVE_IN_X, PARK_Y). */
    private static final double CURVE_UP_Y = 32.0;              // 1LR: 112
    private static final double CURVE_IN_X = 94.0;              // 1LR: 50
    /** The wall push (timer) starts once the robot center is within this of WALL_TOUCH_X. */
    private static final double PUSH_START_IN = 3.0;
    private static final double PARK_Y = 144.0 - (91.4 + 30.0); // 22.6: 1LR's 121.4 turned around
    private static final double PARK_HEADING_DEG = 0.0;         // facing the blue wall
    /** Robot center x with the flower bar touching the blue wall. */
    private static final double WALL_TOUCH_X = 144.0 - 12.8;    // 131.2

    // =================================================================================

    private static final String NAME = "1LB";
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
        tagCam.start(BLUE_AUDIENCE_PIPELINE);     // camera only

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
                    goParkNow();
                }
                break;
            case PARKING:
                // The park drive runs on into the wall; the push timer starts near the wall.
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

    /** From where the robot is: off the audience wall (clear of the flower), then to
     *  (LANE_X, PARK_Y) facing the blue wall, then on into the blue wall. */
    private PathChain buildPark() {
        Pose now = follower.getPose();
        double h = Math.atan2(Math.sin(now.getHeading()), Math.cos(now.getHeading()));   // -180..180: never the long way round
        double park = Math.toRadians(PARK_HEADING_DEG);
        Pose from = new Pose(now.getX(), now.getY(), h);
        Pose lane = new Pose(LANE_X, PARK_Y, park);
        Pose wall = new Pose(WALL_TOUCH_X + PUSH_PAST_IN, PARK_Y, park);   // past the wall: pushes
        com.pedropathing.paths.PathBuilder b = follower.pathBuilder();
        if (now.getY() < CLEAR_Y - 1.0) {
            // From the start area: one curve, off the audience wall first, bending right to the lane.
            b.addPath(new BezierCurve(from, new Pose(now.getX(), CURVE_UP_Y, h),
                            new Pose(CURVE_IN_X, PARK_Y, park), lane))
             .setLinearHeadingInterpolation(h, park);
        } else {
            b.addPath(new BezierLine(from, lane))
             .setLinearHeadingInterpolation(h, park);
        }
        // Straight on into the blue wall in the same drive (same direction: no stop).
        b.addPath(new BezierLine(lane, wall))
         .setConstantHeadingInterpolation(park);
        return b.setTimeoutConstraint(500.0).build();
    }

    // ---- Aim (AimMath: same math and RobotConstants numbers as the TeleOp) -------------

    private void aimPreload() {
        preloadAimText = aimAt(RobotConstants.Aim.BLUE_AUDIENCE_AIM_X, RobotConstants.Aim.BLUE_AUDIENCE_AIM_Y,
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
        tagCam.setPipeline(BLUE_AUDIENCE_PIPELINE);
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
