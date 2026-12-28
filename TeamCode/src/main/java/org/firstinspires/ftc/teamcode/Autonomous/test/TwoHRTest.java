package org.firstinspires.ftc.teamcode.Autonomous.test;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.components.Shooter;
import org.firstinspires.ftc.teamcode.components.TagCamera;
import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.RobotHardware;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/*
 * =====================================================================================
 *  2HR TEST  (red, 2026-12-28)            Driver Station: "2HR (test)"
 *  The RED copy of 2HB. In the game red starts on the AUDIENCE side, so every position is
 *  the blue one turned 180 deg around the field center (x -> 144 - x, y -> 144 - y,
 *  heading + 180), as the team's original 1HR was. For teammates to test; once it works it
 *  moves out of test/ and its numbers go where the blue ones are.
 *
 *  ALL positions, times, speeds, intake powers and aim numbers are in THIS file (section
 *  SETTINGS below).
 *  Change them here only; nothing in RobotConstants is used for this auto.
 *  (The hardware parts, the turret's angle table and the robot's Pedro settings are shared.)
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
 *  Not tested yet. Untested guesses: PRELOAD_TRIM_DEG / FAR_TRIM_DEG (start at 0) and the
 *  flywheel speed (51% as blue; the preload here is about 59 in, the TeleOp table says 52%).
 * =====================================================================================
 */
@Autonomous(name = "2HR (test)", group = "v3 Test")
public class TwoHRTest extends OpMode {

    // =================================================================================
    //  SETTINGS  (all numbers for this auto)
    // =================================================================================

    // ---- Robot size (inches) ----
    private static final double HALF_LENGTH = 8.9;      // drive frame 17.8 long
    private static final double HALF_WIDTH  = 8.2;      // drive frame 16.4 wide
    private static final double FLOWER_BAR_OUT = 4.5;   // flower bar past the front of the frame

    // ---- Start (red: blue start turned 180 deg) ----
    private static final double START_X = 48.0 - HALF_LENGTH;          // 39.1: back on the 48 in seam
    private static final double START_Y = HALF_WIDTH;                  // 8.2: left side on the audience wall
    private static final double HEADING_DEG = 180.0;                   // facing the red wall (whole auto)

    // ---- Timing (seconds after PLAY) and flywheel ----
    private static final double AUTO_LIMIT_S = 30.0;
    private static final int    SHOOTER_SPEED_PERCENT = 51;   // whole auto (51% = 3060 rpm)
    private static final double INTAKE_START_S = 2.0;
    private static final double GATE_OPEN_S = 3.0;
    private static final double FEED_S = 3.0;                 // preload and far shot

    // ---- Intake powers (this auto only; TeleOp and the blue autos use RobotConstants) ----
    private static final double INTAKE_POWER = 0.99;              // front intake while collecting
    private static final double INTAKE2_COLLECT_FRACTION = 0.20;  // intake2 while collecting (x INTAKE_POWER)
    private static final double INTAKE2_FEED_POWER = 0.99;        // intake2 while feeding (gate open)

    // ---- Aim ----
    /** Preload from the audience side: RED AUDIENCE aim point (about 59 in away, turret
     *  about -124 deg real). */
    private static final double RED_AUDIENCE_AIM_X = 65.3, RED_AUDIENCE_AIM_Y = 60.8;
    /** Second shot from the far side: RED FAR aim point (about 47 in, turret about +132). */
    private static final double RED_FAR_AIM_X = 56.0, RED_FAR_AIM_Y = 91.7;
    private static final double PRELOAD_TRIM_DEG = 0.0;        // + = left. Tune on the field.
    private static final double FAR_TRIM_DEG = 0.0;            // + = left. Tune on the field.
    /** Turret correction (same values as the TeleOp on 2026-12-28): real angle =
     *  SCALE x table angle - OFFSET. Pivot = turret turning center from the robot center. */
    private static final double TURRET_AIM_OFFSET_DEG = 5.3;
    private static final double TURRET_AIM_SCALE = 0.972;
    private static final double TURRET_PIVOT_FORWARD_IN = 8.2;
    private static final double TURRET_PIVOT_LEFT_IN = -1.4;
    /** Turret servo safe range (tr). Outside it the turret stops at the limit ("AT LIMIT"). */
    private static final double TURRET_SAFE_MIN = 0.05, TURRET_SAFE_MAX = 0.95;

    // ---- Garden ----
    /** Front of the drive frame stops this far from the red wall (negative = past it on
     *  paper; the wall stops the robot and SWEEP_MAX_S ends the sweep). */
    private static final double GARDEN_END_FRONT_GAP_IN = -3.0;
    private static final double GARDEN_END_X = GARDEN_END_FRONT_GAP_IN + HALF_LENGTH;   // 5.9
    private static final double GARDEN_POWER = 0.40;
    private static final double SWEEP_MAX_S = 3.0;
    private static final double GARDEN_HOLD_S = 2.0;

    // ---- Drive up, far shot ----
    private static final double LANE_X = 28.0;              // robot center x on the lane (blue 116 turned)
    private static final double FAR_SHOT_Y = 130.0;         // shot spot y on the lane (blue 14 turned)
    private static final double DRIVE_POWER = 0.60;
    private static final int    RED_FAR_PIPELINE = 0;       // Limelight pipeline, tags 30-33
    private static final double TAG_RECENT_S = 0.5;
    private static final double READY_MAX_S = 2.0;

    // ---- Park ----
    private static final double PARK_Y = 96.4;               // blue 47.6 turned (team's old 1HR end y)
    /** Robot center x with the flower bar touching the red wall (back of the robot about
     *  21.7 in from the red wall): 21.7 - 8.9 = 12.8 (blue 131.2 turned). */
    private static final double WALL_TOUCH_X = 12.8;
    private static final double PUSH_PAST_IN = 2.0;
    private static final double PUSH_S = 2.5;
    private static final double PUSH_POWER = 0.30;
    private static final double PARK_DEADLINE_S = 25.0;     // failsafe: park from here on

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
        telemetry.addData(NAME + " (test) pose", follower.getPose());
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
        preloadAimText = aimAt(RED_AUDIENCE_AIM_X, RED_AUDIENCE_AIM_Y, PRELOAD_TRIM_DEG);
    }

    private void aimFarShot() {
        farAimText = aimAt(RED_FAR_AIM_X, RED_FAR_AIM_Y, FAR_TRIM_DEG);
    }

    /** Points the turret at (ax, ay) from the current pose; returns a telemetry line. */
    private String aimAt(double ax, double ay, double trimDeg) {
        Pose p = follower.getPose();
        if (p == null) return "no pose";
        double x = p.getX(), y = p.getY(), h = p.getHeading();
        double f = TURRET_PIVOT_FORWARD_IN, l = TURRET_PIVOT_LEFT_IN;
        double px = x + f * Math.cos(h) - l * Math.sin(h);
        double py = y + f * Math.sin(h) + l * Math.cos(h);
        double bearing = Math.toDegrees(Math.atan2(ay - py, ax - px));
        double real = wrapDeg(bearing - Math.toDegrees(h)) + trimDeg;            // + = left
        double table = (real + TURRET_AIM_OFFSET_DEG) / TURRET_AIM_SCALE;
        double lo = Turret.angleForPosition(TURRET_SAFE_MIN), hi = Turret.angleForPosition(TURRET_SAFE_MAX);
        double cmd = Math.max(lo, Math.min(hi, table));
        turret.setPosition(Turret.positionForAngle(cmd));
        return String.format("(%.1f, %.1f)  turret %.1f deg real (trim %+.1f)  tr %.3f%s",
                ax, ay, real, trimDeg, turret.getPosition(), cmd != table ? "  AT LIMIT" : "");
    }

    private static double wrapDeg(double d) {
        d = d % 360.0;
        if (d > 180.0) d -= 360.0;
        if (d <= -180.0) d += 360.0;
        return d;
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
