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
import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotHardware;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import static org.firstinspires.ftc.teamcode.config.AutoConstants.*;

/*
 * =====================================================================================
 *  1HR  (red, 2026-12-28)                 Driver Station: "RH - S" (was "1HR")
 *  The RED copy of 1HB. In the game red starts on the AUDIENCE side, so every position is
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
 *  3. GARDEN: gate closes, flywheel OFF, intake collects; forward toward the red wall
 *     (SWEEP_MAX_S at most), then GARDEN_HOLD_S.
 *  4. PARK: back off to the lane x = LANE_X, up to y = PARK_Y, then forward into the red
 *     wall (flower bar on it) and the pose X is set to WALL_TOUCH_X for the TeleOp
 *     hand-off ("1HR").
 *
 *  Tuned 2026-12-28: PRELOAD_TRIM_DEG 10.5, drive/garden/push power 0.95, lane x 26,
 *  park y 91.4.
 * =====================================================================================
 */
@Autonomous(name = "RH - S", group = "Pedro Pathing")   // 12/30: was "1HR"
public class RHS extends OpMode {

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

    // ---- Park ----
    private static final double PARK_Y = 91.4;   //93.4    //96.4        // tuned 12/28; blue 47.6 turned was 96.4
    /** Robot center x with the flower bar touching the red wall (back of the robot about
     *  21.7 in from the red wall): 21.7 - 8.9 = 12.8 (blue 131.2 turned). */
    private static final double WALL_TOUCH_X = 12.8;

    // =================================================================================

    private static final String NAME = "1HR";
    private final Pose start = pose(START_X, START_Y);

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private Follower follower;
    private RobotHardware hw;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private Phase phase = Phase.READY;
    private String preloadAimText = "not aimed yet";

    private enum Phase {
        READY, SPINUP, PRELOAD_FEED, SWEEPING, GARDEN_HOLD, PARKING, WALL_PUSH, FINISHED, TIMED_OUT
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

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData(NAME + " pose", follower.getPose());
        hw.addTelemetry(telemetry);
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
                advancePhase();
            }
        }
        shooter.update();
        intake.update();
        turret.update();

        telemetry.addData(NAME, "%s  (%.1f s)", phase, autoTimer.seconds());
        telemetry.addData("Pose", follower.getPose());
        telemetry.addData("Preload aim", preloadAimText);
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
                    shooter.setGateOpen(false);
                    shooter.setFlywheelOn(false);        // 1HR: flywheel off after the preload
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
                    follower.followPath(viaLane(PARK_Y), DRIVE_POWER, true);
                    phase = Phase.PARKING;
                }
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
        if (follower != null) follower.breakFollowing();
    }
}
