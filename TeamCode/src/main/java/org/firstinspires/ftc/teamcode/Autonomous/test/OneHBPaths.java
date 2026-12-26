package org.firstinspires.ftc.teamcode.Autonomous.test;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.RobotHardware;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/*
 * 1HB Paths (2026-12-24): drives ONLY the OneHB paths, to test driving on its own.
 *  - Same start pose, sweep and crossing paths, and the same powers as OneHB.
 *  - No shooter, no intake motors, no turret. The only thing it controls besides the
 *    drive is the flower bar: it is sent UP after PLAY (nothing moves in INIT).
 *  - Starts the sweep right at PLAY (no preload shot first).
 */
// 2026-12-26: hidden from the Driver Station while we work on the turret.
// Delete the @Disabled line below to show it again.
@Disabled
@Autonomous(name = "1HB Paths", group = "Pedro Pathing")
public class OneHBPaths extends OpMode {
    private static final double AUTO_LIMIT_SECONDS = 30.0;
    private static final double GARDEN_HOLD_SECONDS = 1.0;
    private static final double DRIVE_POWER = 0.90;

    // Same poses as OneHB (from the OneDrive copy of 2-Tip-Blue.pp).
    private final Pose start = new Pose(120.66408726723328, 131.00771577421918, Math.toRadians(0.0));
    private final Pose gardenEnd = new Pose(131.152524817945, 131.00771577421918, Math.toRadians(0.0));
    private final Pose end = new Pose(132.875, 47.58697795, Math.toRadians(0.0));

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private Follower follower;
    private RobotHardware hw;
    private Intake intake;          // used only for the flower bar; intake motors stay off
    private PathChain sweep;
    private PathChain crossing;
    private Phase phase = Phase.READY;

    @Override
    public void init() {
        hw = new RobotHardware(hardwareMap);
        intake = new Intake(hw);
        intake.init();              // motors at 0; flower bar UP is sent after PLAY

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        sweep = follower.pathBuilder()
                .addPath(new BezierLine(start, gardenEnd))
                .setConstantHeadingInterpolation(start.getHeading())
                .setTimeoutConstraint(500.0)
                .build();
        crossing = follower.pathBuilder()
                .addPath(new BezierCurve(gardenEnd, new Pose(105.0, 30.0), end))
                .setLinearHeadingInterpolation(gardenEnd.getHeading(), end.getHeading())
                .setTimeoutConstraint(850.0)
                .build();
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("1HB Paths pose", follower.getPose());
        hw.addTelemetry(telemetry);     // lists any missing devices
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        phaseTimer.reset();
        follower.followPath(sweep, RobotConstants.Auto.GARDEN_PICKUP_POWER, true);
        phase = Phase.SWEEPING;
    }

    @Override
    public void loop() {
        hw.clearBulkCache();

        if (phase != Phase.FINISHED && phase != Phase.TIMED_OUT) {
            if (autoTimer.seconds() >= AUTO_LIMIT_SECONDS) {
                finish(Phase.TIMED_OUT);
            } else {
                follower.update();
                savePose();                 // hand the pose to TeleOp (config/PoseStorage)
                advancePhase();
            }
        }

        intake.update();            // mode OFF: motors 0, flower bar UP

        telemetry.addData("1HB Paths", phase);
        telemetry.addData("Pose", follower.getPose());
        telemetry.addData("Time", "%.1f s", autoTimer.seconds());
        intake.addTelemetry(telemetry);
        telemetry.update();
    }

    private void advancePhase() {
        switch (phase) {
            case SWEEPING:
                if (!follower.isBusy()) {
                    phaseTimer.reset();
                    phase = Phase.GARDEN_HOLD;
                }
                break;
            case GARDEN_HOLD:
                if (phaseTimer.seconds() >= GARDEN_HOLD_SECONDS) {
                    follower.followPath(crossing, DRIVE_POWER, true);
                    phase = Phase.CROSSING;
                }
                break;
            case CROSSING:
                if (!follower.isBusy()) {
                    finish(Phase.FINISHED);
                }
                break;
            default:
                break;
        }
    }

    private void finish(Phase finalPhase) {
        stop();
        phase = finalPhase;
    }

    /** Save the follower's pose for the TeleOp that runs next (inches, degrees). */
    private void savePose() {
        if (follower == null) return;
        Pose p = follower.getPose();
        if (p != null) PoseStorage.save(p.getX(), p.getY(), Math.toDegrees(p.getHeading()), "1HB Paths");
    }

    @Override
    public void stop() {
        savePose();                         // final pose for TeleOp
        if (intake != null) intake.stop();      // motors off, flower bar UP
        if (follower != null) {
            follower.breakFollowing();
        }
    }

    private enum Phase {
        READY, SWEEPING, GARDEN_HOLD, CROSSING, FINISHED, TIMED_OUT
    }
}
