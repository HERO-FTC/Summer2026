package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.components.Shooter;
import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.RobotHardware;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/*
 * 1HB: shoot the preload, sweep the garden, cross the field.
 *
 * Ported to V3 on 2026-12-24 (was RoboInit + IntakeSubsystemV2 + ShooterTurretSubsystemV2):
 *  - Uses RobotHardware + components Intake / Shooter / Turret, and RobotConstants.Auto.
 *  - No servo moves in INIT. Gate, hood, brake and flower bar get their first command
 *    after PLAY (flower bar stays UP). Turret stays limp while RobotConstants.Turret.ENABLED
 *    is false.
 *  - No flywheel "boost"; the flywheel spins up under velocity control for SPINUP_SECONDS.
 *  - V3 parts move hardware only in update(), so loop() calls them every time.
 */
@Autonomous(name = "1HB", group = "Pedro Pathing")
public class OneHB extends OpMode {
    private static final double AUTO_LIMIT_SECONDS = 30.0;
    private static final double FEED_SECONDS = 1.0;
    private static final double GARDEN_HOLD_SECONDS = 1.0;
    private static final double DRIVE_POWER = 0.90;

    // Drive legs from the OneDrive copy of 2-Tip-Blue.pp.
    private final Pose start = new Pose(120.66408726723328, 131.00771577421918, Math.toRadians(0.0));
    private final Pose gardenEnd = new Pose(131.152524817945, 131.00771577421918, Math.toRadians(0.0));
    private final Pose end = new Pose(132.875, 47.58697795, Math.toRadians(0.0));

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private Follower follower;
    private RobotHardware hw;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private PathChain sweep;
    private PathChain crossing;
    private Phase phase = Phase.READY;

    @Override
    public void init() {
        hw = new RobotHardware(hardwareMap);
        intake = new Intake(hw);
        shooter = new Shooter(hw);
        turret = new Turret(hw);
        intake.init();          // motors stopped; flower bar UP is sent after PLAY
        shooter.init();         // flywheel stopped; gate closed, brake off, hood default after PLAY
        turret.init();          // limp while RobotConstants.Turret.ENABLED = false
        shooter.setSpeedPercent(RobotConstants.Auto.SHOOTER_SPEED_PERCENT);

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
        telemetry.addData("1HB pose", follower.getPose());
        hw.addTelemetry(telemetry);     // lists any missing devices
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        phaseTimer.reset();
        shooter.setFlywheelOn(true);
        phase = Phase.SPINUP;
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

        // Send this loop's commands to the hardware.
        shooter.update();
        intake.update();
        turret.update();

        telemetry.addData("1HB", phase);
        telemetry.addData("Pose", follower.getPose());
        telemetry.addData("Shooter RPM", "top %.0f / bottom %.0f  (target %.0f)",
                shooter.getRpmTop(), shooter.getRpmBottom(), shooter.getTargetRpm());
        intake.addTelemetry(telemetry);
        telemetry.update();
    }

    private void advancePhase() {
        switch (phase) {
            case SPINUP:
                if (phaseTimer.seconds() >= RobotConstants.Auto.INTAKE_START_SECONDS) {
                    intake.setMode(Intake.Mode.COLLECT);     // intake 0.99, intake2 20%
                }
                if (phaseTimer.seconds() >= RobotConstants.Auto.SPINUP_SECONDS) {
                    shooter.setGateOpen(true);
                    intake.setFeeding(true);                 // intake2 full power
                    phaseTimer.reset();
                    phase = Phase.PRELOAD_FEED;
                }
                break;
            case PRELOAD_FEED:
                if (phaseTimer.seconds() >= FEED_SECONDS) {
                    shooter.setGateOpen(false);
                    shooter.setFlywheelOn(false);
                    intake.setFeeding(false);                // keep collecting during the sweep
                    follower.followPath(sweep, RobotConstants.Auto.GARDEN_PICKUP_POWER, true);
                    phase = Phase.SWEEPING;
                }
                break;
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

    private void stopMechanisms() {
        if (shooter != null) shooter.stop();    // flywheel off, gate closed, brake released
        if (intake != null) intake.stop();      // both motors off, flower bar UP
        if (turret != null) turret.stop();
    }

    /** Save the follower's pose for the TeleOp that runs next (inches, degrees). */
    private void savePose() {
        if (follower == null) return;
        Pose p = follower.getPose();
        if (p != null) PoseStorage.save(p.getX(), p.getY(), Math.toDegrees(p.getHeading()), "1HB");
    }

    @Override
    public void stop() {
        savePose();                         // final pose for TeleOp
        stopMechanisms();
        if (follower != null) {
            follower.breakFollowing();
        }
    }

    private enum Phase {
        READY, SPINUP, PRELOAD_FEED, SWEEPING, GARDEN_HOLD, CROSSING, FINISHED, TIMED_OUT
    }
}
