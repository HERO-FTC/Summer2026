package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.IntakeSubsystemV2;
import org.firstinspires.ftc.teamcode.components.ShooterTurretSubsystemV2;
import org.firstinspires.ftc.teamcode.config.RoboInit;

@Autonomous(name = "High Blue Stationary Shot Test", group = "Pedro Pathing")
public class HighBlueTwoAndHalfTipPaths extends OpMode {
    private static final double SPINUP_SECONDS = 5.0;
    private static final double FEED_SECONDS = 1.5;
    private static final double FOLLOW_THROUGH_SECONDS = 1.5;

    private final ElapsedTime timer = new ElapsedTime();
    private RoboInit robot;
    private IntakeSubsystemV2 intake;
    private ShooterTurretSubsystemV2 outtake;
    private Phase phase = Phase.READY;

    @Override
    public void init() {
        robot = new RoboInit(hardwareMap);
        intake = new IntakeSubsystemV2(robot, hardwareMap);
        outtake = new ShooterTurretSubsystemV2(robot);
        outtake.setBrake(false);
        stopMechanisms();
    }

    @Override
    public void start() {
        robot.turret.setPosition(0.65);
        outtake.startFlywheel();
        intake.run(1.0);
        intake.updateIntake2(false, 1.0);
        timer.reset();
        phase = Phase.SPINNING_UP;
    }

    @Override
    public void loop() {
        if (phase == Phase.SPINNING_UP && timer.seconds() >= SPINUP_SECONDS) {
            outtake.setStopper(true);
            intake.updateIntake2(true, 1.0);
            timer.reset();
            phase = Phase.FEEDING;
        } else if (phase == Phase.FEEDING && timer.seconds() >= FEED_SECONDS) {
            outtake.setStopper(false);
            intake.stop();
            timer.reset();
            phase = Phase.FOLLOW_THROUGH;
        } else if (phase == Phase.FOLLOW_THROUGH && timer.seconds() >= FOLLOW_THROUGH_SECONDS) {
            outtake.stopFlywheel();
            phase = Phase.FINISHED;
        }

        telemetry.addData("Shot test", phase);
        telemetry.addData("Outtake RPM", "%.0f / %.0f",
                outtake.getOuttakeRPM(), outtake.getTargetRPM());
        telemetry.update();
    }

    @Override
    public void stop() {
        stopMechanisms();
    }

    private void stopMechanisms() {
        if (outtake != null) {
            outtake.setStopper(false);
            outtake.stopFlywheel();
        }
        if (intake != null) {
            intake.stop();
        }
    }

    private enum Phase {
        READY, SPINNING_UP, FEEDING, FOLLOW_THROUGH, FINISHED
    }
}
