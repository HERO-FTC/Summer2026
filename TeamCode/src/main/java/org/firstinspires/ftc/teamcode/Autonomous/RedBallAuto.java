package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Logitech - Red Ball", group = "Vision Auto")
public class RedBallAuto extends BallApproachAuto {
    @Override
    protected BallVisionPipeline.Color targetColor() {
        return BallVisionPipeline.Color.RED;
    }
}