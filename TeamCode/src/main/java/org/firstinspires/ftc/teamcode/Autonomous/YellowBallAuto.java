package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Logitech - Yellow Ball", group = "Vision Auto")
public class YellowBallAuto extends BallApproachAuto {
    @Override
    protected BallVisionPipeline.Color targetColor() {
        return BallVisionPipeline.Color.YELLOW;
    }
}