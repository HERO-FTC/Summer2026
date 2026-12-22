package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Logitech - Blue Ball", group = "Vision Auto")
public class BlueBallAuto extends BallApproachAuto {
    @Override
    protected BallVisionPipeline.Color targetColor() {
        return BallVisionPipeline.Color.BLUE;
    }
}