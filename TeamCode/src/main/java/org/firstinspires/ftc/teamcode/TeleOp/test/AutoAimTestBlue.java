package org.firstinspires.ftc.teamcode.TeleOp.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * =====================================================================================
 *  AutoAimTestBlue  (v3 test, 2026-12-27)     Driver Station: "V3 AutoAim Test (blue)"
 *  Exactly "V3 AutoAim Test (red)" (AutoAimTest), same buttons, for the BLUE alliance:
 *    - aim points: RobotConstants.Aim BLUE_AUDIENCE_AIM_X/Y and BLUE_FAR_AIM_X/Y
 *      (the red points mirrored across x = 72; not tested yet)
 *    - reset (gamepad 1 Back, 12/30): the blue corner on the half the robot is in:
 *      back against the blue wall, side against the audience / far wall, facing the
 *      center line (heading 180): (135.1, 8.2) or (135.1, 135.8)
 *    - shot log: RobotConstants.Aim.BLUE_SHOT_LOG_FILE (/sdcard/FIRST/biobuzz/shots_blue.csv)
 *  The field coordinates are the same as red (origin at the red / audience corner).
 *  All other code lives in AutoAimTest; change it there.
 * =====================================================================================
 */
@TeleOp(name = "V3 AutoAim Test (blue)", group = "v3 Test")
public class AutoAimTestBlue extends AutoAimTest {

    @Override
    protected boolean isBlue() { return true; }
}
