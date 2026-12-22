package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

@TeleOp(name = "LimitSwitchTest", group = "Test")
public class LimitSwitchTest extends OpMode {
    private DigitalChannel limitSwitch;

    @Override
    public void init() {
        limitSwitch = hardwareMap.get(DigitalChannel.class, "limitSwitch");
        limitSwitch.setMode(DigitalChannel.Mode.INPUT);
    }

    @Override
    public void init_loop() {
        showSwitchState();
    }

    @Override
    public void loop() {
        showSwitchState();
    }

    private void showSwitchState() {
        // COM to ground and NO to digital input pulls the signal low when pressed.
        boolean pressed = !limitSwitch.getState();
        telemetry.addData("Limit Switch", pressed ? "Pressed" : "Unpressed");
    }
}
