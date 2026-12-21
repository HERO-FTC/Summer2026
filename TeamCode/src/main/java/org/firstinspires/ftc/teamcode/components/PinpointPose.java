
package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class PinpointPose {

    private static final String PINPOINT_NAME = "pinpoint";

    private static final double STRAFE_POD_X = 2.5;
    private static final double FORWARD_POD_Y = -4.75;

    private final GoBildaPinpointDriver pinpoint;

    private double x;
    private double y;
    private double headingDeg;

    private boolean initialized;

    public PinpointPose(HardwareMap hardwareMap) {

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                PINPOINT_NAME
        );

        pinpoint.setOffsets(
                STRAFE_POD_X,
                FORWARD_POD_Y,
                DistanceUnit.INCH
        );

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        pinpoint.resetPosAndIMU();
    }

    public boolean calibrate(long timeoutMs) {

        long start = System.nanoTime();

        while ((System.nanoTime() - start) / 1_000_000L < timeoutMs) {

            pinpoint.update();

            try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return false;
            }
        }

        return update();
    }

    public void reset(
            double startX,
            double startY,
            double startHeading
    ) {

        pinpoint.setPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        startX,
                        startY,
                        AngleUnit.DEGREES,
                        startHeading
                )
        );

        x = startX;
        y = startY;
        headingDeg = startHeading;

        initialized = true;
    }

    public boolean update() {

        pinpoint.update();

        try {

            x = pinpoint.getPosX(DistanceUnit.INCH);
            y = pinpoint.getPosY(DistanceUnit.INCH);

            headingDeg = pinpoint.getHeading(AngleUnit.DEGREES);

            initialized =
                    Double.isFinite(x)
                    && Double.isFinite(y)
                    && Double.isFinite(headingDeg);

            return initialized;

        } catch (RuntimeException e) {

            initialized = false;
            return false;
        }
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getHeadingDeg() {
        return headingDeg;
    }

    public boolean isInitialized() {
        return initialized;
    }
}
