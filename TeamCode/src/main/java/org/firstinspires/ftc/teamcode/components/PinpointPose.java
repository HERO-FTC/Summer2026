package org.firstinspires.ftc.teamcode.components;

import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/*
 * =====================================================================================
 *  PinpointPose
 *  Robot position for the lookup turret, read through Pedro Pathing's own
 *  PinpointLocalizer with pedroPathing/Constants.localizerConstants.
 *
 *  Why: one source of truth. Pod offsets, encoder directions, pod type and device name
 *  all come from Constants.java, so the turret sees exactly the same coordinates as your
 *  Pedro autos and tuning. Nothing is copied or re-typed here.
 *
 *  Used by BOTH TurretLookupTuner and LookupTeleOp, so the table is recorded and used
 *  with identical coordinates.
 * =====================================================================================
 *
 *  Coordinates: inches, origin (0,0) at the start corner. Heading is returned in DEGREES,
 *  0° = front faces +X, counter-clockwise positive. See config/TurretLookupConstants.
 *
 *  Safety:
 *   - update() returns false (and keeps the last good pose) when the Pinpoint is not
 *     READY or returns NaN/Infinity. Callers then HOLD the turret instead of aiming
 *     from bad data.
 *   - calibrate() re-zeros the Pinpoint IMU in INIT (robot must be still) and waits,
 *     up to a timeout, for the device to report READY.
 *
 *  Usage:
 *    PinpointPose pose = new PinpointPose(hardwareMap);
 *    pose.calibrate(TIMEOUT_MS);                 // INIT, robot still
 *    pose.reset(0, 0, 0);                        // at PLAY
 *    if (pose.update()) { pose.getX(); pose.getHeadingDeg(); }   // every loop
 * =====================================================================================
 */
public class PinpointPose {

    private final PinpointLocalizer localizer;     // Pedro's localizer (does the math)
    private final GoBildaPinpointDriver device;    // same device, only used to read status

    private double x, y, headingDeg;               // last GOOD reading
    private boolean fresh = false;                 // was the last update() good?
    private int badReads = 0;                      // consecutive bad updates
    private GoBildaPinpointDriver.DeviceStatus status;

    public PinpointPose(HardwareMap hardwareMap) {
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConstants);
        device = hardwareMap.get(GoBildaPinpointDriver.class,
                Constants.localizerConstants.hardwareMapName);
    }

    /**
     * Re-zero the Pinpoint IMU and wait for READY. Call in INIT with the robot NOT moving.
     * @return true if the Pinpoint reported READY before the timeout
     */
    public boolean calibrate(long timeoutMs) {
        localizer.resetIMU();                       // Pedro: resetPosAndIMU + short wait
        long end = System.currentTimeMillis() + timeoutMs;
        while (System.currentTimeMillis() < end) {
            device.update();
            status = device.getDeviceStatus();
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) return true;
            try { Thread.sleep(20); } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return false;
            }
        }
        return false;
    }

    /** Tell the localizer where the robot is right now (inches, inches, degrees). */
    public void reset(double xIn, double yIn, double headingDeg) {
        localizer.setPose(new Pose(xIn, yIn, Math.toRadians(headingDeg)));
        this.x = xIn;
        this.y = yIn;
        this.headingDeg = headingDeg;
        this.badReads = 0;
    }

    /**
     * Call once per loop. Returns true if the pose is fresh and trustworthy.
     * If false, getX/getY/getHeadingDeg return the LAST good reading -- hold the turret.
     */
    public boolean update() {
        localizer.update();                         // reads the Pinpoint (one bulk read)
        status = device.getDeviceStatus();          // status from that same read

        Pose p = localizer.getPose();
        boolean ok = status == GoBildaPinpointDriver.DeviceStatus.READY
                && p != null
                && isFinite(p.getX()) && isFinite(p.getY()) && isFinite(p.getHeading());

        if (ok) {
            x = p.getX();
            y = p.getY();
            headingDeg = Math.toDegrees(p.getHeading());
            badReads = 0;
        } else {
            badReads++;
        }
        fresh = ok;
        return ok;
    }

    public double getX() { return x; }
    public double getY() { return y; }
    /** Heading in degrees (any range; TurretLookupAim normalizes it). */
    public double getHeadingDeg() { return headingDeg; }
    public boolean isFresh() { return fresh; }
    /** How many updates in a row have been bad (0 = healthy). */
    public int getBadReads() { return badReads; }
    public GoBildaPinpointDriver.DeviceStatus getStatus() { return status; }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
