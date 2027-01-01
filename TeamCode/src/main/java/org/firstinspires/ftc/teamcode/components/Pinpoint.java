package org.firstinspires.ftc.teamcode.components;

import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.config.RobotConstants;

/*
 * =====================================================================================
 *  Pinpoint  (v3)
 *  Where the robot is on the field: X, Y (inches) and heading (degrees), read from
 *  the goBILDA Pinpoint through Pedro Pathing's own PinpointLocalizer.
 *
 *  Settings come from pedroPathing/Constants.localizerConstants (config name,
 *  pod offsets, encoder directions, pod type): the SAME object the autos use, so the
 *  numbers here match the autos exactly. Nothing is re-typed in this file.
 *  The start pose and calibration timeout are in RobotConstants.Pinpoint.
 *
 *  Right now this only READS the position and shows it in telemetry. Turret
 *  auto-adjust will use getX() / getY() / getHeadingDeg() later.
 *
 *  Safety:
 *   - Pinpoint missing from the config: no crash. isPresent() is false and the
 *     telemetry says so; everything else on the robot still works.
 *   - update() returns false (and keeps the LAST GOOD pose) when the Pinpoint isn't
 *     READY or returns NaN. Anything aiming from the pose should then hold still.
 *
 *  Usage (in an OpMode):
 *    Pinpoint pinpoint = new Pinpoint(hardwareMap);   // INIT
 *    pinpoint.init();                                 // INIT, robot NOT moving
 *    pinpoint.update();                               // every loop
 *    pinpoint.addTelemetry(telemetry);
 * =====================================================================================
 */
public class Pinpoint {

    private final String configName;
    private final PinpointLocalizer localizer;    // Pedro's localizer (does the math); null if missing
    private final GoBildaPinpointDriver device;   // same device, only used to read its status
    private final String startProblem;            // why it isn't running (null = fine)

    private double x, y, headingDeg;              // last GOOD reading
    private boolean fresh = false;                // was the last update() good?
    private int badReads = 0;                     // bad updates in a row
    private boolean calibrated = false;
    private GoBildaPinpointDriver.DeviceStatus status;

    public Pinpoint(HardwareMap hardwareMap) {
        configName = Constants.localizerConstants.hardwareMapName;

        GoBildaPinpointDriver d = hardwareMap.tryGet(GoBildaPinpointDriver.class, configName);
        PinpointLocalizer l = null;
        String problem = null;
        if (d == null) {
            problem = "NOT FOUND in config (\"" + configName + "\")";
        } else {
            try {
                l = new PinpointLocalizer(hardwareMap, Constants.localizerConstants);
            } catch (RuntimeException e) {
                problem = "failed to start: " + e.getMessage();
                d = null;
            }
        }
        device = d;
        localizer = l;
        startProblem = problem;
    }

    /**
     * Call once in INIT with the robot NOT moving: re-zeros the Pinpoint's IMU, waits
     * for it to report READY, then sets the start pose from RobotConstants.Pinpoint.
     */
    public void init() {
        if (localizer == null) return;
        calibrated = calibrate(RobotConstants.Pinpoint.CALIBRATE_TIMEOUT_MS);
        setPose(RobotConstants.Pinpoint.START_X,
                RobotConstants.Pinpoint.START_Y,
                RobotConstants.Pinpoint.START_HEADING_DEG);
    }

    /** Tell the Pinpoint where the robot is right now (inches, inches, degrees). */
    public void setPose(double xIn, double yIn, double headingDeg) {
        if (localizer == null) return;
        localizer.setPose(new Pose(xIn, yIn, Math.toRadians(headingDeg)));
        this.x = xIn;
        this.y = yIn;
        this.headingDeg = normalize(headingDeg);
        this.badReads = 0;
    }

    /**
     * Gamepad 1 Back (2026-12-30): the robot is pushed into a field corner (back on its
     * alliance wall, side on the audience or far wall, facing the center line); set the pose
     * to the corner on the half of the field the current pose is in.
     * @param blue  true / false = that alliance's two corners; null = any of the four
     *              (red or blue picked by the current x, for the competition TeleOp).
     * @return text for telemetry ("Pose from").
     */
    // 12/30 COMMENTED OUT for now (picked the corner from the stale pose).
    // public String resetToCorner(Boolean blue) {
    //     boolean b = blue != null ? blue : x >= RobotConstants.Pinpoint.RESET_HALF_X;
    //     boolean far = y >= RobotConstants.Pinpoint.RESET_HALF_Y;
    //     setPose(b ? RobotConstants.Pinpoint.RESET_BLUE_X : RobotConstants.Pinpoint.RESET_RED_X,
    //             far ? RobotConstants.Pinpoint.RESET_FAR_Y : RobotConstants.Pinpoint.RESET_AUDIENCE_Y,
    //             b ? RobotConstants.Pinpoint.RESET_BLUE_HEADING_DEG : RobotConstants.Pinpoint.RESET_RED_HEADING_DEG);
    //     return String.format("%s %s corner (gamepad 1 Back)", b ? "BLUE" : "RED", far ? "FAR" : "AUDIENCE");
    // }

    /**
     * Call once per loop. Returns true if the pose is fresh and trustworthy.
     * If false, the getters return the LAST good reading.
     */
    public boolean update() {
        if (localizer == null) {
            fresh = false;
            return false;
        }
        boolean ok;
        try {
            localizer.update();                   // one read of the Pinpoint
            status = device.getDeviceStatus();    // status from that same read
            Pose p = localizer.getPose();
            ok = status == GoBildaPinpointDriver.DeviceStatus.READY
                    && p != null
                    && isFinite(p.getX()) && isFinite(p.getY()) && isFinite(p.getHeading());
            if (ok) {
                x = p.getX();
                y = p.getY();
                headingDeg = normalize(Math.toDegrees(p.getHeading()));
            }
        } catch (RuntimeException e) {            // e.g. a bad I2C read: keep the last pose
            ok = false;
        }
        badReads = ok ? 0 : badReads + 1;
        fresh = ok;
        return ok;
    }

    // ---- Getters ----
    public double getX() { return x; }
    public double getY() { return y; }
    /** Heading in degrees, 0 to 360 (0 = front faces +X, counter-clockwise positive). */
    public double getHeadingDeg() { return headingDeg; }
    /** False if the Pinpoint isn't in the config or failed to start. */
    public boolean isPresent() { return localizer != null; }
    /** True if the last update() gave a good reading. */
    public boolean isFresh() { return fresh; }
    /** Bad updates in a row (0 = healthy). */
    public int getBadReads() { return badReads; }

    /** "Pose: X 12.3  Y 45.6 in   H 90.0°", plus a warning line only when something is wrong. */
    public void addTelemetry(Telemetry telemetry) {
        if (localizer == null) {
            telemetry.addData("Pinpoint", startProblem + " - no position");
            return;
        }
        double shownHeading = Math.round(headingDeg * 10) / 10.0;
        if (shownHeading >= 360.0) shownHeading = 0.0;     // so 359.97 shows as 0.0, not 360.0
        telemetry.addData("Pose", String.format("X %.1f  Y %.1f in   H %.1f deg", x, y, shownHeading));

        if (!fresh) {
            telemetry.addData("Pinpoint", "NOT READY (" + status + ") - showing last good pose");
        } else if (!calibrated) {
            telemetry.addData("Pinpoint", "calibration didn't finish in INIT (robot moving?)");
        }
    }

    // ---------------------------------------------------------------------------------

    /** Re-zero the IMU and wait for READY. Returns true if READY before the timeout. */
    private boolean calibrate(long timeoutMs) {
        try {
            localizer.resetIMU();
            long end = System.currentTimeMillis() + timeoutMs;
            while (System.currentTimeMillis() < end) {
                device.update();
                status = device.getDeviceStatus();
                if (status == GoBildaPinpointDriver.DeviceStatus.READY) return true;
                Thread.sleep(20);
            }
        } catch (InterruptedException e) {      // STOP pressed during INIT
            Thread.currentThread().interrupt();
        } catch (RuntimeException e) {
            // fall through: not calibrated, telemetry will say so
        }
        return false;
    }

    /** Any angle -> 0 up to (not including) 360. */
    private static double normalize(double deg) {
        double d = deg % 360.0;
        return d < 0 ? d + 360.0 : d;
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
