package org.firstinspires.ftc.teamcode.components;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

/*
 * =====================================================================================
 *  AimMath  (v3, 2026-12-28)
 *  The POINT auto-aim math, for OpModes that need it outside the TeleOp (autos first).
 *  Same model and constants as the AutoAim TeleOp (RobotConstants.Aim):
 *    - aim from the turret's turning center (TURRET_PIVOT_FORWARD_IN / _LEFT_IN)
 *    - real turret angle = aim direction - robot heading   (+ = left, degrees)
 *    - angle-table degrees = (real + TURRET_AIM_OFFSET_DEG) / TURRET_AIM_SCALE
 *    - kept inside the turret's safe range (RobotConstants.Turret SAFE_MIN..SAFE_MAX)
 *  The TeleOp still has its own copy of this math (not changed); same constants, so
 *  both aim the same.
 * =====================================================================================
 */
public final class AimMath {

    private AimMath() {}

    /** Aim point for this alliance and field half: { x, y }. Far point when y >= 72. */
    public static double[] aimPoint(boolean blue, double y) {
        boolean far = y >= 72.0;
        if (blue) {
            return far ? new double[] { RobotConstants.Aim.BLUE_FAR_AIM_X, RobotConstants.Aim.BLUE_FAR_AIM_Y }
                       : new double[] { RobotConstants.Aim.BLUE_AUDIENCE_AIM_X, RobotConstants.Aim.BLUE_AUDIENCE_AIM_Y };
        }
        return far ? new double[] { RobotConstants.Aim.RED_FAR_AIM_X, RobotConstants.Aim.RED_FAR_AIM_Y }
                   : new double[] { RobotConstants.Aim.RED_AUDIENCE_AIM_X, RobotConstants.Aim.RED_AUDIENCE_AIM_Y };
    }

    /** Real turret angle (degrees, + = left, -180..180) to point at (aimX, aimY). */
    public static double realTurretAngle(double x, double y, double headingDeg, double aimX, double aimY) {
        double h = Math.toRadians(headingDeg);
        double f = RobotConstants.Aim.TURRET_PIVOT_FORWARD_IN, l = RobotConstants.Aim.TURRET_PIVOT_LEFT_IN;
        double px = x + f * Math.cos(h) - l * Math.sin(h);
        double py = y + f * Math.sin(h) + l * Math.cos(h);
        double bearing = Math.toDegrees(Math.atan2(aimY - py, aimX - px));
        return AimTable.diffDeg(bearing, headingDeg);
    }

    /** Angle-table degrees for a real turret angle (turret correction), NOT limited. */
    public static double tableAngleFor(double realDeg) {
        return (realDeg + RobotConstants.Aim.TURRET_AIM_OFFSET_DEG) / RobotConstants.Aim.TURRET_AIM_SCALE;
    }

    /** Angle-table degrees kept inside the safe range. */
    public static double clampToSafe(double tableDeg) {
        double lo = Turret.angleForPosition(RobotConstants.Turret.SAFE_MIN);
        double hi = Turret.angleForPosition(RobotConstants.Turret.SAFE_MAX);
        return Math.max(lo, Math.min(hi, tableDeg));
    }

    /** Distance (inches) from the robot's center to the aim point (as the speed table uses). */
    public static double distanceTo(double x, double y, double aimX, double aimY) {
        return Math.hypot(aimX - x, aimY - y);
    }

    /** Flywheel percent for a distance, from the TeleOp's speed table (RobotConstants.Aim
     *  AUTO_SPEED_DIST_IN / AUTO_SPEED_PERCENT), straight lines between rows, rounded. */
    public static int speedPercentFor(double distIn) {
        double[] xs = RobotConstants.Aim.AUTO_SPEED_DIST_IN, ys = RobotConstants.Aim.AUTO_SPEED_PERCENT;
        double pct;
        if (distIn <= xs[0]) pct = ys[0];
        else if (distIn >= xs[xs.length - 1]) pct = ys[ys.length - 1];
        else {
            int i = 1;
            while (distIn > xs[i]) i++;
            double f = (distIn - xs[i - 1]) / (xs[i] - xs[i - 1]);
            pct = ys[i - 1] + f * (ys[i] - ys[i - 1]);
        }
        return (int) Math.round(pct);
    }
}
