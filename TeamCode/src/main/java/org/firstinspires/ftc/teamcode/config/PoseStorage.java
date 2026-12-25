package org.firstinspires.ftc.teamcode.config;

/*
 * =====================================================================================
 *  PoseStorage  (v3, 2026-12-25)
 *  Hands the robot's position from an autonomous to the TeleOp that follows it.
 *
 *  - Autos call save(...) every loop with the Pedro follower's pose (inches, degrees).
 *  - The TeleOp reads it in INIT: if it is recent (RobotConstants.Pinpoint
 *    HANDOFF_MAX_AGE_S), the Pinpoint starts from it; otherwise from the default start.
 *  - The TeleOp clears it after PLAY, so a later TeleOp run doesn't reuse an old pose.
 *
 *  The values are plain static fields: they last while the Robot Controller app keeps
 *  running (normal auto -> TeleOp in a match). Restarting the app or the robot clears them.
 *  Heading is in degrees, 0 = facing +X, counter-clockwise positive (same as Pinpoint).
 * =====================================================================================
 */
public final class PoseStorage {
    private PoseStorage() {}

    private static double x, y, headingDeg;
    private static String source = "";
    private static long savedAtMs = 0;
    private static boolean valid = false;

    /** Save the current pose (inches, inches, degrees) and who saved it (e.g. "1HB"). */
    public static synchronized void save(double xIn, double yIn, double headingDegrees, String from) {
        if (Double.isNaN(xIn) || Double.isNaN(yIn) || Double.isNaN(headingDegrees)) return;
        x = xIn;
        y = yIn;
        headingDeg = headingDegrees;
        source = from;
        savedAtMs = System.currentTimeMillis();
        valid = true;
    }

    /** True if a pose was saved within the last maxAgeSeconds. */
    public static synchronized boolean isFresh(double maxAgeSeconds) {
        return valid && ageSeconds() <= maxAgeSeconds;
    }

    /** Forget the saved pose. */
    public static synchronized void clear() {
        valid = false;
    }

    public static synchronized double getX() { return x; }
    public static synchronized double getY() { return y; }
    public static synchronized double getHeadingDeg() { return headingDeg; }
    public static synchronized String getSource() { return source; }

    /** Seconds since the last save (large if never saved). */
    public static synchronized double ageSeconds() {
        return valid ? (System.currentTimeMillis() - savedAtMs) / 1000.0 : Double.MAX_VALUE;
    }
}
