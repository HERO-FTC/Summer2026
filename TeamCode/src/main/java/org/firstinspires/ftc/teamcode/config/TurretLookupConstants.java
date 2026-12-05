package org.firstinspires.ftc.teamcode.config;

/*
 * =====================================================================================
 *  TurretLookupConstants
 *  All settings for the lookup-table turret: TurretLookupAim, PinpointPose,
 *  TurretLookupTuner and LookupTeleOp. Paste the values printed by TurretLookupTuner
 *  into SPOT_X and SERVO.
 *
 *  Pinpoint settings (pod offsets, encoder directions, name) are NOT copied here:
 *  PinpointPose reads them from pedroPathing/Constants.localizerConstants, so the turret
 *  always uses exactly the same localization as Pedro Pathing.
 * =====================================================================================
 *
 *  FIELD COORDINATES (Pedro Pathing)
 *  ---------------------------------
 *  - Units: INCHES. Origin (0,0) = the field corner where the robot starts
 *    (bottom-left, audience side, red corner tape).
 *  - X runs 0 -> 144 along the audience wall, Y runs 0 -> 144 away from the audience.
 *  - 6 x 6 tiles of 24 in. The labelled tile lines on the field diagram are:
 *
 *        line:     V    W    X    Y    Z
 *        X (in):  24   48   72   96  120
 *
 *  - Heading: degrees, 0° = front faces +X, counter-clockwise is positive.
 *        0° = +X,   90° = +Y,   180° = -X,   270° (= -90°) = -Y
 *
 *  FIELD MAP (top-down, audience at the bottom) with the preset spots:
 *
 *    Y
 *   144 +------+------+------+------+------+------+
 *       |      |      |      |      |      |      |
 *   120 +------+------+------+------+------+------+  5
 *       |      |      |      |      |      |      |
 *    96 +------+------+------+------+------+------+  4
 *       |      |      | RED  | BLUE |      |      |
 *    72 +------+------+ HIVE + HIVE +------+------+  3
 *       |      |      |      |      |      |      |
 *    48 +------+------+------+------+------+------+  2
 *       |      |      |      |      |      |      |
 *    24 +------+------+------+------+------+------+  1
 *       |      |      |      |      |      |      |
 *     0 *------+------+--*---+------+---*--+------*
 *      P1      V      W  P2  X      Y   P3 Z      P4        X
 *      x=0    24     48  60 72     96  108 120   144
 *                     (center of      (between
 *                      red hive)       Y and Z)
 *
 *  The robot drives along X. ONLY X and HEADING are used; Y is ignored, so driving
 *  along Y keeps the turret where it is.
 * =====================================================================================
 */
public final class TurretLookupConstants {
    private TurretLookupConstants() {}

    // ---------------------------------------------------------------------------------
    //  SERVO
    // ---------------------------------------------------------------------------------

    /** Turret servo name in the Robot Controller configuration (see config/RoboInit). */
    public static String SERVO_NAME = "turretAim";

    /**
     * PWM pulse range (microseconds) set on EVERY run, so the servo behaves the same no
     * matter which OpMode ran before. 500-2500 is the full pulse range Axon servos accept.
     * If you change this, every value in SERVO must be re-tuned.
     */
    public static int PWM_MIN_US = 500;
    public static int PWM_MAX_US = 2500;

    /**
     * Soft limits: the turret is never commanded outside SERVO_MIN..SERVO_MAX, whatever the
     * table says. Tighten these to keep the turret away from wires or hard stops.
     */
    public static double SERVO_MIN = 0.0;
    public static double SERVO_MAX = 1.0;

    // ---------------------------------------------------------------------------------
    //  START POSE (the Pinpoint is set to this at PLAY)
    // ---------------------------------------------------------------------------------

    /** Robot starts at the field origin, front facing +X. */
    public static double START_X = 0.0;
    public static double START_Y = 0.0;
    public static double START_HEADING_DEG = 0.0;

    // ---------------------------------------------------------------------------------
    //  LOOKUP TABLE  (4 headings x 4 presets)
    // ---------------------------------------------------------------------------------

    /** The 4 headings (degrees) that have their own row. 360° is the same as 0°. */
    public static final double[] HEADING_DEG = {0, 90, 180, 270};

    /**
     * SPOT_X[heading][preset] = robot X (inches) where each preset applies.
     * In every row X MUST strictly increase: P1 < P2 < P3 < P4.
     *   P1 = start (0), P2 = center of red hive (60), P3 = between Y and Z (108), P4 = 144
     */
    public static double[][] SPOT_X = {
            //  P1   P2   P3    P4
            {   0,  50, 97.5,  124 },   // heading   0° (front faces +X)
            {   0,  60, 108,  144 },   // heading  90° (front faces +Y)
            {   0,  60, 108,  144 },   // heading 180° (front faces -X)
            {   0,  60, 108,  144 },   // heading 270° (front faces -Y)
    };

    /**
     * SERVO[heading][preset] = servo position 0.0-1.0.
     * PLACEHOLDERS: 0.50 = middle of the servo's travel. They do NOT aim at anything yet;
     * run TurretLookupTuner to find the real values.
     */
    public static double[][] SERVO = {
            //  P1    P2    P3    P4
            { 0.35, 0.64, 0.93, 0.99 },   // heading   0°  -- TUNE ME
            { 0.50, 0.50, 0.50, 0.50 },   // heading  90°  -- TUNE ME
            { 0.50, 0.50, 0.50, 0.50 },   // heading 180°  -- TUNE ME
            { 0.50, 0.50, 0.50, 0.50 },   // heading 270°  -- TUNE ME
    };

    // ---------------------------------------------------------------------------------
    //  BEHAVIOUR
    // ---------------------------------------------------------------------------------

    /** Max servo change per loop. 0.02 at ~50 loops/s = full sweep in ~1 s. 1.0 = no limit. */
    public static double MAX_STEP_PER_LOOP = 0.02;

    /** Servo commands smaller than this change are not re-sent (saves hub bandwidth). */
    public static double SEND_THRESHOLD = 0.001;

    /** Tuner warns when the robot is more than this many degrees off a row's heading. */
    public static double HEADING_WARN_DEG = 5.0;

    /** Max time (ms) to wait in INIT for the Pinpoint to finish calibrating. */
    public static long PINPOINT_READY_TIMEOUT_MS = 2000;
}
