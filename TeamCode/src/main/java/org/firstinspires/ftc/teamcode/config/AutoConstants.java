package org.firstinspires.ftc.teamcode.config;

/*
 * =====================================================================================
 *  AutoConstants  (v3, 2026-12-28)
 *  Settings SHARED by all six autos: 1HR, 2HR, 2HR Flower (red) and 1HB, 2HB, 2HB Flower
 *  (blue). Change a value here and every auto that uses it changes.
 *
 *  What stays in each auto file (different per color or per auto): start pose and heading,
 *  lane x, park y, wall touch x, second shot spot, which aim point and Limelight pipeline,
 *  flower y, the pose name, and the step on/off switches.
 *  Turret aim numbers (offset, scale, pivot, safe range) and the aim points are in
 *  RobotConstants (Aim / Turret), shared with the TeleOps; the autos aim with AimMath.
 *
 *  All values below were tuned on the field with the red autos on 2026-12-28 and copied to
 *  blue. If one color ever needs its own value, move that setting back into its files.
 * =====================================================================================
 */
public final class AutoConstants {

    private AutoConstants() {}

    // ---- Robot size (inches) ----
    public static final double HALF_LENGTH = 8.9;      // drive frame 17.8 long
    public static final double HALF_WIDTH  = 8.2;      // drive frame 16.4 wide
    public static final double FLOWER_BAR_OUT = 4.5;   // flower bar past the front of the frame

    // ---- Timing (seconds) and flywheel ----
    public static final double AUTO_LIMIT_S = 30.0;
    public static final int    SHOOTER_SPEED_PERCENT = 51;   // whole auto (51% = 3060 rpm)
    public static final double INTAKE_START_S = 2.0;         // intake on, after PLAY
    public static final double GATE_OPEN_S = 3.0;            // gate opens (preload), after PLAY
    public static final double FEED_S = 3.0;                 // feed time for every shot
    /** Preload aim trim, + = left. Tuned 12/28 (same for red and blue). */
    public static final double PRELOAD_TRIM_DEG = 10.5;

    // ---- Intake powers (the autos; TeleOp uses RobotConstants.Intake) ----
    public static final double INTAKE_POWER = 0.99;              // front intake while collecting
    public static final double INTAKE2_COLLECT_FRACTION = 0.20;  // intake2 while collecting (x INTAKE_POWER)
    public static final double INTAKE2_FEED_POWER = 0.99;        // intake2 while feeding (gate open)

    // ---- Garden ----
    /** Front of the drive frame stops this far from the side wall (negative = past it on
     *  paper; the wall stops the robot and SWEEP_MAX_S ends the sweep). */
    public static final double GARDEN_END_FRONT_GAP_IN = -3.0;
    public static final double GARDEN_POWER = 0.95;
    public static final double SWEEP_MAX_S = 2.0;      // longest the garden sweep may take
    public static final double GARDEN_HOLD_S = 1.0;    // robot still, intake on

    // ---- Driving and park ----
    public static final double DRIVE_POWER = 0.95;     // lane drives, second-shot drive, park drive
    public static final double PUSH_PAST_IN = 2.0;     // wall push aims this far past the wall
    public static final double PUSH_S = 2.5;           // longest the wall push may take
    public static final double PUSH_POWER = 0.95;

    // ---- Second shot (2HR, 2HB and the Flower autos) ----
    public static final double TAG_RECENT_S = 0.5;     // a hive tag counts if seen this recently
    public static final double READY_MAX_S = 2.0;      // longest wait for "at speed + turret still"
    public static final double PARK_DEADLINE_S = 25.0; // failsafe: park from here on

    // ---- Flower (2HR Flower and 2HB Flower) ----
    /** How far the flower's black base sticks out from its wall. GUESS from a photo: measure. */
    public static final double FLOWER_BASE_DEPTH_IN = 6.0;
    /** Flower bar to base at the END of the slow drive-in, per color (12/29): 0 = touching the
     *  base, negative = further in toward the wall (more negative = closer to the fence).
     *  Robot center from the wall = base depth + gap + flower bar + half length. */
    public static final double RED_FLOWER_GAP_IN = -3.0;    // 2HR Flower, 1LR Flower (tested -3)
    public static final double BLUE_FLOWER_GAP_IN = -6.0;   // 2HB Flower (12/29: -3 -> -5, 2 in further)
    /** Flower bar to base at the strafe spot: room to lower the bar. */
    public static final double FLOWER_STRAFE_GAP_IN = 12.0;
    public static final double FLOWER_BAR_DOWN_S = 0.5;      // wait for the bar to come down
    public static final double FLOWER_POWER = 0.30;          // slow drive-in
    public static final double FLOWER_MAX_S = 2.5;           // longest the drive-in / back-out may take
    public static final double FLOWER_HOLD_S = 2.0;          // intake on, robot still
    public static final double FLOWER_BACKOUT_POWER = 0.50;  // back out with the bar still down
    /** Step 9 (OFF in both): no hive tag at the first shot spot within this long: skip it. */
    public static final double RETURN_TAG_WAIT_S = 1.0;

    /** Flower bar to base distance -> robot center distance from the flower's wall. */
    public static double flowerCenterFromWall(double barGapIn) {
        return FLOWER_BASE_DEPTH_IN + barGapIn + FLOWER_BAR_OUT + HALF_LENGTH;
    }
}
