package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/*
 * =====================================================================================
 *  RobotConstants  (v3)
 *  EVERY value the v3 code uses lives here, in one place: config names, motor
 *  directions, servo positions, speeds and limits. Subsystems read from this file;
 *  nothing is copied anywhere else. Change a value here and every v3 OpMode uses it.
 *
 *  Starting values are taken from the code used in matches today (RoboInit,
 *  DriveSystemV2, IntakeSubsystemV2, ShooterTurretSubsystemV2, MainTeleOp11_20).
 *  Intake and outtake directions and the gate positions come from TeleOp/IO.java.
 * =====================================================================================
 */
public final class RobotConstants {
    private RobotConstants() {}

    // =================================================================================
    //  CONFIG NAMES  (must match the Robot Controller configuration exactly)
    // =================================================================================
    public static final class Names {
        public static final String FRONT_LEFT  = "frontLeft";
        public static final String FRONT_RIGHT = "frontRight";
        public static final String BACK_LEFT   = "backLeft";
        public static final String BACK_RIGHT  = "backRight";

        public static final String INTAKE  = "intake";
        public static final String INTAKE2 = "intake2";

        /** The two outtake (flywheel) motors on one shared shaft: top and bottom.
         *  Renamed from outtake / outtake2 on 2026-12-21. */
        public static final String OUTTAKE_TOP    = "outtakeTop";
        public static final String OUTTAKE_BOTTOM = "outtakeBottom";

        public static final String GATE   = "gate";
        /** Hood: adjusts the pollen's trajectory (Axon MAX). */
        public static final String HOOD   = "hood";
        public static final String BRAKE  = "brake";
        /** Turret servos (both Axon MAX): tr = turret servo RIGHT, tl = turret servo LEFT
         *  (tl is mirrored from tr). Renamed from turretAim / turretAim2 on 2026-12-21. */
        public static final String TURRET_RIGHT = "tr";
        public static final String TURRET_LEFT  = "tl";
        public static final String FLOWER_BAR = "flowerBar";
        /** Limelight 3A, mounted on the turret (2026-12-27). Same name as the team's code. */
        public static final String LIMELIGHT = "limelight";

        private Names() {}
    }

    // =================================================================================
    //  DRIVE  (mecanum)
    // =================================================================================
    public static final class Drive {
        public static final DcMotorSimple.Direction FRONT_LEFT_DIR  = DcMotorSimple.Direction.REVERSE;
        public static final DcMotorSimple.Direction BACK_LEFT_DIR   = DcMotorSimple.Direction.REVERSE;
        public static final DcMotorSimple.Direction FRONT_RIGHT_DIR = DcMotorSimple.Direction.FORWARD;
        public static final DcMotorSimple.Direction BACK_RIGHT_DIR  = DcMotorSimple.Direction.FORWARD;

        public static final DcMotor.ZeroPowerBehavior STOP_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;

        /** Speed scale: no trigger / right trigger held / left trigger held (left wins). */
        public static final double NORMAL_POWER = 0.95;   // 2026-12-26: was 0.70, now same as FAST
        public static final double FAST_POWER   = 0.95;
        public static final double SLOW_POWER   = 0.50;

        private Drive() {}
    }

    // =================================================================================
    //  INTAKE  (intake + intake2, no encoders: plain power)
    // =================================================================================
    public static final class Intake {
        /** From TeleOp/IO.java (i1). Positive power = collect. */
        public static final DcMotorSimple.Direction INTAKE_DIR = DcMotorSimple.Direction.FORWARD;
        /** From TeleOp/IO.java (i2). Positive power = move pollen toward the flywheel. */
        public static final DcMotorSimple.Direction INTAKE2_DIR = DcMotorSimple.Direction.REVERSE;

        public static final DcMotor.ZeroPowerBehavior STOP_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;

        /** intake power when collecting (reverse uses the negative). */
        public static final double INTAKE_POWER = 0.99;
        /** intake2 power while collecting with the gate closed: a fraction of the intake
         *  power, so pollen waits at the gate. 0.20 x INTAKE_POWER 0.99 = about 20%.
         *  (2026-12-21) */
        public static final double INTAKE2_COLLECT_FRACTION = 0.20;
        /** intake2 power while the gate is open (gamepad 2 left trigger held). (2026-12-21) */
        public static final double INTAKE2_FEED_POWER = 0.99;

        // ---- Flower bar (servo "flowerBar", part of the intake) ----
        // 2026-12-21: set on the robot. UP = 0.00, ENGAGED (down) = 0.99.
        public static final double FLOWER_UP      = 0.20;   // 2026-12-27: 0.10 -> 0.20 (0.0 = all the way up)
        public static final double FLOWER_ENGAGED = 0.70;   // down (gamepad 2 right trigger). 2026-12-26: limited to 0.70 for now (was 0.99)

        // ---- Ramp-full alert (2026-12-26) ----
        // While COLLECTING (not feeding), if the front intake motor's current stays above
        // FULL_ALERT_AMPS for FULL_ALERT_TIME_MS, the gamepads rumble once (the intake keeps
        // running; it only warns). From the intake_balls.csv test: about 0.5 A empty to 2 balls,
        // 1.4 A at 3, 2.1 A at 4, 3.0 A at 5, 4.8 A at 6 (full). 2.5 A = 5 balls.
        public static final boolean FULL_ALERT_ENABLED = true;
        public static final double FULL_ALERT_AMPS = 2.5;
        public static final long FULL_ALERT_TIME_MS = 250;   // 2026-12-26: 500 -> 250
        /** Read the intake current this often (each reading is a separate message to the hub). */
        public static final long CURRENT_SAMPLE_MS = 50;

        private Intake() {}
    }

    // =================================================================================
    //  SHOOTER  (two outtake motors on one shaft, gate, brake, hood)
    // =================================================================================
    public static final class Shooter {
        /**
         * On the shared shaft both motors must turn the shaft the SAME way, or they
         * fight each other. Check with the V3 TeleOp's "motors disagree" warning.
         * 2026-12-25: the bottom motor's power wires were swapped (+/-) and fixed. Tested in IO
         * after the fix: top REVERSE + bottom FORWARD = both help AND spin the shooting way.
         * Check: hand-spin in the shooting direction -> top and bottom speeds both positive
         * (each encoder cable in the port that matches its own motor's power port).
         */
        public static final DcMotorSimple.Direction OUTTAKE_TOP_DIR    = DcMotorSimple.Direction.REVERSE;
        public static final DcMotorSimple.Direction OUTTAKE_BOTTOM_DIR = DcMotorSimple.Direction.FORWARD;

        public static final DcMotor.ZeroPowerBehavior STOP_BEHAVIOR = DcMotor.ZeroPowerBehavior.FLOAT;

        /** Encoder ticks per motor revolution (bare goBILDA/REV motor). */
        public static final double TICKS_PER_REV = 28.0;
        /** Speed % is a percent of this rpm. */
        public static final double MAX_RPM = 6000.0;

        /** Speed settings (percent of MAX_RPM). */
        public static final int DEFAULT_SPEED_PERCENT = 50;   // 3000 rpm
        public static final int PRESET_SPEED_PERCENT  = 52;   // 3120 rpm
        public static final int SPEED_STEP_PERCENT    = 2;    // 120 rpm per press

        /** "At speed": BOTH motors within this fraction of the target (0.05 = 5%). */
        public static final double AT_SPEED_TOLERANCE = 0.05;
        /** Warn and block shooting if the two motors' speeds differ by more than this fraction. */
        public static final double MOTOR_MISMATCH_LIMIT = 0.10;

        /**
         * Velocity PIDF for both motors (null = keep the hub's own value).
         * Tuned 2026-12-26 with V3 Flywheel PIDF Tuner at about 12.6 V: 0->3000 rpm in 2.1 s,
         * no overshoot, steady error about -27 rpm, holds 3500 too. Shot dip back within 5%
         * in 0.05 s. I left at 0 on purpose (slow to help, can overshoot after a burst).
         */
        public static final Double KP = 80.0;
        public static final Double KI = 0.0;
        public static final Double KD = 0.0;
        public static final Double KF = 13.33;

        // ---- Gate (lets pollen into the flywheel) ----
        public static final double GATE_OPEN   = 0.61;
        public static final double GATE_CLOSED = 0.35;

        // ---- Hood (adjusts the pollen's trajectory) ----
        // Later the hood will be set automatically from the distance to the goal; for
        // now it starts at DEFAULT and the operator moves it in small steps.
        // 2026-12-25: hood direction flipped: 0.00 = hood all the way UP, 0.52 = all the way DOWN.
        //   (2026-12-21 it was the other way: 0.00 = down, 0.51 = up.)
        //   To flip again later, just swap HOOD_UP and HOOD_DOWN; nothing else needs changing.
        public static final double HOOD_UP   = 0.0;    // all the way up
        public static final double HOOD_DOWN = 0.52;   // all the way down
        /** Where the hood starts (and LB goes back to): all the way down, as before. */
        public static final double HOOD_DEFAULT = HOOD_DOWN;
        /** One adjustment step. */
        public static final double HOOD_STEP = 0.02;
        /** Hood is never sent past these: the lower and higher of HOOD_UP / HOOD_DOWN. */
        public static final double HOOD_MIN = Math.min(HOOD_UP, HOOD_DOWN);
        public static final double HOOD_MAX = Math.max(HOOD_UP, HOOD_DOWN);

        // ---- Brake (holds the robot still while shooting) ----
        public static final double BRAKE_ON  = 0.001;
        public static final double BRAKE_OFF = 0.51;

        private Shooter() {}
    }

    // =================================================================================
    //  TURRET  (two mirrored servos, 4 presets + stick nudge)
    // =================================================================================
    public static final class Turret {
        /** Presets are tr (turret servo RIGHT) positions; tl (LEFT) is worked out from them. */
        // 2026-12-25: pinions re-meshed so BOTH servos point the turret forward at 0.50.
        // Lower value = turret turns right (clockwise), higher = left (anticlockwise).
        // Angles measured from overhead photos (see ANGLE_TR / ANGLE_DEG below).
        public static final double FRONT = 0.50;   // straight ahead
        public static final double LEFT  = 0.79;   // about 90 deg left
        public static final double RIGHT = 0.20;   // about 90 deg right
        public static final double DOWN  = 0.95;   // about 153 deg left (nearly backward)

        /**
         * Servo value -> turret angle, measured 2026-12-25 with both pinions engaged
         * (V3 Turret Servo Tuner, BOTH mode, overhead photos, about +/-3 deg).
         * Degrees: 0 = robot front, + = left (anticlockwise), - = right (clockwise).
         * Not a straight line (left side turns a bit faster near front), so code should
         * interpolate between these points rather than use one deg-per-unit number.
         */
        public static final double[] ANGLE_TR  = {0.01,   0.05,   0.20,  0.35, 0.50, 0.65, 0.80, 0.95, 0.99};
        public static final double[] ANGLE_DEG = {-148.0, -135.0, -91.0, -43.0, 0.0, 54.0, 92.0, 153.0, 165.0};

        /**
         * Safe range for automatic aiming (2026-12-25). NOT enforced yet: presets and the
         * stick still use the full servo range. Reached 0.01 and 0.99 on the bench;
         * 0.05..0.95 leaves margin for the cables at the back of the shooter.
         */
        public static final double SAFE_MIN = 0.05;   // about 135 deg right
        public static final double SAFE_MAX = 0.95;   // about 153 deg left

        /** Each stick nudge moves the turret this much (0.02 = about 6 deg). */
        public static final double NUDGE_STEP = 0.02;

        /**
         * Turret speed limit (2026-12-26). true: the turret turns at most MAX_SPEED_DEG_PER_S
         * toward wherever it is told to go (auto-aim, trim, presets, stick), instead of
         * snapping there at full servo speed. Gentler on the gears, less shake.
         * false: no limit, the servos go straight to the target (as before).
         */
        public static final boolean SPEED_LIMIT_ENABLED = true;
        /** Top turret speed when SPEED_LIMIT_ENABLED (degrees per second). 2026-12-26: 180 -> 300. */
        public static final double MAX_SPEED_DEG_PER_S = 300.0;

        /**
         * true:  tl = 1 - tr + TL_OFFSET  (servos turn opposite ways)
         * false: tl = tr + TL_OFFSET      (same way)
         * 2026-12-25: measured on the robot, both servos turn the SAME way (0 = right,
         * 1 = left), so false.
         */
        public static final boolean TL_MIRRORED = false;
        /**
         * Small correction added to tl's command if it sits slightly off from tr at the
         * same turret angle (e.g. 0.01). Keeps the two from fighting. CHECK on the robot
         * with the V3 Turret Servo Tuner.
         * 2026-12-25: -0.005, measured with both pinions engaged (V3 Turret Servo Tuner,
         * BOTH mode): quietest at tr 0.40, 0.50 and 0.60, same offset at all three.
         */
        public static final double TL_OFFSET = -0.005;

        /**
         * 2026-12-22: turret servos OFF in the V3 TeleOp until they are tuned with the
         * V3 Turret Servo Tuner. false = tr and tl get no signal (limp) and the turret
         * buttons do nothing. Set back to true once the values above are tuned.
         * 2026-12-25: tuned (TL_MIRRORED false, TL_OFFSET -0.005, presets set): ON.
         */
        public static final boolean ENABLED = true;

        private Turret() {}
    }

    // =================================================================================
    //  PINPOINT  (robot position on the field)
    //  The Pinpoint's own settings (config name "pinpoint", pod offsets, encoder
    //  directions, pod type) are NOT here. They come from
    //  pedroPathing/Constants.localizerConstants, the same values the autos use,
    //  so TeleOp and the autos read the field in identical coordinates.
    //
    //  Coordinates are Pedro's: inches from the start corner, heading in degrees,
    //  0 = robot front faces +X, counter-clockwise is positive.
    // =================================================================================
    public static final class Pinpoint {
        /** Where the robot is when TeleOp INIT is pressed (inches, inches, degrees). */
        public static final double START_X = 0.0;
        public static final double START_Y = 0.0;
        public static final double START_HEADING_DEG = 0.0;

        /** In INIT, wait at most this long for the Pinpoint to finish calibrating. */
        public static final long CALIBRATE_TIMEOUT_MS = 1000;

        /**
         * Pose hand-off (2026-12-25): TeleOp starts from the pose the last auto saved
         * (config/PoseStorage) if it was saved within this many seconds. Older = ignored,
         * TeleOp starts from START_X / START_Y / START_HEADING_DEG instead.
         */
        public static final double HANDOFF_MAX_AGE_S = 300;

        /**
         * RESET (gamepad 1 Back / Share, in INIT or during TeleOp): the robot is placed at a
         * known spot and the pose jumps there. 2026-12-25: Pedro origin corner, robot
         * facing the red hive, BACK against one wall and LEFT side against the other.
         * In Pedro's frame (x along one wall, y along the other, counter-clockwise +) that
         * means the robot faces +Y: heading 90. X / Y are the ROBOT CENTER: robot is
         * 17.8 in front-to-back and 16.4 in side-to-side, so
         *   X = 16.4 / 2 = 8.2 (side against the x = 0 wall)
         *   Y = 17.8 / 2 = 8.9 (back against the y = 0 wall)
         */
        public static final double RESET_X = 8.2;
        public static final double RESET_Y = 8.9;
        public static final double RESET_HEADING_DEG = 90.0;

        /**
         * BLUE RESET (2026-12-27, "V3 AutoAim Test (blue)"): the mirror of the red reset spot.
         * Back against the audience wall, RIGHT side against the blue wall (x = 144), facing
         * +Y. Same robot center, so X = 144 - 8.2 (robot is 16.4 in side-to-side).
         */
        public static final double BLUE_RESET_X = 144.0 - RESET_X;   // 135.8
        public static final double BLUE_RESET_Y = RESET_Y;           // 8.9
        public static final double BLUE_RESET_HEADING_DEG = 90.0;

        /**
         * RESET CORNERS (2026-12-30; gamepad 1 Back / Share in the AutoAim TeleOps and the
         * competition TeleOp, in INIT or during TeleOp; the old single RESET / BLUE_RESET spot
         * above is now only used by test/LookupAim). The robot is pushed into a field corner
         * and the pose jumps there. In every corner the robot's BACK is flat on its alliance
         * wall (red x = 0 / blue x = 144), one SIDE flat on the audience (y = 0) or far
         * (y = 144) wall, and the FRONT faces into the field, toward the center line: red
         * heading 0, blue heading 180.
         * Which corner: the one on the half of the field the current pose is in (y below /
         * above RESET_HALF_Y); the AutoAim TeleOps use their alliance's two corners, the
         * competition TeleOp (no alliance) also picks red / blue by x (RESET_HALF_X).
         * X / Y are the ROBOT CENTER: robot 17.8 in front-to-back, 16.4 in side-to-side.
         */
        // 12/30 corner reset COMMENTED OUT for now (see Pinpoint.resetToCorner).
        // public static final double RESET_RED_X = 17.8 / 2.0;               // 8.9
        // public static final double RESET_BLUE_X = 144.0 - 17.8 / 2.0;      // 135.1
        // public static final double RESET_AUDIENCE_Y = 16.4 / 2.0;          // 8.2
        // public static final double RESET_FAR_Y = 144.0 - 16.4 / 2.0;       // 135.8
        // public static final double RESET_RED_HEADING_DEG = 0.0;            // facing the center line
        // public static final double RESET_BLUE_HEADING_DEG = 180.0;         // facing the center line
        // public static final double RESET_HALF_Y = 72.0;                    // audience / far corner
        // public static final double RESET_HALF_X = 72.0;                    // red / blue (competition TeleOp)

        /**
         * TELEOP DEFAULT START (2026-12-28, AutoAim TeleOps): with no recent auto pose, the
         * TeleOp starts at its alliance's AUTO START spot, so drivers can place the robot
         * where the auto starts and just drive. Gamepad 1 Back still jumps to the RESET corner.
         * Same spots as the autos (keep in step with Autonomous/OneHB and test/OneHRTest):
         *   BLUE (1HB): facing the blue wall, LEFT side on the far wall, back on the tile seam
         *               48 in from the blue wall.
         *   RED (1HR):  facing the red wall, LEFT side on the audience wall, back on the tile
         *               seam 48 in from the red wall.
         */
        public static final double BLUE_AUTO_START_X = 104.9;
        public static final double BLUE_AUTO_START_Y = 135.8;
        public static final double BLUE_AUTO_START_HEADING_DEG = 0.0;
        public static final double RED_AUTO_START_X = 39.1;
        public static final double RED_AUTO_START_Y = 8.2;
        public static final double RED_AUTO_START_HEADING_DEG = 180.0;

        private Pinpoint() {}
    }

    // =================================================================================
    //  AIM  (turret lookup-table aiming, 2026-12-25)
    //  Field is 6 x 6 tiles of 24 in. Pedro Y runs from the audience wall (Y = 0) to the
    //  far wall (Y = 144). Shooting only happens in the first two tile rows on either side;
    //  in the middle two rows (HOLD_Y_MIN..HOLD_Y_MAX) the turret holds its last position.
    // =================================================================================
    public static final class Aim {
        /** Middle two tile rows: no aiming here, turret holds. */
        public static final double HOLD_Y_MIN = 48.0;
        public static final double HOLD_Y_MAX = 96.0;

        /** Blend at most this many taught spots (closest first). */
        public static final int NEIGHBORS = 3;
        /**
         * Only blend spots whose aim is within this many degrees of the closest spot's aim.
         * The zones already keep the two hive cells apart; this only guards against a badly
         * saved spot.
         */
        public static final double AGREE_DEG = 90.0;

        /** Turret nudge per stick step in the aim teacher (0.005 = about 1.5 deg). */
        public static final double TEACH_NUDGE_STEP = 0.005;

        /** Red table file on the Control Hub (blue will be mirrored from it later). */
        public static final String RED_TABLE_FILE = "/sdcard/FIRST/biobuzz/aim_red.csv";

        /** Shot log (V3 AutoAim Test, gamepad 1 dpad up = IN / down = MISS): one file, keeps growing. */
        public static final String RED_SHOT_LOG_FILE = "/sdcard/FIRST/biobuzz/shots_red.csv";
        /** Blue shot log ("V3 AutoAim Test (blue)"): one file, keeps growing. */
        public static final String BLUE_SHOT_LOG_FILE = "/sdcard/FIRST/biobuzz/shots_blue.csv";

        /** Auto-aim trim: degrees per gamepad 2 right-stick step (1.5 deg = about 0.005 tr). */
        public static final double AUTO_TRIM_STEP_DEG = 1.5;

        /**
         * Turret correction (2026-12-26), fitted from 39 shots that went in, with the robot
         * facing all four directions (far wall, blue, red wall, audience):
         *     real angle = TURRET_AIM_SCALE * table angle - TURRET_AIM_OFFSET_DEG
         * so auto-aim asks the angle table for (wanted + OFFSET) / SCALE.
         * OFFSET: the turret gears shifted about 13 deg on 2026-12-26 (final mesh).
         * SCALE: the turret turns about 3% less than the measured angle table says.
         * No correction: OFFSET 0, SCALE 1.
         * History: 13.0 / 1 -> 13.1 / 0.905 (no pivot offset) -> 12.8 / 0.972 (with pivot).
         * 2026-12-27: tried -2.2 (15 deg more to the right) after the 19:38 red shots needed
         * -12 to -18 trim; it shot worse, so back to 12.8.
         * 2026-12-27 21:45: turret adjusted (mechanical). With trim -7.5, 18 of 20 red shots
         * went in all over the field, so -7.5 is built in here: 12.8 - 7.5 = 5.3.
         */
        public static final double TURRET_AIM_OFFSET_DEG = 5.3;   // was 12.8
        public static final double TURRET_AIM_SCALE = 0.972;

        /**
         * Where the turret turns, relative to the point Pinpoint reports (inches, robot frame:
         * + forward / + left). Auto-aim measures from here. Fitted 2026-12-26
         * (8.2 in forward, 1.4 in right); without it, shots facing the red wall needed -7.5 deg
         * trim. To check: measure from the robot's center to the turret's turning center.
         */
        public static final double TURRET_PIVOT_FORWARD_IN = 8.2;
        public static final double TURRET_PIVOT_LEFT_IN = -1.4;

        // ---- Fixed aim point (2026-12-26) ----
        // The turret points at one spot on the field, wherever the robot is.
        // Red audience point: fitted from shots that went in on 2026-12-26 (audience row 1,
        // X 8 to 129, two sessions), all within +/-3.5 deg of it. It sits toward the audience
        // from the cell's center because it also soaks up ball spin and the shooter's offset.
        // History: 63.4, 55.7 -> 62.3, 51.0 -> 62.8, 50.4 -> 64.7, 57.8 -> 65.3, 60.8
        // (2026-12-26, 39 shots in all four robot directions, with the turret correction and
        // turret pivot: typical error 2.0 deg, largest 5.1 deg; close to the red audience
        // cell's center, about Y 62.6).
        public static final double RED_AUDIENCE_AIM_X = 65.3;
        public static final double RED_AUDIENCE_AIM_Y = 60.8;
        /**
         * Red far point: fitted 2026-12-26 from 16 far-side shots in all four robot directions
         * (rows 5-6), typical error 2.2 deg, largest 5.0 deg. The plain mirror of the audience
         * point (65.3, 83.2) needed about -10 deg trim everywhere, so it isn't used.
         */
        public static final double RED_FAR_AIM_X = 56.0;
        public static final double RED_FAR_AIM_Y = 91.7;

        /**
         * BLUE aim points (2026-12-27): the red points mirrored across the field's middle line
         * (x -> 144 - x, y the same), assuming the blue side is a left-right mirror of red (red
         * on the left from the audience, each hive with an audience cell and a far cell).
         * Not tested yet: if blue shots all miss to one side, either the field is a 180 deg
         * rotation instead (then blue audience = (144 - RED_FAR_X, 144 - RED_FAR_Y)) or blue
         * needs its own fitted points from the blue shot log.
         */
        // 2026-12-27: blue audience point FITTED from 7 blue audience shots (the mirror
        // (78.7, 60.8) needed -6 to -15 deg trim). 6 of 7 within 3 deg; the 7th was at the
        // turret's limit (TURN ROBOT).
        // 2026-12-27: blue far point FITTED from 6 blue far shots (#37-42, all IN; driver trimmed
        // -4.5 on #38-41). Plain mirror (88.0, 91.7) left 4 shots at -4.4 deg (edge of the hive);
        // the fit keeps all within about +-3 deg.
        public static final double BLUE_AUDIENCE_AIM_X = 93.2;
        public static final double BLUE_AUDIENCE_AIM_Y = 62.5;
        public static final double BLUE_FAR_AIM_X = 84.5;   // was mirror 88.0
        public static final double BLUE_FAR_AIM_Y = 92.5;   // was mirror 91.7

        // ---- Auto-speed (2026-12-26, test) ----
        // Flywheel speed from the distance between the robot and the aim point. Built from
        // the speeds that scored on 2026-12-25/26 (hood down); straight lines between points,
        // the end values outside the range. Driver can add an offset (gamepad 1 RB/LB).
        /** Distance robot -> aim point, inches (increasing). */
        public static final double[] AUTO_SPEED_DIST_IN = { 10, 25, 35, 45, 55, 65, 75, 85 };
        /** Flywheel speed, percent of MAX_RPM, at each distance above. */
        public static final double[] AUTO_SPEED_PERCENT = { 44, 46, 49, 51, 52, 53, 55, 56 };

        private Aim() {}
    }

    // =================================================================================
    //  CAMERA  (Limelight on the turret, AprilTags on the hive; 2026-12-27)
    //  Step 1 = logging only: the tags are shown and saved in the shot log, the turret
    //  aim does not use them yet.
    // =================================================================================
    public static final class Camera {
        /** Limelight pipelines (set up on the Limelight), one per hive cell. */
        public static final int PIPELINE_RED_FAR       = 0;   // tags 30-33
        public static final int PIPELINE_RED_AUDIENCE  = 1;   // tags 34-37
        public static final int PIPELINE_BLUE_AUDIENCE = 2;   // tags 38-41
        public static final int PIPELINE_BLUE_FAR      = 3;   // tags 42-45
        /** First tag id of each pipeline's cell, by pipeline number (each cell = 4 tags). */
        public static final int[] FIRST_TAG = { 30, 34, 38, 42 };
        /** A result older than this (ms) counts as "no tags". */
        public static final long MAX_AGE_MS = 100;
        public static final int POLL_RATE_HZ = 100;
        /** Field Y that splits audience / far for choosing the pipeline (middle of the field). */
        public static final double FAR_PIPELINE_FROM_Y = 72.0;

        private Camera() {}
    }

    // =================================================================================
    //  AUTO  (shared by the autonomous OpModes; values from the team's RoboInit, 2026-12-24)
    // =================================================================================
    public static final class Auto {
        /** Flywheel speed for the preload shot, percent of MAX_RPM (51% = 3060 rpm).
         *  2026-12-28: 53 -> 51; at 53% the 1HB preloads overshot, 51% went in from the
         *  1HB start in the TeleOp (48 in from the aim point). Fixed value, not auto-speed. */
        public static final int SHOOTER_SPEED_PERCENT = 51;
        /** After PLAY: flywheel spins this long before the gate opens. */
        public static final double SPINUP_SECONDS = 3.0;   // 2026-12-28: was 6.0
        /** After PLAY: intake starts collecting at this time (before the gate opens). */
        public static final double INTAKE_START_SECONDS = 2.0;   // 2026-12-28: was 4.0
        /** 1HB preload: extra turret angle (degrees, + = left) on top of the auto-aim.
         *  2026-12-28: from the 1HB start (104.9, 135.8, 0 deg) the preloads went to the right
         *  of the hive; in the blue AutoAim TeleOp at the same pose, trim +10.5 went in. */
        public static final double PRELOAD_TRIM_DEG = 10.5;
        /** Pedro max power while driving through the garden to pick up (1HB / 2HB).
         *  12/28: 0.40 -> 0.95, as the tested red autos. */
        public static final double GARDEN_PICKUP_POWER = 0.95;

        private Auto() {}
    }

    // =================================================================================
    //  CONTROLS  (gamepad cutoffs, both gamepads)
    // =================================================================================
    public static final class Controls {
        /** Every trigger (drive speed, feed, flower bar) counts as held above this (10%). */
        public static final double TRIGGER_PRESSED = 0.10;

        /** Turret stick counts as pushed past this, and as released below NEUTRAL. */
        public static final double TURRET_STICK_THRESHOLD = 0.55;
        public static final double TURRET_STICK_NEUTRAL   = 0.20;
        /** While the turret stick is held, nudge again every this many milliseconds. */
        public static final long TURRET_NUDGE_REPEAT_MS = 120;

        private Controls() {}
    }
}
