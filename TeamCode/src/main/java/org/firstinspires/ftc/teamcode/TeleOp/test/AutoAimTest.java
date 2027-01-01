package org.firstinspires.ftc.teamcode.TeleOp.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConstants.Controls;
import org.firstinspires.ftc.teamcode.components.AimTable;
import org.firstinspires.ftc.teamcode.components.Drive;
import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.components.Pinpoint;
import org.firstinspires.ftc.teamcode.components.ShotLog;
import org.firstinspires.ftc.teamcode.components.Shooter;
import org.firstinspires.ftc.teamcode.components.TagCamera;
import org.firstinspires.ftc.teamcode.components.Turret;
import org.firstinspires.ftc.teamcode.config.AimSpotsRed;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotHardware;

import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/*
 * =====================================================================================
 *  AutoAimTest  (v3 test, 2026-12-26)     Driver Station: "V3 AutoAim Test (red)"
 *  BLUE (2026-12-27): AutoAimTestBlue ("V3 AutoAim Test (blue)") is this same OpMode with
 *  isBlue() = true: blue aim points (RobotConstants.Aim BLUE_*_AIM_X/Y, the red points
 *  mirrored across x = 72), blue reset corners (RobotConstants.Pinpoint RESET_BLUE_X ...), blue
 *  shot log (BLUE_SHOT_LOG_FILE). Everything about the robot itself (turret correction,
 *  pivot, reach, speed table, flywheel, hood, alerts) is shared and not mirrored.
 *  TABLE mode on blue: the red table looked up at the mirrored pose, angle mirrored.
 *  The competition TeleOp (-BioBuzzTeleOp V3) plus turret AUTO-AIM for RED, using the
 *  table built into the code (config/AimSpotsRed). Nothing to upload. The competition
 *  TeleOp is not changed; once this works, auto-aim moves there.
 *
 *  AUTO-AIM (on from PLAY), every loop:
 *   - Pinpoint X, Y, heading -> aim direction on the field -> turret angle =
 *     aim - heading (+ trim) -> tr servo value (measured angle table).
 *   - Two ways to get the aim direction (gamepad 1 B switches, 2026-12-26):
 *       POINT (default): straight at a fixed point on the field
 *              (RobotConstants.Aim RED_AUDIENCE_AIM_X/Y, far rows: RED_FAR_AIM_X/Y).
 *       TABLE: blended from the taught spots (config/AimSpotsRed). Far rows: no spots
 *              yet, so the turret holds.
 *   - Middle two rows: turret holds where it was (both ways).
 *   - If the angle is outside the turret's safe range (SAFE_MIN..SAFE_MAX, about 135 deg
 *     right to about 125 deg left for real, after the turret correction) the turret stops at
 *     the limit and telemetry says TURN ROBOT.
 *   - The pose must be right. Start pose (2026-12-28): the last auto's pose if it ran in the
 *     last 5 min; otherwise this alliance's AUTO START spot (RobotConstants.Pinpoint
 *     *_AUTO_START_*), so the robot can be placed where the auto starts. Gamepad 1 Back
 *     (INIT or driving) = reset at this alliance's RESET spot (RobotConstants.Pinpoint
 *     RESET_* / BLUE_RESET_*). The 12/30 corner reset is commented out for now.
 *
 *  AUTO-SPEED (on from PLAY, 2026-12-26): flywheel speed from the distance to the aim
 *  point (RobotConstants.Aim AUTO_SPEED_DIST_IN / AUTO_SPEED_PERCENT), plus the driver's
 *  offset. Middle rows: keeps the last speed.
 *
 *  GAMEPAD 1: same as the TeleOp (Back = reset pose in the reset corner), plus
 *    B (Circle)           aim mode POINT / TABLE
 *    X (Square)           auto-speed ON / OFF
 *    RB / LB              auto-speed ON: offset +2% / -2% (kept everywhere)
 *                         auto-speed OFF: speed +2% / -2%, as in the TeleOp
 *    A / Y                fixed 50% / 52%; this turns auto-speed OFF (X turns it back on)
 *    dpad up / down       SHOT LOG: save one row as IN / MISS (2026-12-26) to
 *                         RobotConstants.Aim.RED_SHOT_LOG_FILE (one file, keeps growing):
 *                         position, heading, zone, aim point, distance, turret angle,
 *                         trim, servo value, flywheel %, target and actual rpm, hood,
 *                         battery voltage.
 *  GAMEPAD 2: same as the TeleOp, except the turret:
 *    B (Circle)           auto-aim ON / OFF
 *    right stick X        auto-aim ON: trim (1.5 deg per step, kept everywhere)
 *                         auto-aim OFF: nudge the turret by hand, as in the TeleOp
 *    Back (Share)         trim back to 0
 *    dpad up/left/right/down   turret preset; this turns auto-aim OFF (B turns it back on)
 *
 *  RAMP-FULL ALERT (2026-12-26): while collecting, if the front intake's current stays above
 *  RobotConstants.Intake.FULL_ALERT_AMPS (2.5 A, about 5 balls) for 0.5 s, both gamepads
 *  rumble (3 blips) and the Intake line says RAMP FULL. The intake keeps running.
 *
 *  TAGS (2026-12-27, step 1 = LOGGING ONLY): the Limelight on the turret reads the hive
 *  AprilTags of this alliance's cell: audience half -> audience cell, far half -> far cell
 *  (pipeline picked automatically, RobotConstants.Camera). The "Tags" line shows what it
 *  sees; each shot-log row also saves the tags (pipeline, count, ids, average tx/ty, age,
 *  and per tag id:tx:distance). The turret aim does NOT use the tags yet.
 *  New shot-log columns: an old log file with the old columns is renamed (..._before_...).
 *
 *  INIT moves nothing (G403). Servos get their first command after PLAY.
 * =====================================================================================
 */
@TeleOp(name = "V3 AutoAim Test (red)", group = "v3 Test")
public class AutoAimTest extends LinearOpMode {

    /** RED here; AutoAimTestBlue overrides this to true. */
    protected boolean isBlue() { return false; }

    private boolean blue = false;

    @Override
    public void runOpMode() {
        blue = isBlue();
        final String alliance = blue ? "blue" : "red";

        // ---------------- INIT ----------------
        // Nothing moves here: motors held at 0, servos only get their starting
        // positions in the first loop after PLAY (FTC rule G403).
        RobotHardware hw = new RobotHardware(hardwareMap);
        Drive drive = new Drive(hw);
        Intake intake = new Intake(hw);
        Shooter shooter = new Shooter(hw);
        Turret turret = new Turret(hw);
        Pinpoint pinpoint = new Pinpoint(hardwareMap);
        TagCamera tagCam = new TagCamera(hardwareMap);
        AimTable table = AimTable.fromRows("built-in AimSpotsRed", AimSpotsRed.SPOTS);

        // Auto-aim state
        boolean autoAim = true;          // on from PLAY
        boolean usePoint = true;         // POINT (fixed aim point) or TABLE (taught spots)
        boolean autoSpeed = true;        // flywheel speed from distance, on from PLAY
        int speedOffset = 0;             // driver's +/- on top of auto-speed (percent)
        double speedDist = Double.NaN;   // last distance used for auto-speed (inches)
        double trimDeg = 0.0;            // + = left
        String aimStatus = "starting";
        double aimCmdDeg = Double.NaN;   // last turret angle auto-aim asked for
        final double safeMinDeg = Turret.angleForPosition(RobotConstants.Turret.SAFE_MIN);
        final double safeMaxDeg = Turret.angleForPosition(RobotConstants.Turret.SAFE_MAX);

        // Shot log (gamepad 1 dpad up = IN, down = MISS): one row per press
        ShotLog shotLog = new ShotLog(blue ? RobotConstants.Aim.BLUE_SHOT_LOG_FILE : RobotConstants.Aim.RED_SHOT_LOG_FILE,
                "shot", "time", "result", "x_in", "y_in", "heading_deg", "zone",
                "aim_mode", "aim_x", "aim_y", "dist_in", "auto_aim", "aim_status",
                "turret_cmd_deg", "turret_real_deg", "trim_deg", "turret_tr", "turret_moving",
                "speed_pct", "target_rpm", "top_rpm", "bottom_rpm", "flywheel_on",
                "auto_speed", "speed_offset", "hood", "battery_v",
                "tag_pipeline", "tag_count", "tag_ids", "tag_tx", "tag_ty", "tag_age_ms", "tag_detail");
        String shotMsg = String.format(Locale.US, "%d shots in file  (GP1 dpad up = IN, down = MISS)",
                shotLog.getShots());
        if (shotLog.getNote() != null) shotMsg += "  [" + shotLog.getNote() + "]";

        drive.init();
        intake.init();       // motors stopped; after PLAY: flower bar UP
        shooter.init();      // flywheel off; after PLAY: gate closed, brake off, hood default
        turret.init();       // after PLAY: FRONT

        telemetry.addLine("Calibrating Pinpoint - keep the robot STILL");
        telemetry.update();
        pinpoint.init();     // re-zero IMU, then start pose from RobotConstants.Pinpoint
        tagCam.start(TagCamera.pipelineFor(blue, false));   // camera only, nothing moves

        // Start pose: hand-off from the last auto if it is recent, else the default start
        String poseFrom;
        if (PoseStorage.isFresh(RobotConstants.Pinpoint.HANDOFF_MAX_AGE_S)) {
            pinpoint.setPose(PoseStorage.getX(), PoseStorage.getY(), PoseStorage.getHeadingDeg());
            poseFrom = String.format("auto \"%s\" (%.0f s ago)", PoseStorage.getSource(), PoseStorage.ageSeconds());
        } else {
            poseFrom = autoStartPose(pinpoint);   // no recent auto: this alliance's auto start
        }

        // Button edge detection (a press counts once)
        Edge g1Rb = new Edge(), g1Lb = new Edge(), g1A = new Edge(), g1Y = new Edge();
        Edge g1Back = new Edge(), g1B = new Edge(), g1X = new Edge();
        Edge g1Up = new Edge(), g1Down = new Edge();
        Edge g2A = new Edge(), g2Y = new Edge(), g2X = new Edge(), g2B = new Edge();
        Edge g2Rb = new Edge(), g2Lb = new Edge(), g2Back = new Edge();
        StickRepeater hoodStick = new StickRepeater();
        StickRepeater trimStick = new StickRepeater();

        // Wait for PLAY, showing the live position so drivers can check the Pinpoint
        while (opModeInInit()) {
            pinpoint.update();
            updateTags(tagCam, pinpoint.getY());
            if (g1Back.pressed(gamepad1.back || gamepad1.share)) {
                poseFrom = resetPose(pinpoint);
            }
            telemetry.addLine("V3 AutoAim Test (" + alliance + ") ready   ALLIANCE: " + alliance.toUpperCase());
            telemetry.addData("Aim table", "%d spots (audience %d / far %d)", table.size(),
                    table.count(AimTable.Zone.AUDIENCE), table.count(AimTable.Zone.FAR));
            hw.addTelemetry(telemetry);
            pinpoint.addTelemetry(telemetry);
            telemetry.addData("Pose from", poseFrom);
            telemetry.addLine(blue
                    ? "Start = 1HB spot (facing blue wall, left side on far wall, back on 48 in seam). "
                      + "GP1 Back = BLUE reset corner (back to audience wall, RIGHT side to blue wall)"
                    : "Start = 1HR spot (facing red wall, left side on audience wall, back on 48 in seam). "
                      + "GP1 Back = RED reset corner (back to audience wall, LEFT side to red wall)");
            telemetry.addLine("GP2: B auto-aim on/off, right stick trim, Back trim 0");
            telemetry.addLine("GP1 B: aim mode POINT / TABLE (starts POINT)");
            telemetry.addLine("GP1 X: auto-speed on/off (starts ON), RB/LB offset");
            telemetry.addData("Shot log", shotMsg);
            tagCam.addTelemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) return;
        PoseStorage.clear();     // used once: a later TeleOp run won't reuse this auto's pose

        // ---------------- LOOP ----------------
        try {
            while (opModeIsActive()) {
                // 1. Fresh sensor readings for this loop (one bulk read per hub)
                hw.clearBulkCache();
                pinpoint.update();   // robot position (display only for now)
                updateTags(tagCam, pinpoint.getY());   // tags: logging only, not used for aim

                // 2. Driver (gamepad 1)
                drive.setInput(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        gamepad1.right_trigger, gamepad1.left_trigger);

                // Flywheel speed: RB/LB = offset while auto-speed is on, else the speed itself
                int step = RobotConstants.Shooter.SPEED_STEP_PERCENT;
                if (g1Rb.pressed(gamepad1.right_bumper)) {
                    if (autoSpeed) speedOffset += step; else shooter.adjustSpeedPercent(step);
                }
                if (g1Lb.pressed(gamepad1.left_bumper)) {
                    if (autoSpeed) speedOffset -= step; else shooter.adjustSpeedPercent(-step);
                }
                if (g1A.pressed(gamepad1.a || gamepad1.cross)) {
                    autoSpeed = false;
                    shooter.setSpeedPercent(RobotConstants.Shooter.DEFAULT_SPEED_PERCENT);
                }
                if (g1Y.pressed(gamepad1.y || gamepad1.triangle)) {
                    autoSpeed = false;
                    shooter.setSpeedPercent(RobotConstants.Shooter.PRESET_SPEED_PERCENT);
                }
                if (g1X.pressed(gamepad1.x || gamepad1.square)) autoSpeed = !autoSpeed;

                // Auto-speed: distance to the aim point -> speed (+ offset). Middle rows: keep.
                if (autoSpeed && AimTable.zoneOf(pinpoint.getY()) != AimTable.Zone.HOLD) {
                    // From the robot's center, as the speed table was built (not the turret pivot)
                    speedDist = Math.hypot(aimPointX(pinpoint.getY()) - pinpoint.getX(),
                                           aimPointY(pinpoint.getY()) - pinpoint.getY());
                    double pct = interpolate(RobotConstants.Aim.AUTO_SPEED_DIST_IN,
                                             RobotConstants.Aim.AUTO_SPEED_PERCENT, speedDist);
                    shooter.setSpeedPercent((int) Math.round(pct) + speedOffset);
                }
                if (g1Back.pressed(gamepad1.back || gamepad1.share)) poseFrom = resetPose(pinpoint);
                if (g1B.pressed(gamepad1.b || gamepad1.circle))    usePoint = !usePoint;

                // 3. Operator (gamepad 2)
                if (g2A.pressed(gamepad2.a || gamepad2.cross))     intake.toggleCollect();
                if (g2Y.pressed(gamepad2.y || gamepad2.triangle))  intake.toggleReverse();
                if (g2X.pressed(gamepad2.x || gamepad2.square))    shooter.toggleFlywheel();
                // B = auto-aim on / off (auto-brake is not used, 2026-12-24)
                if (g2B.pressed(gamepad2.b || gamepad2.circle))    autoAim = !autoAim;
                if (g2Back.pressed(gamepad2.back || gamepad2.share)) trimDeg = 0.0;
                if (g2Rb.pressed(gamepad2.right_bumper))           shooter.toggleBrake();

                intake.setFlowerEngaged(gamepad2.right_trigger > Controls.TRIGGER_PRESSED);

                // Turret: a dpad preset wins and turns auto-aim off
                boolean dpad = gamepad2.dpad_up || gamepad2.dpad_left
                        || gamepad2.dpad_right || gamepad2.dpad_down;
                if (dpad) {
                    autoAim = false;
                    if (gamepad2.dpad_up)          turret.goTo(Turret.Preset.FRONT);
                    else if (gamepad2.dpad_left)   turret.goTo(Turret.Preset.LEFT);
                    else if (gamepad2.dpad_right)  turret.goTo(Turret.Preset.RIGHT);
                    else                           turret.goTo(Turret.Preset.DOWN);
                } else if (!autoAim) {
                    turret.nudgeFromStick(gamepad2.right_stick_x);
                } else {
                    // stick right (+1) = trim to the right = smaller angle
                    trimDeg -= trimStick.step(gamepad2.right_stick_x) * RobotConstants.Aim.AUTO_TRIM_STEP_DEG;
                }

                // Auto-aim: table angle for where the robot is and faces, plus trim
                if (autoAim && !dpad) {
                    double tableDeg = usePoint
                            ? pointTurretAngle(pinpoint.getX(), pinpoint.getY(), pinpoint.getHeadingDeg())   // from the turret pivot
                            : tableTurretAngle(table, pinpoint.getX(), pinpoint.getY(), pinpoint.getHeadingDeg());
                    if (Double.isNaN(tableDeg)) {
                        aimStatus = AimTable.zoneOf(pinpoint.getY()) == AimTable.Zone.HOLD
                                ? "HOLD (middle rows)" : "HOLD (no spots in this zone)";
                        aimCmdDeg = Double.NaN;
                    } else {
                        // Real turret angle wanted (+ trim), then the turret correction:
                        // angle-table degrees = (real + OFFSET) / SCALE
                        double want = AimTable.diffDeg(tableDeg + trimDeg, 0.0);   // -180..180
                        double tableAngle = (want + RobotConstants.Aim.TURRET_AIM_OFFSET_DEG)
                                / RobotConstants.Aim.TURRET_AIM_SCALE;
                        double cmd = Math.max(safeMinDeg, Math.min(safeMaxDeg, tableAngle));
                        turret.setPosition(Turret.positionForAngle(cmd));
                        aimCmdDeg = cmd;
                        aimStatus = cmd != tableAngle ? "TURN ROBOT (out of reach)" : "AIMING";
                    }
                } else if (!autoAim) {
                    aimStatus = "OFF (B to turn on)";
                    aimCmdDeg = Double.NaN;
                }

                // Hood: left stick up = one step up (stick Y is negative when pushed up)
                int hoodStep = hoodStick.step(-gamepad2.left_stick_y);
                if (hoodStep != 0) shooter.adjustHood(hoodStep);
                if (g2Lb.pressed(gamepad2.left_bumper)) shooter.resetHood();

                // 4. Gate, same as MainTeleOp11_20: while left trigger is held the gate
                //    is open and intake2 runs at full power (toward the flywheel, or full
                //    backwards if the intake is reversing). No flywheel-speed check.
                boolean gateOpen = gamepad2.left_trigger > Controls.TRIGGER_PRESSED;
                shooter.setGateOpen(gateOpen);
                intake.setFeeding(gateOpen);

                // Shooting rule: COMMENTED OUT FOR NOW, will be added back later.
                // It opened the gate and fed (intake2 at feed power) only while both
                // flywheel motors were at speed and the intake wasn't reversing.
                // boolean wantShot = gamepad2.left_trigger > Controls.TRIGGER_PRESSED;
                // boolean canShoot = shooter.isAtSpeed() && intake.getMode() != Intake.Mode.REVERSE;
                // boolean feeding = wantShot && canShoot;
                // shooter.setGateOpen(feeding);
                // intake.setFeeding(feeding);

                // 5. Brake holds the robot -> drive stops
                drive.setLocked(shooter.isBrakeOn());

                // 6. Send everything to the hardware
                drive.update();
                intake.update();
                shooter.update();
                turret.update();

                // Ramp-full alert: both gamepads rumble once (RobotConstants.Intake FULL_ALERT_*)
                if (intake.updateFullAlert()) {
                    gamepad1.rumbleBlips(3);
                    gamepad2.rumbleBlips(3);
                }

                // 7. Shot log: gamepad 1 dpad up = IN, down = MISS (one row per press)
                boolean logIn = g1Up.pressed(gamepad1.dpad_up);
                boolean logMiss = g1Down.pressed(gamepad1.dpad_down);
                if (logIn || logMiss) {
                    String result = logIn ? "IN" : "MISS";
                    double x = pinpoint.getX(), y = pinpoint.getY(), h = pinpoint.getHeadingDeg();
                    double ax = aimPointX(y), ay = aimPointY(y);
                    double realDeg = Double.isNaN(aimCmdDeg) ? Double.NaN
                            : RobotConstants.Aim.TURRET_AIM_SCALE * aimCmdDeg - RobotConstants.Aim.TURRET_AIM_OFFSET_DEG;
                    int n = shotLog.save(
                            shotLog.nextShotNumber(),
                            new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date()),
                            result, x, y, h, AimTable.zoneOf(y),
                            usePoint ? "POINT" : "TABLE", ax, ay, Math.hypot(ax - x, ay - y),
                            autoAim ? "ON" : "OFF", aimStatus,
                            aimCmdDeg, realDeg, trimDeg, turret.getPosition(), turret.isMoving() ? "yes" : "no",
                            shooter.getSpeedPercent(), shooter.getTargetRpm(),
                            shooter.getRpmTop(), shooter.getRpmBottom(), shooter.isFlywheelOn() ? "yes" : "no",
                            autoSpeed ? "ON" : "OFF", speedOffset, shooter.getHood(), batteryVolts(),
                            tagCam.getPipeline(), tagCam.getCount(), tagCam.getIds(),
                            tagCam.getTx(), tagCam.getTy(), tagCam.getAgeMs(), tagCam.getDetail());
                    shotMsg = n > 0
                            ? String.format(Locale.US, "saved shot #%d (%s)  (GP1 dpad up = IN, down = MISS)", n, result)
                            : "NOT SAVED: " + shotLog.getLastError();
                }

                // 8. Telemetry
                telemetry.addData("Alliance", alliance.toUpperCase());
                telemetry.addData("Shot log", shotMsg);
                // (Shooting rule telemetry, commented out with the rule above)
                // if (wantShot && !canShoot) {
                //     telemetry.addData("Shoot", intake.getMode() == Intake.Mode.REVERSE
                //             ? "WAIT: intake is reversing" : "WAIT: flywheel not at speed");
                // }
                telemetry.addData("Auto-aim", "%s%s", aimStatus,
                        Double.isNaN(aimCmdDeg) ? "" : String.format("  turret %.1f deg", aimCmdDeg));
                telemetry.addData("Aim mode", usePoint
                        ? String.format("POINT (%.1f, %.1f)  (GP1 B = table)", aimPointX(pinpoint.getY()), aimPointY(pinpoint.getY()))
                        : "TABLE (" + table.size() + " spots)  (GP1 B = point)");
                telemetry.addData("Trim", "%+.1f deg  (GP2 Back = 0)  turret fix %+.1f x%.3f",
                        trimDeg, RobotConstants.Aim.TURRET_AIM_OFFSET_DEG, RobotConstants.Aim.TURRET_AIM_SCALE);
                telemetry.addData("Auto-speed", autoSpeed
                        ? String.format("ON %d%%  dist %.0f in  offset %+d  (GP1 X = off)",
                                shooter.getSpeedPercent(), speedDist, speedOffset)
                        : String.format("OFF %d%%  (GP1 X = on)", shooter.getSpeedPercent()));
                telemetry.addData("Zone", AimTable.zoneOf(pinpoint.getY()));
                tagCam.addTelemetry(telemetry);
                shooter.addTelemetry(telemetry);
                pinpoint.addTelemetry(telemetry);
                telemetry.addData("Pose from", poseFrom);
                drive.addTelemetry(telemetry);
                intake.addTelemetry(telemetry);
                turret.addTelemetry(telemetry);
                if (!hw.allPresent()) hw.addTelemetry(telemetry);
                telemetry.update();
            }
        } finally {
            // ---------------- STOP ----------------
            drive.stop();
            intake.stop();       // motors off, flower bar UP
            shooter.stop();      // flywheel off, gate closed, brake released
            turret.stop();
            tagCam.stop();
        }
    }

    /** Tags: this alliance's cell for the half of the field the robot is in, then read. */
    private void updateTags(TagCamera tagCam, double y) {
        tagCam.setPipeline(TagCamera.pipelineFor(blue, y >= RobotConstants.Camera.FAR_PIPELINE_FROM_Y));
        tagCam.update();
    }

    // =================================================================================
    //  Small helpers
    // =================================================================================

    // ---- Fixed aim point ----------------------------------------------------------

    /** Aim point X for a robot at this Y: audience point in the audience rows, far point otherwise. */
    private double aimPointX(double y) {
        boolean far = AimTable.zoneOf(y) == AimTable.Zone.FAR;
        if (blue) return far ? RobotConstants.Aim.BLUE_FAR_AIM_X : RobotConstants.Aim.BLUE_AUDIENCE_AIM_X;
        return far ? RobotConstants.Aim.RED_FAR_AIM_X : RobotConstants.Aim.RED_AUDIENCE_AIM_X;
    }

    private double aimPointY(double y) {
        boolean far = AimTable.zoneOf(y) == AimTable.Zone.FAR;
        if (blue) return far ? RobotConstants.Aim.BLUE_FAR_AIM_Y : RobotConstants.Aim.BLUE_AUDIENCE_AIM_Y;
        return far ? RobotConstants.Aim.RED_FAR_AIM_Y : RobotConstants.Aim.RED_AUDIENCE_AIM_Y;
    }

    /**
     * TABLE mode: the red table. On blue, look it up at the mirrored pose (x -> 144 - x,
     * heading -> 180 - heading) and mirror the answer (left <-> right). Rough: the turret
     * pivot is not centered, so blue TABLE mode is only a fallback; POINT is the one to use.
     */
    private double tableTurretAngle(AimTable table, double x, double y, double headingDeg) {
        if (!blue) return table.turretAngleAt(x, y, headingDeg);
        double a = table.turretAngleAt(144.0 - x, y, AimTable.diffDeg(180.0 - headingDeg, 0.0));
        return Double.isNaN(a) ? a : -a;
    }

    /** Straight lines between (xs, ys) points; outside the range, the end value. xs increasing. */
    private static double interpolate(double[] xs, double[] ys, double x) {
        if (Double.isNaN(x)) return ys[0];
        if (x <= xs[0]) return ys[0];
        int n = xs.length;
        if (x >= xs[n - 1]) return ys[n - 1];
        for (int i = 1; i < n; i++) {
            if (x <= xs[i]) {
                double f = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
                return ys[i - 1] + f * (ys[i] - ys[i - 1]);
            }
        }
        return ys[n - 1];
    }

    /**
     * Turret angle (degrees, + = left) to point at the aim point from (x, y) facing
     * headingDeg, or NaN in the middle rows (hold).
     */
    private double pointTurretAngle(double x, double y, double headingDeg) {
        if (AimTable.zoneOf(y) == AimTable.Zone.HOLD) return Double.NaN;
        double[] piv = turretPivot(x, y, headingDeg);   // aim from where the turret turns
        double bearing = Math.toDegrees(Math.atan2(aimPointY(y) - piv[1], aimPointX(y) - piv[0]));
        return AimTable.diffDeg(bearing, headingDeg);
    }

    /** Field position of the turret's turning center (RobotConstants.Aim TURRET_PIVOT_*). */
    private static double[] turretPivot(double x, double y, double headingDeg) {
        double h = Math.toRadians(headingDeg);
        double f = RobotConstants.Aim.TURRET_PIVOT_FORWARD_IN, l = RobotConstants.Aim.TURRET_PIVOT_LEFT_IN;
        return new double[] { x + f * Math.cos(h) - l * Math.sin(h),
                              y + f * Math.sin(h) + l * Math.cos(h) };
    }

    /** Lowest battery voltage the hubs report (0 if none found). */
    private double batteryVolts() {
        double v = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double r = s.getVoltage();
            if (r > 0) v = Math.min(v, r);
        }
        return Double.isInfinite(v) ? 0.0 : v;
    }

    /** Gamepad 1 Back: the robot is at its alliance's RESET spot, so set the pose there. */
    /** No recent auto: start at this alliance's auto start spot (same as 1HB / 1HR). */
    private String autoStartPose(Pinpoint pinpoint) {
        if (blue) {
            pinpoint.setPose(RobotConstants.Pinpoint.BLUE_AUTO_START_X,
                    RobotConstants.Pinpoint.BLUE_AUTO_START_Y,
                    RobotConstants.Pinpoint.BLUE_AUTO_START_HEADING_DEG);
            return "1HB AUTO START spot (no recent auto; GP1 Back = reset corner)";
        }
        pinpoint.setPose(RobotConstants.Pinpoint.RED_AUTO_START_X,
                RobotConstants.Pinpoint.RED_AUTO_START_Y,
                RobotConstants.Pinpoint.RED_AUTO_START_HEADING_DEG);
        return "1HR AUTO START spot (no recent auto; GP1 Back = reset corner)";
    }

    /** Gamepad 1 Back: the robot is at its alliance's RESET spot, so set the pose there. */
    private String resetPose(Pinpoint pinpoint) {
        // 12/30 corner reset COMMENTED OUT for now (only red audience / blue far worked: the
        // corner was picked from the stale pose). Back to the single RESET spot.
        // return pinpoint.resetToCorner(blue);
        if (blue) {
            pinpoint.setPose(RobotConstants.Pinpoint.BLUE_RESET_X,
                    RobotConstants.Pinpoint.BLUE_RESET_Y,
                    RobotConstants.Pinpoint.BLUE_RESET_HEADING_DEG);
            return "BLUE RESET spot (gamepad 1 Back)";
        }
        pinpoint.setPose(RobotConstants.Pinpoint.RESET_X,
                RobotConstants.Pinpoint.RESET_Y,
                RobotConstants.Pinpoint.RESET_HEADING_DEG);
        return "RESET spot (gamepad 1 Back)";
    }

    /** Turns a held button into a single "pressed" event. */
    private static class Edge {
        private boolean last = false;

        boolean pressed(boolean now) {
            boolean p = now && !last;
            last = now;
            return p;
        }
    }

    /**
     * Turns a stick into +1 / -1 steps: one step per push, repeating while held.
     * Uses the same feel as the turret nudge (cutoffs and repeat time in Controls).
     */
    private static class StickRepeater {
        private int direction = 0;
        private long nextStepMs = 0;

        int step(double value) {
            int dir = direction;
            if (value >= Controls.TURRET_STICK_THRESHOLD)              dir = 1;
            else if (value <= -Controls.TURRET_STICK_THRESHOLD)        dir = -1;
            else if (Math.abs(value) <= Controls.TURRET_STICK_NEUTRAL) dir = 0;

            long now = System.currentTimeMillis();
            int out = 0;
            if (dir != 0 && (dir != direction || now >= nextStepMs)) {
                out = dir;
                nextStepMs = now + Controls.TURRET_NUDGE_REPEAT_MS;
            }
            direction = dir;
            return out;
        }
    }
}
