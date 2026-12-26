package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import static org.firstinspires.ftc.teamcode.config.RobotConstants.Shooter.*;
import org.firstinspires.ftc.teamcode.config.RobotHardware;

/*
 * =====================================================================================
 *  Shooter  (v3)
 *  Owns everything that shoots:
 *    outtakeTop + outtakeBottom   two flywheel motors on ONE shared shaft (both with encoders)
 *    gate           lets pollen into the flywheel
 *    brake          holds the robot still while shooting
 *    hood           adjusts the pollen's trajectory
 *  Settings: RobotConstants.Shooter.
 *
 *  FLYWHEEL
 *   - Both motors get the same target speed (speed % of MAX_RPM) with speed control.
 *   - isAtSpeed() is true only when the flywheel is on, BOTH motors are within
 *     AT_SPEED_TOLERANCE of the target, and they agree with each other.
 *   - If the two motors differ by more than MOTOR_MISMATCH_LIMIT (a wrong direction,
 *     an unplugged encoder or motor), telemetry warns and isAtSpeed() stays false,
 *     so the TeleOp never feeds on a bad flywheel.
 *   - A missing motor also keeps isAtSpeed() false.
 *
 *  GATE
 *   - setGateOpen(true/false). The TeleOp opens it only when isAtSpeed().
 *
 *  BRAKE
 *   - By hand: toggleBrake() (gamepad 2 right bumper).
 *   - Auto-brake: toggleAutoBrake() (gamepad 2 B). While auto-brake is on, the brake
 *     engages whenever the gate is open and releases when it closes.
 *   - isBrakeOn() tells the TeleOp to lock the drive.
 *
 *  HOOD
 *   - Starts at HOOD_DEFAULT (down); adjustHood(+1) moves it one HOOD_STEP UP and
 *     adjustHood(-1) one step DOWN, whichever way the servo numbers run (HOOD_UP /
 *     HOOD_DOWN). resetHood() goes back to default. Always kept within HOOD_MIN..HOOD_MAX.
 *   - Later: set automatically from the distance to the goal (setHood(position)).
 *
 *  Same four methods as every v3 subsystem: init(), update(), stop(), addTelemetry().
 * =====================================================================================
 */
public class Shooter {

    private final DcMotorEx outtakeTop, outtakeBottom;
    private final Servo gate, brake, hood;

    // ---- Flywheel state ----
    private boolean flywheelOn = false;
    private int speedPercent = DEFAULT_SPEED_PERCENT;
    private double rpmTop = 0, rpmBottom = 0;    // measured this loop
    private double lastVelocitySent = Double.NaN;

    // ---- Gate / brake / hood state ----
    private boolean gateOpen = false;
    private boolean manualBrake = false;
    private boolean autoBrake = false;
    private double hoodPosition = HOOD_DEFAULT;
    private double lastGate = Double.NaN, lastBrake = Double.NaN, lastHood = Double.NaN;

    public Shooter(RobotHardware hw) {
        outtakeTop = hw.outtakeTop;
        outtakeBottom = hw.outtakeBottom;
        gate = hw.gate;
        brake = hw.brake;
        hood = hw.hood;
    }

    /**
     *  Call once in INIT: motors set up and held at 0. Gate closed, brake off and hood at
     *  default are set as the STARTING positions.
     *  NO servo moves here (FTC rule G403: nothing may move when INIT is pressed between
     *  AUTO and TELEOP). The positions are only remembered; the first update() after
     *  PLAY sends them.
     */
    public void init() {
        for (DcMotorEx m : new DcMotorEx[]{outtakeTop, outtakeBottom}) {
            if (m == null) continue;
            m.setZeroPowerBehavior(STOP_BEHAVIOR);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            applyPidf(m);
            m.setVelocity(0);
        }
        if (outtakeTop != null) outtakeTop.setDirection(OUTTAKE_TOP_DIR);
        if (outtakeBottom != null) outtakeBottom.setDirection(OUTTAKE_BOTTOM_DIR);

        flywheelOn = false;
        speedPercent = DEFAULT_SPEED_PERCENT;
        lastVelocitySent = 0;

        gateOpen = false;
        manualBrake = false;
        autoBrake = false;
        hoodPosition = HOOD_DEFAULT;
        lastGate = lastBrake = lastHood = Double.NaN;   // first update() after PLAY sends them
    }

    // =================================================================================
    //  FLYWHEEL
    // =================================================================================

    public void setFlywheelOn(boolean on) { flywheelOn = on; }
    public void toggleFlywheel()         { flywheelOn = !flywheelOn; }
    public boolean isFlywheelOn()        { return flywheelOn; }

    /** Speed as a percent of MAX_RPM, kept within 0..100. */
    public void setSpeedPercent(int percent)  { speedPercent = Math.max(0, Math.min(100, percent)); }
    public void adjustSpeedPercent(int delta) { setSpeedPercent(speedPercent + delta); }
    public int getSpeedPercent()              { return speedPercent; }

    /** Target rpm for the current speed percent (whether or not the flywheel is on). */
    public double getTargetRpm() { return MAX_RPM * speedPercent / 100.0; }

    public double getRpmTop() { return rpmTop; }
    public double getRpmBottom() { return rpmBottom; }

    /** true when both motors are present, not disagreeing, and within tolerance of the target. */
    public boolean isAtSpeed() {
        if (!flywheelOn || outtakeTop == null || outtakeBottom == null) return false;
        double target = getTargetRpm();
        if (target <= 0 || motorsDisagree()) return false;
        double tol = AT_SPEED_TOLERANCE * target;
        return Math.abs(rpmTop - target) <= tol && Math.abs(rpmBottom - target) <= tol;
    }

    /** true if the two motors' speeds differ by more than MOTOR_MISMATCH_LIMIT of the target. */
    public boolean motorsDisagree() {
        double target = getTargetRpm();
        if (!flywheelOn || target <= 0 || outtakeTop == null || outtakeBottom == null) return false;
        return Math.abs(rpmTop - rpmBottom) > MOTOR_MISMATCH_LIMIT * target;
    }

    // =================================================================================
    //  GATE
    // =================================================================================

    public void setGateOpen(boolean open) { gateOpen = open; }
    public boolean isGateOpen()           { return gateOpen; }

    // =================================================================================
    //  BRAKE
    // =================================================================================

    /** Brake by hand on/off (gamepad 2 right bumper). */
    public void toggleBrake()              { manualBrake = !manualBrake; }
    public void setBrake(boolean on)       { manualBrake = on; }
    /** Auto-brake on/off (gamepad 2 B): brake whenever the gate is open. */
    public void toggleAutoBrake()          { autoBrake = !autoBrake; }
    public void setAutoBrake(boolean on)   { autoBrake = on; }
    public boolean isAutoBrake()           { return autoBrake; }

    /** true if the brake is holding the robot (by hand, or auto with the gate open). */
    public boolean isBrakeOn() {
        return manualBrake || (autoBrake && gateOpen);
    }

    // =================================================================================
    //  HOOD
    // =================================================================================

    /** Set the hood directly (later: from the distance to the goal). Kept within limits. */
    public void setHood(double position) {
        hoodPosition = Math.max(HOOD_MIN, Math.min(HOOD_MAX, position));
    }
    /** Move the hood by a number of HOOD_STEPs: +1 = one step UP, -1 = one step DOWN. */
    public void adjustHood(int steps) {
        double upSign = Math.signum(HOOD_UP - HOOD_DOWN);   // -1 now: up is the smaller number
        setHood(hoodPosition + steps * HOOD_STEP * upSign);
    }
    public void resetHood()                { setHood(HOOD_DEFAULT); }
    public double getHood()                { return hoodPosition; }

    // =================================================================================
    //  LOOP
    // =================================================================================

    /**
     * Call once per loop, AFTER hw.clearBulkCache():
     * reads both motor speeds, then sends flywheel speed, gate, brake and hood.
     */
    public void update() {
        rpmTop = (outtakeTop != null) ? outtakeTop.getVelocity() * 60.0 / TICKS_PER_REV : 0;
        rpmBottom = (outtakeBottom != null) ? outtakeBottom.getVelocity() * 60.0 / TICKS_PER_REV : 0;

        double velocity = flywheelOn ? getTargetRpm() * TICKS_PER_REV / 60.0 : 0;
        if (velocity != lastVelocitySent) {              // only send when it changes
            if (outtakeTop != null) outtakeTop.setVelocity(velocity);
            if (outtakeBottom != null) outtakeBottom.setVelocity(velocity);
            lastVelocitySent = velocity;
        }

        sendServos();
    }

    /** Flywheel off, gate closed, brake released. */
    public void stop() {
        flywheelOn = false;
        gateOpen = false;
        manualBrake = false;
        autoBrake = false;
        if (outtakeTop != null) outtakeTop.setVelocity(0);
        if (outtakeBottom != null) outtakeBottom.setVelocity(0);
        lastVelocitySent = 0;
        sendServos();
    }

    /** Telemetry: flywheel, then any warning, then gate / brake / hood. */
    public void addTelemetry(Telemetry telemetry) {
        String state = !flywheelOn ? "OFF"
                : isAtSpeed() ? "READY"
                : "SPINNING UP";
        telemetry.addData("Shooter", "%s  top %.0f / bottom %.0f of %.0f rpm (%d%%)",
                state, rpmTop, rpmBottom, getTargetRpm(), speedPercent);

        if (outtakeTop == null || outtakeBottom == null) {
            telemetry.addData("Shooter WARNING", "missing %s%s: shooting blocked",
                    outtakeTop == null ? "outtakeTop " : "", outtakeBottom == null ? "outtakeBottom" : "");
        } else if (motorsDisagree()) {
            telemetry.addData("Shooter WARNING",
                    "top and bottom motors disagree: check their directions / encoders");
        }

        telemetry.addData("Gate / Brake", "%s / %s%s",
                gateOpen ? "OPEN" : "CLOSED",
                isBrakeOn() ? "ON" : "OFF",
                autoBrake ? " (auto-brake on)" : "");
        telemetry.addData("Hood", "%.2f  (up %.2f / down %.2f)", hoodPosition, HOOD_UP, HOOD_DOWN);
    }

    // ---------------------------------------------------------------------------------

    private void sendServos() {
        double g = gateOpen ? GATE_OPEN : GATE_CLOSED;
        double b = isBrakeOn() ? BRAKE_ON : BRAKE_OFF;
        if (gate != null && g != lastGate)               { gate.setPosition(g);  lastGate = g; }
        if (brake != null && b != lastBrake)             { brake.setPosition(b); lastBrake = b; }
        if (hood != null && hoodPosition != lastHood)    { hood.setPosition(hoodPosition); lastHood = hoodPosition; }
    }

    /** Applies the PIDF overrides from RobotConstants (any left null keeps the hub's value). */
    private static void applyPidf(DcMotorEx m) {
        if (KP == null && KI == null && KD == null && KF == null) return;
        PIDFCoefficients c = m.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        m.setVelocityPIDFCoefficients(
                KP != null ? KP : c.p,
                KI != null ? KI : c.i,
                KD != null ? KD : c.d,
                KF != null ? KF : c.f);
    }
}
