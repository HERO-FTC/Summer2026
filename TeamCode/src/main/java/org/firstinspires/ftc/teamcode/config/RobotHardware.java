package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.RobotConstants.Names;

/*
 * =====================================================================================
 *  RobotHardware  (v3)
 *  Finds every motor and servo ONCE, by the names in RobotConstants.Names.
 *
 *  What it does:
 *   - Looks up each device. A device that isn't in the configuration does NOT crash
 *     the OpMode: its field stays null and its name goes on the "missing" list,
 *     which addTelemetry() shows on the Driver Station.
 *   - Turns on bulk reads for every hub, so all encoder/velocity readings of a loop
 *     come from ONE read per hub instead of one per call (faster loops).
 *
 *  What it does NOT do:
 *   - Set directions, modes, powers or positions. Each subsystem does that for its
 *     own devices in its init(), so every device has exactly one owner.
 *
 *  Usage (in an OpMode):
 *    RobotHardware hw = new RobotHardware(hardwareMap);   // in INIT
 *    hw.addTelemetry(telemetry);                           // shows missing devices
 *    // every loop, FIRST thing:
 *    hw.clearBulkCache();
 * =====================================================================================
 */
public class RobotHardware {

    // ---- Drive ----
    public final DcMotorEx frontLeft;
    public final DcMotorEx frontRight;
    public final DcMotorEx backLeft;
    public final DcMotorEx backRight;

    // ---- Intake (no encoders) ----
    public final DcMotorEx intake;
    public final DcMotorEx intake2;

    // ---- Shooter: two outtake motors on one shaft, gate, brake, hood ----
    public final DcMotorEx outtakeTop;      // config name "outtakeTop"
    public final DcMotorEx outtakeBottom;   // config name "outtakeBottom"
    public final Servo gate;
    public final Servo brake;
    public final Servo hood;

    // ---- Turret: two mirrored servos, tr (RIGHT) and tl (LEFT) ----
    public final Servo turretRight;   // config name "tr"
    public final Servo turretLeft;    // config name "tl"

    // ---- Flower bar ----
    public final Servo flowerBar;

    private final List<LynxModule> hubs;
    private final List<String> missing = new ArrayList<>();
    private final HardwareMap hardwareMap;

    public RobotHardware(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        frontLeft  = motor(Names.FRONT_LEFT);
        frontRight = motor(Names.FRONT_RIGHT);
        backLeft   = motor(Names.BACK_LEFT);
        backRight  = motor(Names.BACK_RIGHT);

        intake  = motor(Names.INTAKE);
        intake2 = motor(Names.INTAKE2);

        outtakeTop    = motor(Names.OUTTAKE_TOP);
        outtakeBottom = motor(Names.OUTTAKE_BOTTOM);
        gate     = servo(Names.GATE);
        brake    = servo(Names.BRAKE);
        hood     = servo(Names.HOOD);

        turretRight = servo(Names.TURRET_RIGHT);
        turretLeft  = servo(Names.TURRET_LEFT);

        flowerBar = servo(Names.FLOWER_BAR);

        // Bulk reads: MANUAL = one read per hub per loop, refreshed by clearBulkCache().
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    /**
     * Call ONCE at the start of every loop, before reading any encoder or velocity.
     * Without it, readings would stay frozen at their first values.
     */
    public void clearBulkCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    /** True if every device in RobotConstants.Names was found. */
    public boolean allPresent() {
        return missing.isEmpty();
    }

    /** Config names that were not found (empty list if none). */
    public List<String> getMissing() {
        return Collections.unmodifiableList(missing);
    }

    /** One telemetry line: "Hardware: all found" or the list of missing names. */
    public void addTelemetry(Telemetry telemetry) {
        if (missing.isEmpty()) {
            telemetry.addData("Hardware", "all found");
        } else {
            telemetry.addData("Hardware MISSING", String.join(", ", missing));
        }
    }

    // ---------------------------------------------------------------------------------

    /** Finds a motor by name, or records it as missing and returns null. */
    private DcMotorEx motor(String name) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) missing.add(name);
        return m;
    }

    /** Finds a servo by name, or records it as missing and returns null. */
    private Servo servo(String name) {
        Servo s = hardwareMap.tryGet(Servo.class, name);
        if (s == null) missing.add(name);
        return s;
    }
}
