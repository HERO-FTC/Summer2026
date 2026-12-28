package org.firstinspires.ftc.teamcode.TeleOp.test;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/*
 * =====================================================================================
 *  LimelightTagTest  (v3 test)        Driver Station: "V3 Limelight Tag Test"
 *  Check the Limelight AprilTag pipelines before any aiming code uses them.
 *  Nothing on the robot moves: no motors, no servos. Only the camera runs.
 *
 *  Pipelines (set up on the Limelight):
 *    0  Red far (away from the audience)   expects tags 30-33
 *    1  Red audience                       expects tags 34-37
 *    2  Blue audience                      expects tags 38-41
 *    3  Blue far (away from the audience)  expects tags 42-45
 *
 *  GAMEPAD 1
 *    dpad up / down   next / previous pipeline (0 -> 1 -> 2 -> 3 -> 0)
 *    X / Y / B / A    jump to pipeline 0 / 1 / 2 / 3
 *
 *  SCREEN
 *    - Pipeline asked for, and the one the Limelight says it is running.
 *    - Each tag seen: id, which cell it belongs to, angle left/right (tx) and up/down
 *      (ty), area, and distance from the camera (inches).
 *      "WRONG CELL" = a tag that this pipeline should not report.
 *    - Bot pose (MegaTag1) if the Limelight has a field map; Limelight units (meters,
 *      field center = 0,0), not our field frame.
 *
 *  Config name: "limelight" (same as the team's code). If it's missing, the screen says so.
 * =====================================================================================
 */
@TeleOp(name = "V3 Limelight Tag Test", group = "v3 Test")
public class LimelightTagTest extends LinearOpMode {

    private static final String LIMELIGHT_NAME = "limelight";
    private static final int POLL_RATE_HZ = 100;

    private static final String[] PIPELINE_NAMES = {
            "Red far", "Red audience", "Blue audience", "Blue far"
    };
    private static final int[] FIRST_TAG = {30, 34, 38, 42};   // each cell: 4 tags in a row

    private Limelight3A limelight;
    private int pipeline = 0;

    @Override
    public void runOpMode() {
        limelight = hardwareMap.tryGet(Limelight3A.class, LIMELIGHT_NAME);
        if (limelight != null) {
            limelight.setPollRateHz(POLL_RATE_HZ);
            limelight.pipelineSwitch(pipeline);
            limelight.start();
        }

        Edge up = new Edge(), down = new Edge();
        Edge x = new Edge(), y = new Edge(), b = new Edge(), a = new Edge();

        while (!isStopRequested()) {
            // ---- Pipeline buttons (work in INIT too) ----
            int want = pipeline;
            if (up.pressed(gamepad1.dpad_up))     want = (pipeline + 1) % 4;
            if (down.pressed(gamepad1.dpad_down)) want = (pipeline + 3) % 4;
            if (x.pressed(gamepad1.x || gamepad1.square))   want = 0;
            if (y.pressed(gamepad1.y || gamepad1.triangle)) want = 1;
            if (b.pressed(gamepad1.b || gamepad1.circle))   want = 2;
            if (a.pressed(gamepad1.a || gamepad1.cross))    want = 3;
            if (want != pipeline) {
                pipeline = want;
                if (limelight != null) limelight.pipelineSwitch(pipeline);
            }

            // ---- Telemetry ----
            telemetry.addLine(isStarted() ? "V3 Limelight Tag Test (running)"
                                          : "V3 Limelight Tag Test (INIT - camera is live)");
            telemetry.addLine("dpad up/down = next/prev   X 0  Y 1  B 2  A 3");
            telemetry.addData("Asked for", "%d  %s  (tags %d-%d)",
                    pipeline, PIPELINE_NAMES[pipeline], FIRST_TAG[pipeline], FIRST_TAG[pipeline] + 3);

            if (limelight == null) {
                telemetry.addLine("Limelight MISSING: no device named \"" + LIMELIGHT_NAME + "\" in the config");
            } else {
                showStatus();
                showResult();
            }
            telemetry.update();
            idle();
        }

        if (limelight != null) limelight.stop();
    }

    // =================================================================================

    private void showStatus() {
        LLStatus status = limelight.getStatus();
        telemetry.addData("Connected", limelight.isConnected());
        if (status != null) {
            telemetry.addData("Limelight", "pipeline %d (%s)  fps %.0f  temp %.0f C",
                    status.getPipelineIndex(), status.getPipelineType(), status.getFps(), status.getTemp());
        }
    }

    private void showResult() {
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            telemetry.addLine("No result yet");
            return;
        }
        double latencyMs = result.getCaptureLatency() + result.getTargetingLatency();
        telemetry.addData("Result", "pipeline %d  age %d ms  latency %.0f ms",
                result.getPipelineIndex(), result.getStaleness(), latencyMs);
        if (result.getPipelineIndex() != pipeline) {
            telemetry.addLine("  (Limelight hasn't switched to the asked pipeline yet)");
        }
        if (!result.isValid()) {
            telemetry.addLine("Tags: none seen");
            return;
        }

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        int count = tags == null ? 0 : tags.size();
        telemetry.addData("Tags seen", count);
        if (tags != null) {
            for (LLResultTypes.FiducialResult tag : tags) {
                int id = tag.getFiducialId();
                telemetry.addLine(String.format("  id %d  %s%s", id, cellName(id),
                        inCell(id, pipeline) ? "" : "  WRONG CELL"));
                telemetry.addLine(String.format("     tx %+.1f deg  ty %+.1f deg  area %.2f%%  dist %s",
                        tag.getTargetXDegrees(), tag.getTargetYDegrees(), tag.getTargetArea(),
                        distanceText(tag.getTargetPoseCameraSpace())));
            }
        }

        Pose3D bot = result.getBotpose();
        if (bot != null && bot.getPosition() != null) {
            Position p = bot.getPosition();
            telemetry.addData("Bot pose (MT1, Limelight m)", "x %.2f  y %.2f  yaw %.1f deg",
                    p.x, p.y, bot.getOrientation().getYaw(AngleUnit.DEGREES));
        }
    }

    /** Straight-line distance from the camera to the tag, in inches ("--" if unknown). */
    private static String distanceText(Pose3D cameraSpace) {
        if (cameraSpace == null || cameraSpace.getPosition() == null) return "--";
        Position p = cameraSpace.getPosition();
        double x = DistanceUnit.INCH.fromUnit(p.unit, p.x);
        double y = DistanceUnit.INCH.fromUnit(p.unit, p.y);
        double z = DistanceUnit.INCH.fromUnit(p.unit, p.z);
        double d = Math.sqrt(x * x + y * y + z * z);
        return d > 0 ? String.format("%.0f in", d) : "--";
    }

    private static boolean inCell(int id, int pipelineIndex) {
        int first = FIRST_TAG[pipelineIndex];
        return id >= first && id <= first + 3;
    }

    private static String cellName(int id) {
        for (int i = 0; i < FIRST_TAG.length; i++) {
            if (inCell(id, i)) return "(" + PIPELINE_NAMES[i] + ")";
        }
        return "(not a hive tag)";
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
}
