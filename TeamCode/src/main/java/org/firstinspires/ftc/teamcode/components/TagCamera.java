package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.RobotConstants.Camera;

import java.util.List;
import java.util.Locale;

/*
 * =====================================================================================
 *  TagCamera  (v3, 2026-12-27)
 *  The Limelight on the turret, reading the hive AprilTags of ONE cell at a time.
 *
 *  - setPipeline(n) picks the cell (RobotConstants.Camera PIPELINE_*). It is only sent to
 *    the Limelight when it changes.
 *  - update() (once per loop) reads the newest result and keeps only the tags of the
 *    pipeline's own cell (e.g. 34-37 on pipeline 1). Results from another pipeline (while
 *    it is switching) or older than Camera.MAX_AGE_MS count as "no tags".
 *  - Gives: how many tags, their ids, the average tx / ty (degrees; tx + = tag to the
 *    RIGHT of the camera's center, Limelight convention), the result's age, and a detail
 *    text "id:tx:distance_in;..." for the shot log.
 *
 *  Logging only for now: nothing here moves the turret.
 *  If there is no device named RobotConstants.Names.LIMELIGHT, everything reports
 *  "no tags" and the telemetry says MISSING; the OpMode keeps working.
 * =====================================================================================
 */
public class TagCamera {

    private final Limelight3A limelight;
    private int pipeline = -1;

    // Latest reading (from update())
    private int count = 0;
    private double tx = Double.NaN, ty = Double.NaN;
    private String ids = "";
    private String detail = "";
    private long ageMs = -1;
    private int resultPipeline = -1;

    public TagCamera(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, RobotConstants.Names.LIMELIGHT);
    }

    /** Call once in INIT. The camera is not a mechanism, so it may run in INIT. */
    public void start(int firstPipeline) {
        if (limelight == null) return;
        limelight.setPollRateHz(Camera.POLL_RATE_HZ);
        setPipeline(firstPipeline);
        limelight.start();
    }

    /** Pipeline for this alliance and field half. */
    public static int pipelineFor(boolean blue, boolean farHalf) {
        if (blue) return farHalf ? Camera.PIPELINE_BLUE_FAR : Camera.PIPELINE_BLUE_AUDIENCE;
        return farHalf ? Camera.PIPELINE_RED_FAR : Camera.PIPELINE_RED_AUDIENCE;
    }

    public void setPipeline(int p) {
        if (p == pipeline) return;
        pipeline = p;
        if (limelight != null) limelight.pipelineSwitch(p);
    }

    /** Call once per loop: reads the newest result. */
    public void update() {
        count = 0;
        tx = ty = Double.NaN;
        ids = "";
        detail = "";
        ageMs = -1;
        resultPipeline = -1;
        if (limelight == null) return;

        LLResult result = limelight.getLatestResult();
        if (result == null) return;
        resultPipeline = result.getPipelineIndex();
        ageMs = result.getStaleness();
        if (!result.isValid() || resultPipeline != pipeline || ageMs > Camera.MAX_AGE_MS) return;

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return;
        double sumX = 0, sumY = 0;
        StringBuilder idText = new StringBuilder(), detailText = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            if (!inCell(id, pipeline)) continue;
            count++;
            sumX += tag.getTargetXDegrees();
            sumY += tag.getTargetYDegrees();
            if (idText.length() > 0) { idText.append(' '); detailText.append(';'); }
            idText.append(id);
            detailText.append(String.format(Locale.US, "%d:%.2f:%.1f",
                    id, tag.getTargetXDegrees(), distanceIn(tag.getTargetPoseCameraSpace())));
        }
        if (count > 0) {
            tx = sumX / count;
            ty = sumY / count;
            ids = idText.toString();
            detail = detailText.toString();
        }
    }

    public void stop() {
        if (limelight != null) limelight.stop();
    }

    // ---- Readings --------------------------------------------------------------------

    public boolean isPresent()   { return limelight != null; }
    public boolean hasTags()     { return count > 0; }
    public int getPipeline()     { return pipeline; }
    public int getCount()        { return count; }
    public double getTx()        { return tx; }
    public double getTy()        { return ty; }
    public String getIds()       { return ids; }
    /** "id:tx:distance_in;..." for each tag of the cell (distance NaN if unknown). */
    public String getDetail()    { return detail; }
    public long getAgeMs()       { return ageMs; }

    public void addTelemetry(Telemetry telemetry) {
        if (limelight == null) {
            telemetry.addData("Tags", "Limelight MISSING (\"%s\" not in config)", RobotConstants.Names.LIMELIGHT);
            return;
        }
        String cell = cellName(pipeline);
        if (count > 0) {
            telemetry.addData("Tags", "pipe %d %s: %d seen (%s)  tx %+.1f  ty %+.1f  %d ms",
                    pipeline, cell, count, ids, tx, ty, ageMs);
        } else if (resultPipeline >= 0 && resultPipeline != pipeline) {
            telemetry.addData("Tags", "pipe %d %s: switching (camera on %d)", pipeline, cell, resultPipeline);
        } else {
            telemetry.addData("Tags", "pipe %d %s: none", pipeline, cell);
        }
    }

    // ---- Helpers ---------------------------------------------------------------------

    private static boolean inCell(int id, int p) {
        if (p < 0 || p >= Camera.FIRST_TAG.length) return false;
        int first = Camera.FIRST_TAG[p];
        return id >= first && id <= first + 3;
    }

    private static String cellName(int p) {
        switch (p) {
            case Camera.PIPELINE_RED_FAR:       return "red far";
            case Camera.PIPELINE_RED_AUDIENCE:  return "red audience";
            case Camera.PIPELINE_BLUE_AUDIENCE: return "blue audience";
            case Camera.PIPELINE_BLUE_FAR:      return "blue far";
            default:                            return "?";
        }
    }

    /** Straight-line distance camera -> tag in inches, NaN if unknown. */
    private static double distanceIn(Pose3D cameraSpace) {
        if (cameraSpace == null || cameraSpace.getPosition() == null) return Double.NaN;
        Position p = cameraSpace.getPosition();
        double x = DistanceUnit.INCH.fromUnit(p.unit, p.x);
        double y = DistanceUnit.INCH.fromUnit(p.unit, p.y);
        double z = DistanceUnit.INCH.fromUnit(p.unit, p.z);
        double d = Math.sqrt(x * x + y * y + z * z);
        return d > 0 ? d : Double.NaN;
    }
}
