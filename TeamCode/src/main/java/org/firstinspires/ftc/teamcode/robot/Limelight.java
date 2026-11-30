
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.ArrayList;
import java.util.List;

public class Limelight {

    private final Limelight3A limelight;

    private LLResult result;
    private LLStatus status;

    private int pipeline = 1;
    private boolean started = false;
    private boolean pipelineSwitchAccepted = false;

    private static final int[] BLUE_HIVE_TAGS = {
            38, 39, 40, 41,
            42, 43, 44, 45
    };

    // Raw detections from the SDK.
    private final List<LLResultTypes.FiducialResult> rawDetectedTags =
            new ArrayList<>();

    // Selected Blue Hive group.
    private final List<LLResultTypes.FiducialResult> detectedTags =
            new ArrayList<>();

    // Timers.
    private final ElapsedTime sinceStatus = new ElapsedTime();

    // =========================================================
    // AREA TELEMETRY - 2 HZ
    // =========================================================

    private static final long AREA_SAMPLE_INTERVAL_NANOS =
            500_000_000L;

    private long lastAreaSampleNanos = 0;

    private double sampledAverageArea = 0.0;

    private int sampledAreaTagCount = 0;

    private boolean hasAreaSample = false;

    // =========================================================
    // CONSTRUCTOR
    // =========================================================

    public Limelight(HardwareMap hardwareMap) {

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );
    }

    // =========================================================
    // START / STOP
    // =========================================================

    public void start() {

        limelight.start();

        started = true;

        sinceStatus.reset();
    }

    public void stop() {

        limelight.stop();

        started = false;

        detectedTags.clear();
        rawDetectedTags.clear();

        sampledAverageArea = 0.0;
        sampledAreaTagCount = 0;
        hasAreaSample = false;

        lastAreaSampleNanos = 0;
    }

    public void setPipeline(int pipeline) {

        this.pipeline = pipeline;

        pipelineSwitchAccepted =
                limelight.pipelineSwitch(pipeline);
    }

    // =========================================================
    // AVERAGE TY
    // =========================================================

    private double getAverageTY(
            List<LLResultTypes.FiducialResult> tags) {

        if (tags.isEmpty()) {
            return Double.NEGATIVE_INFINITY;
        }

        double totalTY = 0.0;

        for (LLResultTypes.FiducialResult tag : tags) {
            totalTY += tag.getTargetYDegrees();
        }

        return totalTY / tags.size();
    }

    // =========================================================
    // MAIN UPDATE
    // =========================================================

    public void update() {

        result = limelight.getLatestResult();

        rawDetectedTags.clear();
        detectedTags.clear();

        if (result != null) {

            List<LLResultTypes.FiducialResult> fiducials =
                    result.getFiducialResults();

            // Save all raw detections.
            if (fiducials != null) {

                for (LLResultTypes.FiducialResult tag : fiducials) {

                    if (tag != null) {
                        rawDetectedTags.add(tag);
                    }
                }
            }

            // Normal targeting only uses valid results.
            if (result.isValid() && fiducials != null) {

                List<LLResultTypes.FiducialResult> groupOne =
                        new ArrayList<>();

                List<LLResultTypes.FiducialResult> groupTwo =
                        new ArrayList<>();

                // Separate the two Blue Hive groups.
                for (LLResultTypes.FiducialResult tag : fiducials) {

                    if (tag == null) {
                        continue;
                    }

                    int id = tag.getFiducialId();

                    if (id >= 38 && id <= 41) {

                        groupOne.add(tag);

                    } else if (id >= 42 && id <= 45) {

                        groupTwo.add(tag);
                    }
                }

                // Preserve original group-selection logic.
                if (groupOne.size() > groupTwo.size()) {

                    detectedTags.addAll(groupOne);

                } else if (groupTwo.size() > groupOne.size()) {

                    detectedTags.addAll(groupTwo);

                } else {

                    double groupOneTY = getAverageTY(groupOne);
                    double groupTwoTY = getAverageTY(groupTwo);

                    if (groupOneTY >= groupTwoTY) {

                        detectedTags.addAll(groupOne);

                    } else {

                        detectedTags.addAll(groupTwo);
                    }
                }
            }
        }

        // Update average area at most twice per second.
        sampleAverageArea();
    }

    // =========================================================
    // ORIGINAL AREA CALCULATION - SAMPLED AT 2 HZ
    // =========================================================

    private void sampleAverageArea() {

        long now = System.nanoTime();

        if (lastAreaSampleNanos != 0
                && now - lastAreaSampleNanos
                < AREA_SAMPLE_INTERVAL_NANOS) {

            return;
        }

        double totalArea = 0.0;
        int count = 0;

        if (result != null && result.isValid()) {

            for (LLResultTypes.FiducialResult tag : detectedTags) {

                // EXACT original area scaling.
                totalArea += tag.getTargetArea() * 100.0;

                count++;
            }
        }

        sampledAreaTagCount = count;

        sampledAverageArea =
                count > 0 ? totalArea / count : 0.0;

        hasAreaSample = true;

        lastAreaSampleNanos = now;
    }

    // =========================================================
    // AREA GETTERS
    // =========================================================

    public double getAverageArea() {
        return sampledAverageArea;
    }

    public int getSampledAreaTagCount() {
        return sampledAreaTagCount;
    }

    public double getAreaSampleAgeMs() {

        if (!hasAreaSample) {
            return -1;
        }

        return (System.nanoTime() - lastAreaSampleNanos) / 1e6;
    }

    // =========================================================
    // AREA TELEMETRY
    // Put this at the TOP of DriveTeleOp telemetry().
    // =========================================================

    public void addAreaTelemetry(Telemetry telemetry) {

        telemetry.addLine("========== BLUE HIVE AVERAGE AREA ==========");

        if (!hasAreaSample) {

            telemetry.addData(
                    "Average Area",
                    "WAITING FOR SAMPLE"
            );

            return;
        }

        if (sampledAreaTagCount == 0) {

            telemetry.addData(
                    "Average Area",
                    "NO SELECTED TAGS"
            );

        } else {

            telemetry.addData(
                    "Average Area",
                    "%.4f%%",
                    sampledAverageArea
            );
        }

        telemetry.addData(
                "Area Sample Age",
                "%.0f ms",
                getAreaSampleAgeMs()
        );

        telemetry.addData(
                "Area Sample Rate",
                "2 Hz"
        );
    }

    // =========================================================
    // TAG FILTERING
    // =========================================================

    public boolean isBlueHiveTag(int id) {

        for (int allowedID : BLUE_HIVE_TAGS) {

            if (id == allowedID) {
                return true;
            }
        }

        return false;
    }

    public boolean hasTarget() {
        return !detectedTags.isEmpty();
    }

    public int getDetectedTagCount() {
        return detectedTags.size();
    }

    public List<LLResultTypes.FiducialResult> getDetectedTags() {
        return new ArrayList<>(detectedTags);
    }

    public boolean hasTag(int id) {

        for (LLResultTypes.FiducialResult tag : detectedTags) {

            if (tag.getFiducialId() == id) {
                return true;
            }
        }

        return false;
    }

    public LLResultTypes.FiducialResult getTag(int id) {

        for (LLResultTypes.FiducialResult tag : detectedTags) {

            if (tag.getFiducialId() == id) {
                return tag;
            }
        }

        return null;
    }

    // =========================================================
    // RAW DETECTION DIAGNOSTICS
    // =========================================================

    public int getRawDetectedTagCount() {
        return rawDetectedTags.size();
    }

    public String getRawDetectedTagIDs() {

        StringBuilder ids = new StringBuilder();

        for (LLResultTypes.FiducialResult tag : rawDetectedTags) {

            if (ids.length() > 0) {
                ids.append(", ");
            }

            ids.append(tag.getFiducialId());
        }

        return ids.length() == 0 ? "NONE" : ids.toString();
    }

    public String getSelectedTagIDs() {

        StringBuilder ids = new StringBuilder();

        for (LLResultTypes.FiducialResult tag : detectedTags) {

            if (ids.length() > 0) {
                ids.append(", ");
            }

            ids.append(tag.getFiducialId());
        }

        return ids.length() == 0 ? "NONE" : ids.toString();
    }

    public String getRawTagDetails() {

        StringBuilder details = new StringBuilder();

        for (LLResultTypes.FiducialResult tag : rawDetectedTags) {

            if (details.length() > 0) {
                details.append(" | ");
            }

            details.append(tag.getFiducialId())
                    .append(": TX=")
                    .append(String.format(
                            "%.2f",
                            tag.getTargetXDegrees()
                    ))
                    .append(" TY=")
                    .append(String.format(
                            "%.2f",
                            tag.getTargetYDegrees()
                    ));
        }

        return details.length() == 0 ? "NONE" : details.toString();
    }

    // =========================================================
    // COMBINED BLUE HIVE TARGETING
    // IMPORTANT: Original LIVE area weighting is preserved.
    // =========================================================

    public double getCombinedBlueHiveTx() {

        double weightedTxSum = 0.0;
        double totalWeight = 0.0;

        for (LLResultTypes.FiducialResult tag : detectedTags) {

            // Original live area weighting.
            double weight = tag.getTargetArea();

            if (weight <= 0.0) {
                continue;
            }

            double tx = tag.getTargetXDegrees();

            weightedTxSum += tx * weight;
            totalWeight += weight;
        }

        if (totalWeight == 0.0) {
            return 0.0;
        }

        return weightedTxSum / totalWeight;
    }

    // =========================================================
    // PIPELINE / RESULT DIAGNOSTICS
    // =========================================================

    public boolean isResultValid() {
        return result != null && result.isValid();
    }

    public boolean isConnected() {
        return limelight.isConnected();
    }

    public boolean isRunning() {
        return limelight.isRunning();
    }

    public int getRequestedPipeline() {
        return pipeline;
    }

    public boolean wasPipelineSwitchAccepted() {
        return pipelineSwitchAccepted;
    }

    public int getResultPipelineIndex() {
        return result == null ? -1 : result.getPipelineIndex();
    }

    public long getResultStaleness() {
        return result == null ? -1 : result.getStaleness();
    }

    public double getPipelineTx() {
        return isResultValid() ? result.getTx() : 0.0;
    }

    public double getPipelineTy() {
        return isResultValid() ? result.getTy() : 0.0;
    }

    public double getPipelineTa() {
        return isResultValid() ? result.getTa() : 0.0;
    }

    // =========================================================
    // SELECTED TAG TELEMETRY
    // No individual area displayed here.
    // Average area is displayed at the top only.
    // =========================================================

    public void addTagTelemetry(Telemetry telemetry) {

        telemetry.addLine("===== SELECTED BLUE HIVE TAGS =====");

        telemetry.addData(
                "Selected Count",
                detectedTags.size()
        );

        if (detectedTags.isEmpty()) {

            telemetry.addLine("No selected Blue Hive tags");

            return;
        }

        for (LLResultTypes.FiducialResult tag : detectedTags) {

            telemetry.addData(
                    "Tag " + tag.getFiducialId(),
                    "TX=%.2f TY=%.2f",
                    tag.getTargetXDegrees(),
                    tag.getTargetYDegrees()
            );
        }
    }

    // =========================================================
    // POSE TELEMETRY
    // =========================================================

    public void addPoseTelemetry(Telemetry telemetry) {

        telemetry.addLine("===== BLUE HIVE TAG POSES =====");

        if (detectedTags.isEmpty()) {

            telemetry.addLine("No selected Blue Hive tags");

            return;
        }

        for (LLResultTypes.FiducialResult tag : detectedTags) {

            Pose3D pose = tag.getTargetPoseCameraSpace();

            telemetry.addData(
                    "Tag " + tag.getFiducialId() + " Pose",
                    pose == null ? "Invalid pose" : ""
            );

            if (pose == null) {
                continue;
            }

            telemetry.addData("  X", pose.getPosition().x);
            telemetry.addData("  Y", pose.getPosition().y);
            telemetry.addData("  Z", pose.getPosition().z);
        }
    }

    // =========================================================
    // REGRESSION TELEMETRY
    // =========================================================

    public void addRegressionTelemetry(Telemetry telemetry) {

        telemetry.addLine("===== REGRESSION DATA =====");

        int count = detectedTags.size();

        if (count == 0) {

            telemetry.addLine("No selected Blue Hive tags");

            return;
        }

        double totalTX = 0.0;
        double totalTY = 0.0;

        int groupStart = -1;

        for (LLResultTypes.FiducialResult tag : detectedTags) {

            int id = tag.getFiducialId();

            if (id >= 38 && id <= 41) {

                groupStart = 38;

            } else if (id >= 42 && id <= 45) {

                groupStart = 42;
            }

            totalTX += tag.getTargetXDegrees();
            totalTY += tag.getTargetYDegrees();
        }

        telemetry.addData(
                "Selected Group",
                groupStart == 38 ? "38-41" : "42-45"
        );

        telemetry.addData("Selected Tag Count", count);

        telemetry.addData(
                "Average TX",
                "%.3f degrees",
                totalTX / count
        );

        telemetry.addData(
                "Average TY",
                "%.3f degrees",
                totalTY / count
        );
    }

    // =========================================================
    // DEBUG
    // =========================================================

    public String debug() {

        if (sinceStatus.seconds() > 1.0 || status == null) {

            status = limelight.getStatus();

            sinceStatus.reset();
        }

        String res;

        if (result == null) {

            res = "null";

        } else if (result.isValid()) {

            res = "valid";

        } else {

            res = "invalid";
        }

        String stale =
                result == null ? "-" : result.getStaleness() + "ms";

        String statusPipeline =
                status == null
                        ? "?"
                        : String.valueOf(status.getPipelineIndex());

        String fps =
                status == null
                        ? "?"
                        : String.format("%.0f", status.getFps());

        return "connected=" + limelight.isConnected()
                + " running=" + limelight.isRunning()
                + " result=" + res
                + " stale=" + stale
                + " requestedPipe=" + pipeline
                + " statusPipe=" + statusPipeline
                + " resultPipe=" + getResultPipelineIndex()
                + " switchAccepted=" + pipelineSwitchAccepted
                + " fps=" + fps;
    }
}
