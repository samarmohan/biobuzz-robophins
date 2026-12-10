package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.utils.TeleOpConstants.*;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.ArrayList;
import java.util.List;

/**
 * Limelight AprilTag targeting.
 *
 * Each hive has two groups of tags. update() picks the group (from our team's hive) with more tags
 * in view, and getCombinedTx() blends their tx weighted by tag area. Call update() once per loop.
 */
public class Limelight {

    private final Limelight3A limelight;

    private LLResult result;
    private LLStatus status;

    private boolean blueTeam = true;
    private int pipeline = BLUE_PIPELINE;
    private boolean pipelineSwitchAccepted = false;

    private final List<FiducialResult> rawTags = new ArrayList<>();        // every tag the camera sees
    private final List<FiducialResult> selectedTags = new ArrayList<>();   // the chosen group of our hive
    private String selectedGroup = "NONE";

    // Average tag area, refreshed twice a second so the number is readable on telemetry
    private final ElapsedTime areaTimer = new ElapsedTime();
    private double averageArea = 0;
    private int areaTagCount = 0;
    private boolean hasAreaSample = false;

    private final ElapsedTime statusTimer = new ElapsedTime();

    public Limelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
    }

    // ---------------------------------------------------------------------------------------
    // Start / stop / team
    // ---------------------------------------------------------------------------------------

    public void start() {
        limelight.start();
    }

    public void stop() {
        limelight.stop();

        rawTags.clear();
        selectedTags.clear();
        selectedGroup = "NONE";

        averageArea = 0;
        areaTagCount = 0;
        hasAreaSample = false;
    }

    /** Blue or red: switches the Limelight pipeline and which tag IDs we aim at. */
    public void setTeam(boolean blue) {
        blueTeam = blue;
        setPipeline(blue ? BLUE_PIPELINE : RED_PIPELINE);
    }

    public boolean isBlueTeam() {
        return blueTeam;
    }

    public void setPipeline(int pipeline) {
        this.pipeline = pipeline;
        pipelineSwitchAccepted = limelight.pipelineSwitch(pipeline);
    }

    // ---------------------------------------------------------------------------------------
    // Update (call every loop)
    // ---------------------------------------------------------------------------------------

    public void update() {
        result = limelight.getLatestResult();

        rawTags.clear();
        selectedTags.clear();
        selectedGroup = "NONE";

        if (result != null) {
            readRawTags();

            if (result.isValid()) {
                selectTeamTags();
            }
        }

        sampleArea();
    }

    private void readRawTags() {
        List<FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null) {
            return;
        }

        for (FiducialResult tag : fiducials) {
            if (tag != null) {
                rawTags.add(tag);
            }
        }
    }

    /** Picks the best group of our team's tags out of everything the camera sees. */
    private void selectTeamTags() {
        int first = blueTeam ? BLUE_HIVE_FIRST_TAG : RED_HIVE_FIRST_TAG;

        // No tag IDs known for this team: trust the pipeline and use every tag it returns
        if (first < 0) {
            selectedTags.addAll(rawTags);
            selectedGroup = selectedTags.isEmpty() ? "NONE" : "ALL TAGS";
            return;
        }

        List<FiducialResult> groupOne = new ArrayList<>();
        List<FiducialResult> groupTwo = new ArrayList<>();

        for (FiducialResult tag : rawTags) {
            int id = tag.getFiducialId();

            if (isInGroup(id, first)) {
                groupOne.add(tag);
            } else if (isInGroup(id, first + HIVE_GROUP_SIZE)) {
                groupTwo.add(tag);
            }
        }

        // The group with more tags in view wins. On a tie, the one with the higher average TY.
        boolean useGroupOne = groupOne.size() > groupTwo.size()
                || (groupOne.size() == groupTwo.size() && averageTy(groupOne) >= averageTy(groupTwo));

        List<FiducialResult> best = useGroupOne ? groupOne : groupTwo;
        int groupStart = useGroupOne ? first : first + HIVE_GROUP_SIZE;

        selectedTags.addAll(best);
        selectedGroup = best.isEmpty() ? "NONE" : groupStart + "-" + (groupStart + HIVE_GROUP_SIZE - 1);
    }

    private static boolean isInGroup(int id, int firstTag) {
        return id >= firstTag && id < firstTag + HIVE_GROUP_SIZE;
    }

    /** Refreshes the average area at most every AREA_SAMPLE_INTERVAL_S. */
    private void sampleArea() {
        if (hasAreaSample && areaTimer.seconds() < AREA_SAMPLE_INTERVAL_S) {
            return;
        }

        double total = 0;
        for (FiducialResult tag : selectedTags) {
            total += tag.getTargetArea() * AREA_PERCENT_SCALE;
        }

        areaTagCount = selectedTags.size();
        averageArea = areaTagCount > 0 ? total / areaTagCount : 0;
        hasAreaSample = true;
        areaTimer.reset();
    }

    // ---------------------------------------------------------------------------------------
    // Targeting
    // ---------------------------------------------------------------------------------------

    public boolean hasTarget() {
        return !selectedTags.isEmpty();
    }

    /** tx of the selected tags, weighted by each tag's area (bigger/closer tags count more). */
    public double getCombinedTx() {
        double weightedSum = 0;
        double totalWeight = 0;

        for (FiducialResult tag : selectedTags) {
            double weight = tag.getTargetArea();
            if (weight <= 0) {
                continue;
            }

            weightedSum += tag.getTargetXDegrees() * weight;
            totalWeight += weight;
        }

        return totalWeight == 0 ? 0 : weightedSum / totalWeight;
    }

    /** The pipeline's own tx/ty (not from the selected tags). 0 when the result isn't valid. */
    public double getPipelineTx() {
        return isResultValid() ? result.getTx() : 0.0;
    }

    public double getPipelineTy() {
        return isResultValid() ? result.getTy() : 0.0;
    }

    private boolean isResultValid() {
        return result != null && result.isValid();
    }

    // ---------------------------------------------------------------------------------------
    // Telemetry info
    // ---------------------------------------------------------------------------------------

    public int getRawTagCount() {
        return rawTags.size();
    }

    public String getRawTagIds() {
        return idsOf(rawTags);
    }

    public String getRawTagDetails() {
        return detailsOf(rawTags);
    }

    public int getSelectedTagCount() {
        return selectedTags.size();
    }

    public String getSelectedTagIds() {
        return idsOf(selectedTags);
    }

    public String getSelectedTagDetails() {
        return detailsOf(selectedTags);
    }

    /** Camera-space position of each selected tag. */
    public String getSelectedTagPoses() {
        StringBuilder text = new StringBuilder();

        for (FiducialResult tag : selectedTags) {
            if (text.length() > 0) {
                text.append(" | ");
            }

            text.append(tag.getFiducialId()).append(": ");

            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) {
                text.append("invalid pose");
            } else {
                text.append(String.format("X=%.3f Y=%.3f Z=%.3f",
                        pose.getPosition().x, pose.getPosition().y, pose.getPosition().z));
            }
        }

        return text.length() == 0 ? "NONE" : text.toString();
    }

    /** Which tag group is selected, like "38-41". */
    public String getSelectedGroup() {
        return selectedGroup;
    }

    /** Plain (unweighted) average tx of the selected tags. */
    public double getAverageTx() {
        double total = 0;
        for (FiducialResult tag : selectedTags) {
            total += tag.getTargetXDegrees();
        }
        return selectedTags.isEmpty() ? 0 : total / selectedTags.size();
    }

    public double getAverageTy() {
        return selectedTags.isEmpty() ? 0 : averageTy(selectedTags);
    }

    /** Average area of the selected tags (percent), as text for telemetry. */
    public String getAverageAreaText() {
        if (!hasAreaSample) {
            return "WAITING FOR SAMPLE";
        }
        if (areaTagCount == 0) {
            return "NO SELECTED TAGS";
        }
        return String.format("%.4f%%", averageArea);
    }

    public double getAreaSampleAgeMs() {
        return hasAreaSample ? areaTimer.milliseconds() : -1;
    }

    /** One-line summary of what the SDK sees: connection, pipeline, result, fps. */
    public String debug() {
        if (status == null || statusTimer.seconds() > 1.0) {
            status = limelight.getStatus(); // a device call, so only refresh about once a second
            statusTimer.reset();
        }

        String resultText = result == null ? "null" : (result.isValid() ? "valid" : "invalid");
        String staleness = result == null ? "-" : result.getStaleness() + "ms";
        String resultPipeline = result == null ? "-1" : String.valueOf(result.getPipelineIndex());
        String statusPipeline = status == null ? "?" : String.valueOf(status.getPipelineIndex());
        String fps = status == null ? "?" : String.format("%.0f", status.getFps());

        return "connected=" + limelight.isConnected()
                + " running=" + limelight.isRunning()
                + " result=" + resultText
                + " stale=" + staleness
                + " requestedPipe=" + pipeline
                + " statusPipe=" + statusPipeline
                + " resultPipe=" + resultPipeline
                + " switchAccepted=" + pipelineSwitchAccepted
                + " fps=" + fps;
    }

    // ---------------------------------------------------------------------------------------
    // Helpers
    // ---------------------------------------------------------------------------------------

    private static double averageTy(List<FiducialResult> tags) {
        if (tags.isEmpty()) {
            return Double.NEGATIVE_INFINITY;
        }

        double total = 0;
        for (FiducialResult tag : tags) {
            total += tag.getTargetYDegrees();
        }
        return total / tags.size();
    }

    private static String idsOf(List<FiducialResult> tags) {
        StringBuilder text = new StringBuilder();

        for (FiducialResult tag : tags) {
            if (text.length() > 0) {
                text.append(", ");
            }
            text.append(tag.getFiducialId());
        }

        return text.length() == 0 ? "NONE" : text.toString();
    }

    private static String detailsOf(List<FiducialResult> tags) {
        StringBuilder text = new StringBuilder();

        for (FiducialResult tag : tags) {
            if (text.length() > 0) {
                text.append(" | ");
            }
            text.append(String.format("%d: TX=%.2f TY=%.2f",
                    tag.getFiducialId(), tag.getTargetXDegrees(), tag.getTargetYDegrees()));
        }

        return text.length() == 0 ? "NONE" : text.toString();
    }
}