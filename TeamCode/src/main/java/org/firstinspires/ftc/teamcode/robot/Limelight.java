package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

public class Limelight {

    // Hardware
    private final Limelight3A limelight;

    // Camera resolution (Limelight 3A default is 640x480; update if set to 1280x960 in Web UI)
    private static final double IMAGE_WIDTH = 640.0;
    private static final double IMAGE_HEIGHT = 480.0;
    private static final double TOTAL_PIXELS = IMAGE_WIDTH * IMAGE_HEIGHT;

    // Latest results
    private LLResult result;
    private LLStatus status;

    // Pipeline
    private int pipeline = 0;
    private boolean started = false;

    // Blue hive AprilTag IDs
    private static final int[] BLUE_HIVE_TAGS = {
            38, 39, 40, 41,
            42, 43, 44, 45
    };

    // Tags detected during the latest update
    private final List<LLResultTypes.FiducialResult> detectedTags =
            new ArrayList<>();

    // Timers
    private final ElapsedTime sinceStart = new ElapsedTime();
    private final ElapsedTime sinceSwitch = new ElapsedTime();
    private final ElapsedTime sinceStatus = new ElapsedTime();

    public Limelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );
    }

    // -------------------------
    // Start / Stop
    // -------------------------

    public void start() {
        limelight.start();
        started = true;
        sinceStart.reset();
        sinceSwitch.reset();
        sinceStatus.reset();
    }

    public void stop() {
        limelight.stop();
        started = false;
        detectedTags.clear();
    }

    public void setPipeline(int pipeline) {
        this.pipeline = pipeline;
        limelight.pipelineSwitch(pipeline);
        sinceSwitch.reset();
    }

    // -------------------------
    // Update
    // -------------------------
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

    public void update() {
        if (started
                && sinceStart.seconds() < 3.0
                && sinceSwitch.seconds() > 0.5) {
            limelight.pipelineSwitch(pipeline);
            sinceSwitch.reset();
        }

        result = limelight.getLatestResult();
        detectedTags.clear();

        if (result == null || !result.isValid()) {
            return;
        }

        List<LLResultTypes.FiducialResult> fiducials =
                result.getFiducialResults();

        if (fiducials == null) {
            return;
        }

        List<LLResultTypes.FiducialResult> groupOne = new ArrayList<>();
        List<LLResultTypes.FiducialResult> groupTwo = new ArrayList<>();

        // Separate detected tags into the two sides
        for (LLResultTypes.FiducialResult tag : fiducials) {
            if (tag == null) continue;

            int id = tag.getFiducialId();

            if (id >= 38 && id <= 41) {
                groupOne.add(tag);
            } else if (id >= 42 && id <= 45) {
                groupTwo.add(tag);
            }
        }

        // Choose the group with more detected tags
        if (groupOne.size() > groupTwo.size()) {
            detectedTags.addAll(groupOne);

        } else if (groupTwo.size() > groupOne.size()) {
            detectedTags.addAll(groupTwo);

        } else {
            // Equal counts: choose the group with the higher average TY
            double groupOneTY = getAverageTY(groupOne);
            double groupTwoTY = getAverageTY(groupTwo);

            if (groupOneTY >= groupTwoTY) {
                detectedTags.addAll(groupOne);
            } else {
                detectedTags.addAll(groupTwo);
            }
        }
    }

    // -------------------------
    // Accurate Tag Area Calculation
    // -------------------------

    /**
     * Computes true tag area percentage (0.0 - 100.0) from its 4 corner pixels.
     */

    // -------------------------
    // Tag filtering
    // -------------------------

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

    // -------------------------
    // Combined Blue Hive Targeting
    // -------------------------

    public double getCombinedBlueHiveTx() {
        double weightedTxSum = 0.0;
        double totalWeight = 0.0;

        for (LLResultTypes.FiducialResult tag : detectedTags) {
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


    // -------------------------
    // Pipeline-level diagnostics
    // -------------------------

    public boolean isResultValid() {
        return result != null && result.isValid();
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

    // -------------------------
    // Telemetry
    // -------------------------

    public void addTagTelemetry(Telemetry telemetry) {
        telemetry.addLine("===== BLUE HIVE TAGS =====");
        telemetry.addData("Recognized Tags", detectedTags.size());

        if (detectedTags.isEmpty()) {
            telemetry.addLine("No blue-hive tags detected");
            return;
        }

        for (LLResultTypes.FiducialResult tag : detectedTags) {
            int id = tag.getFiducialId();
            double areaPercent = tag.getTargetArea() * 100.0;

            telemetry.addData(
                    "Tag " + id,
                    "TX=%.2f TY=%.2f Area=%.2f%%",
                    tag.getTargetXDegrees(),
                    tag.getTargetYDegrees(),
                    areaPercent
            );
        }
    }

    public void addPoseTelemetry(Telemetry telemetry) {
        telemetry.addLine("===== BLUE HIVE TAG POSES =====");

        if (detectedTags == null || detectedTags.isEmpty()) {
            telemetry.addLine("No blue hive tags detected");
            return;
        }

        for (LLResultTypes.FiducialResult tag : detectedTags) {
            Pose3D pose = tag.getTargetPoseCameraSpace();

            telemetry.addData("Tag " + tag.getFiducialId() + " Pose",
                    pose == null ? "Invalid pose" : "");

            if (pose == null) {
                continue;
            }

            telemetry.addData("  X", pose.getPosition().x);
            telemetry.addData("  Y", pose.getPosition().y);
            telemetry.addData("  Z", pose.getPosition().z);
        }
    }

    public void addRegressionTelemetry(Telemetry telemetry) {
        telemetry.addLine("===== REGRESSION DATA =====");

        int count = detectedTags.size();

        if (count == 0) {
            telemetry.addLine("No selected blue hive tags");
            return;
        }

        double totalTX = 0.0;
        double totalTY = 0.0;
        double totalArea = 0.0;

        int groupStart = -1;

        for (LLResultTypes.FiducialResult tag : detectedTags) {
            int id = tag.getFiducialId();

            // Identify the selected group
            if (id >= 38 && id <= 41) {
                groupStart = 38;
            } else if (id >= 42 && id <= 45) {
                groupStart = 42;
            }

            totalTX += tag.getTargetXDegrees();
            totalTY += tag.getTargetYDegrees();
            totalArea += tag.getTargetArea() * 100.0;
        }

        telemetry.addData(
                "Selected Group",
                groupStart == 38 ? "38-41" : "42-45"
        );

        telemetry.addData("Selected Tag Count", count);
        telemetry.addData("Average TX", "%.3f degrees", totalTX / count);
        telemetry.addData("Average TY", "%.3f degrees", totalTY / count);
        telemetry.addData("Average Area", "%.4f%%", totalArea / count);
    }
    // -------------------------
    // Debug
    // -------------------------

    public String debug() {
        if (sinceStatus.seconds() > 1.0) {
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

        String stale = result == null ? "-" : result.getStaleness() + "ms";
        String pipe = status == null ? "?" : String.valueOf(status.getPipelineIndex());
        String fps = status == null ? "?" : String.format("%.0f", status.getFps());

        return "connected=" + limelight.isConnected()
                + " running=" + limelight.isRunning()
                + " result=" + res
                + " stale=" + stale
                + " pipe=" + pipe
                + " (want " + pipeline + ")"
                + " fps=" + fps;
    }
}
