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

        for (LLResultTypes.FiducialResult tag : fiducials) {
            if (isBlueHiveTag(tag.getFiducialId())) {
                detectedTags.add(tag);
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
