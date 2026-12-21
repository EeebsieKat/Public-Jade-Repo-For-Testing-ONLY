package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

@Config
public class LimelightTagReader {

    // The camera must be set to pipeline 9 (BioBuzz_Tags) in the Limelight
    // web interface. We never switch pipelines from code; we only REJECT
    // frames that aren't from pipeline 9 (stale/wrong-pipeline cache).
    public static final int PIPELINE = 9;

    public enum Alignment {
        NO_TARGET_OR_BAD, // red
        MARGINAL,         // yellow
        CLOSED,           // green
        LOCKED
    }

    private final Limelight3A limelight;

    public LimelightTagReader(HardwareMap hardware, String deviceName) {
        limelight = hardware.get(Limelight3A.class, deviceName);
        // No pipelineSwitch() here. The camera stays on pipeline 9 forever.
    }

    public void start() {
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }

    /**
     * Returns the fiducial results from the latest valid frame,
     * or an empty list if there is no valid result.
     */
    private List<LLResultTypes.FiducialResult> getValidTags() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return Collections.emptyList();
        }

        // Reject stale cached frames (> 250ms old) or non-pipeline-9 frames
        if (result.getStaleness() > 250 || result.getPipelineIndex() != PIPELINE) {
            return Collections.emptyList();
        }

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) {
            return Collections.emptyList();
        }
        return tags;
    }

    public boolean hasTag() {
        return hasMinTags(1);
    }

    public boolean hasMinTags(int minTags) {
        return getVisibleTagCount() >= minTags;
    }

    public int getVisibleTagCount() {
        Set<Integer> ids = new HashSet<>();
        for (LLResultTypes.FiducialResult tag : getValidTags()) {
            ids.add(tag.getFiducialId());
        }
        return ids.size();
    }

    /** Returns the tx (degrees) of the tag closest to center, or null if none visible. */
    public Double getBestTx() {
        List<LLResultTypes.FiducialResult> tags = getValidTags();
        if (tags.isEmpty()) {
            return null;
        }

        double best = tags.get(0).getTargetXDegreesNoCrosshair();
        for (LLResultTypes.FiducialResult tag : tags) {
            double tx = tag.getTargetXDegreesNoCrosshair();
            if (Math.abs(tx) < Math.abs(best)) {
                best = tx;
            }
        }
        return best;
    }

    // NOTE: behavior unchanged from the original (count-based only).
    public Alignment getAlignment() {
        int count = getVisibleTagCount();

        if (count >= RobotConstants.LimelightTagReaderConstants.GREEN_MIN_TAGS) {
            return Alignment.LOCKED;
        }
        if (count >= RobotConstants.LimelightTagReaderConstants.YELLOW_MIN_TAGS) {
            return Alignment.MARGINAL;
        }
        return Alignment.NO_TARGET_OR_BAD;
    }

    public void addTelemetry(Telemetry telemetry) {
        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            telemetry.addData("AprilTags", "Waiting for a valid result");
            return;
        }

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();

        if (tags == null || tags.isEmpty()) {
            telemetry.addData("AprilTags", "None.");
            return;
        }

        StringBuilder output = new StringBuilder();

        for (LLResultTypes.FiducialResult tag : tags) {
            if (output.length() > 0) {
                output.append(" | ");
            }

            output.append(String.format(
                    Locale.US,
                    "ID %d: tx %.1f°, ty %.1f°",
                    tag.getFiducialId(),
                    tag.getTargetXDegreesNoCrosshair(),
                    tag.getTargetYDegreesNoCrosshair()
            ));
        }

        telemetry.addData("AprilTags", output.toString());
    }

    public void addFiducialDetailsTelemetry(Telemetry telemetry) {
        LLResult result = limelight.getLatestResult();

        if (result == null) {
            telemetry.addData("[LL Fiducials]", "LLResult is null");
            return;
        }
        if (!result.isValid()) {
            telemetry.addData("[LL Fiducials]", "LLResult invalid (pipe=%d, stale=%.1fms)",
                    result.getPipelineIndex(), (double) result.getStaleness());
            return;
        }

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            telemetry.addData("[LL Fiducials]", "0 fiducials detected");
            return;
        }

        telemetry.addData("[LL Fiducials] Count", tags.size());
        for (int i = 0; i < tags.size(); i++) {
            LLResultTypes.FiducialResult tag = tags.get(i);
            String poseInfo = "pose=null";
            if (tag.getTargetPoseCameraSpace() != null) {
                poseInfo = String.format(
                        Locale.US,
                        "camSpace=(x=%.2fm, y=%.2fm, z=%.2fm, yaw=%.1f°)",
                        tag.getTargetPoseCameraSpace().getPosition().x,
                        tag.getTargetPoseCameraSpace().getPosition().y,
                        tag.getTargetPoseCameraSpace().getPosition().z,
                        tag.getTargetPoseCameraSpace().getOrientation().getYaw()
                );
            }

            telemetry.addData(
                    String.format(Locale.US, "[LL Tag #%d | ID %d]", i, tag.getFiducialId()),
                    String.format(
                            Locale.US,
                            "fam=%s | tx=%.2f° ty=%.2f° | txNC=%.2f° tyNC=%.2f° | area=%.2f%% | %s",
                            tag.getFamily(),
                            tag.getTargetXDegrees(),
                            tag.getTargetYDegrees(),
                            tag.getTargetXDegreesNoCrosshair(),
                            tag.getTargetYDegreesNoCrosshair(),
                            tag.getTargetArea(),
                            poseInfo
                    )
            );
        }
    }
}