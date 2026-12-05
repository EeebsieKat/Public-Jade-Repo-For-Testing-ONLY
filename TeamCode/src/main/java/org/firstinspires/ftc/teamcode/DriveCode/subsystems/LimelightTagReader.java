package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

@Config
public class LimelightTagReader {
    public enum Alignment {
        NO_TARGET_OR_BAD, // red
        MARGINAL,         // yellow
        CLOSED,           // green
        LOCKED
    }

    public static int GREEN_MIN_TAGS = 4;
    public static int YELLOW_MIN_TAGS = 2;
    public static double GREEN_TX_DEG = 2.0;
    public static double YELLOW_TX_DEG = 6.0;

    private final Limelight3A limelight;

    public LimelightTagReader(HardwareMap hardware, String deviceName) {
        limelight = hardware.get(Limelight3A.class, deviceName);
        limelight.pipelineSwitch(0);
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

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) {
            return Collections.emptyList();
        }
        return tags;
    }

    public boolean hasTag() {
        return getVisibleTagCount() >= 1;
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
    // CLOSED and the *_TX_DEG constants are still unused here.
    public Alignment getAlignment() {
        int count = getVisibleTagCount();

        if (count >= GREEN_MIN_TAGS) {
            return Alignment.LOCKED;
        }
        if (count >= YELLOW_MIN_TAGS) {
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
}