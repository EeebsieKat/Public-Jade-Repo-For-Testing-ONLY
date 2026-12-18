package org.firstinspires.ftc.teamcode.LimelightTracking;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;

/**
 * On-demand relocalization from the Limelight field map (pipeline 9, BioBuzz_Tags).
 *
 * Unlike the old Action version, this is called from the teleop loop:
 * call tryRelocalize(wheels) repeatedly (e.g. while a button is held) until it
 * returns true or you hit a timeout, then call restoreAimPipeline() either way.
 *
 * IMPORTANT FIX vs. the old file: after switching to pipeline 9 the camera is
 * switched BACK to pipeline 0, otherwise LimelightTagReader (which only accepts
 * pipeline-0 frames) goes completely blind after a relocalize.
 *
 * Only trust this once the limelight field map / mounting config is verified
 * (see BioBuzzPoseEstimator: MAP_AND_MOUNT_VERIFIED). Verify units (inches)
 * and the yaw sign/zero direction against the dashboard field overlay first.
 */
public class LimelightRelocalizer {
    private final Limelight3A limelight;
    private static final int PIPELINE = 9;      // BioBuzz_Tags: field map / botpose
    private static final int AIM_PIPELINE = 0;  // LimelightTagReader pipeline
    private boolean switched = false;

    public LimelightRelocalizer(Limelight3A limelight) {
        this.limelight = limelight;
    }

    /** Repeated call from the teleop loop; returns true once a pose was applied. */
    public boolean tryRelocalize(Wheels wheels) {
        if (!switched) {
            limelight.pipelineSwitch(PIPELINE);
            switched = true;
        }
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return false;
        if (result.getPipelineIndex() != PIPELINE) return false; // stale pipeline-0 frame
        if (result.getBotposeTagCount() <= 0) return false;

        Pose3D bot = result.getBotpose();
        if (bot == null) return false;
        Position p = bot.getPosition().toUnit(DistanceUnit.INCH);
        double yaw = bot.getOrientation().getYaw(AngleUnit.RADIANS);
        if (!Double.isFinite(p.x) || !Double.isFinite(p.y) || !Double.isFinite(yaw)) {
            return false;
        }

        wheels.setPose(new Pose2d(p.x, p.y, yaw));
        restoreAimPipeline();
        return true;
    }

    /** Call on timeout / cancel so the tag reader is not left blind on pipeline 9. */
    public void restoreAimPipeline() {
        limelight.pipelineSwitch(AIM_PIPELINE);
        switched = false;
    }
}
