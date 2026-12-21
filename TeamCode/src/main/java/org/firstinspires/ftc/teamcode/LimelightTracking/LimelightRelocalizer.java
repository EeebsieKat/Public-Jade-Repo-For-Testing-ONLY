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
 * The camera never switches pipelines - it lives on pipeline 9 permanently - so
 * botpose is available whenever tags are visible. Call tryRelocalize(wheels)
 * repeatedly (e.g. while a button is held) until it returns true or you hit
 * a timeout. No restore/cleanup call is needed anymore.
 *
 * Only trust this once the limelight field map / mounting config is verified
 * (see BioBuzzPoseEstimator: MAP_AND_MOUNT_VERIFIED). Verify units (inches)
 * and the yaw sign/zero direction against the dashboard field overlay first.
 */
public class LimelightRelocalizer {
    private static final int PIPELINE = 9; // BioBuzz_Tags: field map / botpose

    private final Limelight3A limelight;

    public LimelightRelocalizer(Limelight3A limelight) {
        this.limelight = limelight;
    }

    /** Repeated call from the teleop loop; returns true once a pose was applied. */
    public boolean tryRelocalize(Wheels wheels) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return false;
        if (result.getPipelineIndex() != PIPELINE) return false; // stale frame from another pipeline
        if (result.getBotposeTagCount() <= 0) return false;

        Pose3D bot = result.getBotpose();
        if (bot == null) return false;
        Position p = bot.getPosition().toUnit(DistanceUnit.INCH);
        double yaw = bot.getOrientation().getYaw(AngleUnit.RADIANS);
        if (!Double.isFinite(p.x) || !Double.isFinite(p.y) || !Double.isFinite(yaw)) {
            return false;
        }

        wheels.setPose(new Pose2d(p.x, p.y, yaw));
        return true;
    }
}