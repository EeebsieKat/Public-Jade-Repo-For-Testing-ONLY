package org.firstinspires.ftc.teamcode.LimelightTracking;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.MecanumDrive;

public class LimelightRelocalizer {
    private final Limelight3A limelight;
    private static final int PIPELINE = 9;

    public LimelightRelocalizer(Limelight3A limelight) {
        this.limelight = limelight;
    }

    public Action relocalize(MecanumDrive drive) {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                limelight.pipelineSwitch(PIPELINE);
                LLResult result = limelight.getLatestResult();

                if (result != null && result.isValid() && result.getBotposeTagCount() > 0) {
                    Pose3D mappedPose = result.getBotpose();

                    if (mappedPose != null) {
                        Position p = mappedPose.getPosition().toUnit(DistanceUnit.INCH);
                        double yawRadians = mappedPose.getOrientation().getYaw(AngleUnit.RADIANS);

                        if (Double.isFinite(p.x) && Double.isFinite(p.y) && Double.isFinite(yawRadians)) {
                            Pose2d newFieldPose = new Pose2d(p.x, p.y, yawRadians);
                            drive.localizer.setPose(newFieldPose);

                            packet.put("Limelight Relocalize", "SUCCESS! Dead wheels realigned.");
                            return false;
                        }
                    }
                }

                packet.put("Limelight Relocalize", "Searching for tags... using dead wheels baseline.");
                return false;
            }
        };
    }
}
