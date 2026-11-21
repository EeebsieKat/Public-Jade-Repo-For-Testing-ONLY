package org.firstinspires.ftc.teamcode.LimelightTracking;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.Set;
import java.util.TreeSet;

@Disabled
@Autonomous(name = "BioBuzz Limelight Test", group = "Tests")
public class BioBuzzPoseEstimator extends LinearOpMode {

    private static final String CAMERA_NAME = "limelight";

    // Pipeline 9 is the BioBuzz_Tags pipeline we configured.
    private static final int PIPELINE = 9;

    // The pair you are currently testing. Change these if needed.
    private static final int[] TEST_TAGS = {42, 43};

    /*
     * Keep FALSE for your current setup.
     * Set TRUE only after the map matches the tags' actual positions
     * and the camera's robot mounting settings have been measured.
     * Moving BIOBUZZ hives require their current pose to be accounted for.
     */
    private static final boolean MAP_AND_MOUNT_VERIFIED = false;

    private Limelight3A limelight;

    @Override
    public void runOpMode() throws InterruptedException {

        limelight = hardwareMap.get(
                Limelight3A.class, CAMERA_NAME);

        telemetry.setMsTransmissionInterval(100);

        limelight.setPollRateHz(50);
        limelight.pipelineSwitch(PIPELINE);

        try {
            limelight.start();

            // Show camera data immediately after pressing INIT.
            while (opModeInInit()) {
                showCameraData();
                sleep(50);
            }

            waitForStart();

            // Continue showing data after pressing START.
            while (opModeIsActive()) {
                showCameraData();
                sleep(50);
            }

        } finally {
            limelight.stop();
        }
    }

    private void showCameraData() {
        telemetry.clearAll();
        telemetry.addLine("BIOBUZZ LIMELIGHT TEST");
        telemetry.addLine("No driving commands");

        LLResult result = limelight.getLatestResult();

        if (result == null) {
            telemetry.addLine("Waiting for Limelight data...");
            telemetry.addLine("Check USB and robot configuration.");
            telemetry.update();
            return;
        }

        telemetry.addData("Pipeline", result.getPipelineIndex());

        if (result.getPipelineIndex() != PIPELINE) {
            telemetry.addData("Waiting for pipeline", PIPELINE);
            telemetry.update();
            return;
        }

        double ageMs = result.getStaleness()
                + result.getCaptureLatency()
                + result.getTargetingLatency()
                + result.getParseLatency();

        telemetry.addData("Approx. image age", "%.0f ms", ageMs);

        if (!finite(ageMs) || ageMs < 0 || ageMs > 300) {
            telemetry.addLine("Old camera data: pose unavailable");
            telemetry.update();
            return;
        }

        Set<Integer> visible = new TreeSet<>();
        Set<Integer> missing = new TreeSet<>();

        for (int id : TEST_TAGS) {
            missing.add(id);
        }

        if (result.isValid()
                && result.getFiducialResults() != null) {

            for (LLResultTypes.FiducialResult tag
                    : result.getFiducialResults()) {

                int id = tag.getFiducialId();
                visible.add(id);
                missing.remove(id);

                telemetry.addData(
                        "Tag " + id + " aim",
                        "horizontal %.1f°, vertical %.1f°",
                        tag.getTargetXDegrees(),
                        tag.getTargetYDegrees());

                /*
                 * Camera position RELATIVE TO THIS TAG.
                 * It does not require a correct field map.
                 * Its distance scale requires the correct tag size.
                 *
                 * Tag axes:
                 * X = right when looking at the tag
                 * Y = down
                 * Z = outward from the tag's face
                 */
                Pose3D relative = tag.getCameraPoseTargetSpace();

                if (relative != null) {
                    Position p = relative.getPosition()
                            .toUnit(DistanceUnit.INCH);

                    double range = Math.sqrt(
                            p.x * p.x + p.y * p.y + p.z * p.z);

                    if (finite(p.x, p.y, p.z) && range > 0.01) {
                        telemetry.addData(
                                "Camera relative to tag " + id,
                                "right %.1f, down %.1f, out %.1f in",
                                p.x, p.y, p.z);

                        telemetry.addData(
                                "Range to tag " + id,
                                "%.1f in", range);
                    }
                }
            }
        }

        telemetry.addData("Visible IDs", visible);
        telemetry.addData("Test IDs not seen", missing);

        if (visible.isEmpty()) {
            telemetry.addLine("No tags detected");
            telemetry.addLine("Position unavailable from vision.");
        } else {
            int mappedCount = result.getBotposeTagCount();
            telemetry.addData("Tags used by map", mappedCount);

            Pose3D mappedPose = result.getBotpose();

            if (mappedCount > 0 && mappedPose != null) {
                Position p = mappedPose.getPosition()
                        .toUnit(DistanceUnit.INCH);

                double yaw = mappedPose.getOrientation()
                        .getYaw(AngleUnit.DEGREES);

                if (finite(p.x, p.y, p.z, yaw)) {
                    telemetry.addLine(
                            MAP_AND_MOUNT_VERIFIED
                                    ? "ROBOT POSE IN VERIFIED MAP"
                                    : "RAW MAP OUTPUT — UNVERIFIED");

                    telemetry.addData(
                            "Map X / Y / Z",
                            "%.1f / %.1f / %.1f in",
                            p.x, p.y, p.z);

                    telemetry.addData("Map heading", "%.1f°", yaw);
                }
            } else {
                telemetry.addLine(
                        "No mapped pose: check Full 3D and field map.");
            }
        }

        if (!MAP_AND_MOUNT_VERIFIED) {
            telemetry.addLine(
                    "Field position requires a correct map and mount.");
        }

        telemetry.addLine(
                "Screen-test distances require measured tag size.");

        telemetry.update();
    }

    private static boolean finite(double... values) {
        for (double value : values) {
            if (Double.isNaN(value) || Double.isInfinite(value)) {
                return false;
            }
        }
        return true;
    }
}