package org.firstinspires.ftc.teamcode.DriveCode;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.LimelightTracking.LimelightRelocalizer;
import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "BioBuzz Master Autonomous", group = "Production")
public class LimelightAutoTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        // 1. Setup drivetrain and hardware camera
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(-63, 12, 0));
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // 2. Setup your new relocalizer tool
        LimelightRelocalizer tagAligner = new LimelightRelocalizer(limelight);

        limelight.setPollRateHz(50);
        limelight.start();

        // 3. Build path segments using Road Runner's ActionBuilder
        Action pathToBackdrop = drive.actionBuilder(new Pose2d(-63, 12, 0))
                .splineTo(...)
                .build();

        Action pathAwayFromBackdrop = drive.actionBuilder(drive.localizer.getPose())
                .lineToX(...)
                .build();

        waitForStart();
        if (isStopRequested()) return;

        // 4. Run the code!
        Actions.runBlocking(
                new SequentialAction(
                        pathToBackdrop,               // 1. Drives using dead wheels
                        tagAligner.relocalize(drive), // 2. Snaps coordinate map cleanly to AprilTag data
                        pathAwayFromBackdrop          // 3. Continues driving from perfect absolute position
                )
        );

        limelight.stop();
    }
}
