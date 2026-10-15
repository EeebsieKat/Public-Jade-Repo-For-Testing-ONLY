package org.firstinspires.ftc.teamcode.DriveCode;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DriveCode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.LimelightTracking.LimelightRelocalizer;

@Autonomous(name = "Limelight Auto Test", group = "Tests")
public class LimelightAutoTest extends LinearOpMode {

    private Limelight3A limelight;
    private Turret turret;
    private static final String CAMERA_NAME = "limelight";

    @Override
    public void runOpMode() throws InterruptedException {
        Pose2d startPose = new Pose2d(0, 0, Math.toRadians(0));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        ElapsedTime autoTimer = new ElapsedTime();

        limelight = hardwareMap.get(Limelight3A.class, CAMERA_NAME);
        limelight.setPollRateHz(50);
        limelight.pipelineSwitch(9);

        LimelightRelocalizer tagAligner = new LimelightRelocalizer(limelight);

        limelight.start();

        telemetry.addLine("Ready to test dead wheel + limelight sync.");
        telemetry.update();

        waitForStart();

        autoTimer.reset();
        turret.start();
        turret.setModeTrack();

        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        Action turretAction = packet -> {
            drive.updatePoseEstimate();
            turret.realign(null, drive);
            if (autoTimer.seconds() > 28.5) turret.freeze();
            turret.UpdateTurretPos();
            return true;
        };

        Action path1 = drive.actionBuilder(startPose)
                .lineToX(30.0)
                .build();

        Action path2 = drive.actionBuilder(drive.localizer.getPose())
                .strafeTo(new Vector2d(30.0, 15.0))
                .build();

        Actions.runBlocking(
                new SequentialAction(
                        turretAction,
                        path1,
                        new SleepAction(0.5),
                        tagAligner.relocalize(drive),
                        new SleepAction(0.5),
                        path2
                )
        );

        limelight.stop();
    }
}
