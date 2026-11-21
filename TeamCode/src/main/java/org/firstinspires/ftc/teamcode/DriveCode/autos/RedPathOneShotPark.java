package org.firstinspires.ftc.teamcode.DriveCode.autos;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Arrays;

@Autonomous(name = "Red Path 1-Shot Park")
public class RedPathOneShotPark extends LinearOpMode {
    private static final double SHOOTER_TARGET_VELOCITY = 1260.0;

    @Override
    public void runOpMode() {
        Pose2d initialPose = new Pose2d(60, -12, Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);

        Action beforeShoot = drive.actionBuilder(initialPose)
                .strafeTo(new Vector2d(60, -27))
                .stopAndAdd(packet -> {
                    shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
                    return false;
                })
                .turn(Math.toRadians(-25))
                .build();

        Action shootForThreeSeconds = new SequentialAction(Arrays.<Action>asList(
                packet -> {
                    intakeTransfer.setPower(IntakeTransfer.SPEED);
                    return false;
                },
                new SleepAction(3.0),
                packet -> {
                    intakeTransfer.setPower(0.0);
                    shooter.setVelocity(0.0);
                    return false;
                }
        ));

        Pose2d poseAfterTurn = new Pose2d(60, -27, Math.toRadians(180 - 25));
        Action afterShoot = drive.actionBuilder(poseAfterTurn)
                .turn(Math.toRadians(25))
                .strafeTo(new Vector2d(60, -52))
                .lineToX(-30)
                .build();

        Action fullAuto = new SequentialAction(Arrays.asList(
                beforeShoot,
                shootForThreeSeconds,
                afterShoot
        ));

        waitForStart();

        if (isStopRequested()) return;

        Actions.runBlocking(fullAuto);
    }
}