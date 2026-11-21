package org.firstinspires.ftc.teamcode.DriveCode.autos;

import com.acmerobotics.roadrunner.Action;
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

@Autonomous(name = "Red Path Weak Park")
public class RedPathWeakPark extends LinearOpMode {
    private static final double SHOOTER_TARGET_VELOCITY = 1260.0;

    @Override
    public void runOpMode() {
        // Start: (-60, -10) facing 0 deg (+X)
        Pose2d initialPose = new Pose2d(-60, -10, Math.toRadians(0));
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);

        // Facing 0 deg (+X), strafeLeft(13) moves toward +Y (-10 + 13 = 3), then turn -25 deg
        Action beforeWait = drive.actionBuilder(initialPose)
                .strafeTo(new Vector2d(-60, 3))
                .turn(Math.toRadians(-25))
                .build();

        // 8s total wait: 5s wait, start shooter ramp-up, then 3s shooting with intakeTransfer
        Action waitAndShoot = new SequentialAction(Arrays.<Action>asList(
                new SleepAction(5.0),
                packet -> {
                    shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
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

        // After turning -25 deg from 0 deg, heading is -25 deg:
        // forward(20) -> dx = 20 * cos(-25°), dy = 20 * sin(-25°)
        double headingAfterFirstTurn = Math.toRadians(-25);
        double xAfterForward20 = -60 + 20 * Math.cos(headingAfterFirstTurn);
        double yAfterForward20 = 3 + 20 * Math.sin(headingAfterFirstTurn);

        // Then turn -65 deg -> heading becomes -90 deg (-Y), and forward(48) moves -48 in Y
        double headingAfterSecondTurn = Math.toRadians(-90);
        double xFinal = xAfterForward20 + 48 * Math.cos(headingAfterSecondTurn);
        double yFinal = yAfterForward20 + 48 * Math.sin(headingAfterSecondTurn);

        Pose2d poseAfterWait = new Pose2d(-60, 3, headingAfterFirstTurn);
        Action afterShoot = drive.actionBuilder(poseAfterWait)
                .strafeTo(new Vector2d(xAfterForward20, yAfterForward20))
                .turn(Math.toRadians(-65))
                .strafeTo(new Vector2d(xFinal, yFinal))
                .build();

        Action fullAuto = new SequentialAction(Arrays.<Action>asList(
                beforeWait,
                waitAndShoot,
                afterShoot
        ));

        waitForStart();

        if (isStopRequested()) return;

        Actions.runBlocking(fullAuto);
    }
}