package org.firstinspires.ftc.teamcode.DriveCode.autos;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.MecanumDrive;

@Disabled
@Autonomous(name = "BlueShootSide")
public class BlueSideShoot extends LinearOpMode {
    private static final double SHOOTER_VEL = 1260;
    private static final double SPIN_UP_SECONDS = 2.0;
    private static final double FEED_SECONDS = 0.5;
    private static final double CYCLE_SECONDS = 2.0;
    private static final int BALL_COUNT = 4;

    @Override
    public void runOpMode() {
        Pose2d start = new Pose2d(-60, 15, 0);
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intake = new IntakeTransfer(hardwareMap);

        TrajectoryActionBuilder builder = drive.actionBuilder(start)
                .afterTime(0.0, packet -> {
                    shooter.setVelocity(SHOOTER_VEL);
                    return false;
                });

        for (int ball = 0; ball < BALL_COUNT; ball++) {
            double feedStart = SPIN_UP_SECONDS + ball * CYCLE_SECONDS;

            builder = builder
                    .afterTime(feedStart, packet -> {
                        intake.setPower(IntakeTransfer.SPEED);
                        return false;
                    })
                    .afterTime(feedStart + FEED_SECONDS, packet -> {
                        intake.setPower(0.0);
                        return false;
                    });
        }

        double driveStart = SPIN_UP_SECONDS + BALL_COUNT * CYCLE_SECONDS;

        Action path = builder
                .afterTime(driveStart, packet -> {
                    shooter.setVelocity(0.0);
                    return false;
                })
                .waitSeconds(driveStart)
                .strafeTo(new Vector2d(-45, 50))
                .strafeTo(new Vector2d(40, 55))
                .build();

        waitForStart();
        if (isStopRequested()) return;

        Actions.runBlocking(path);
    }
}