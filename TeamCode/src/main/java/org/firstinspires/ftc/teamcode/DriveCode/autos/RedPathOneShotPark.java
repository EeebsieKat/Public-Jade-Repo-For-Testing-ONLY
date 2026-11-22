package org.firstinspires.ftc.teamcode.DriveCode.autos;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Arrays;

@Disabled
@Config
@Autonomous(name = "Red Path 1-Shot Park")
public class RedPathOneShotPark extends LinearOpMode {
    private static final double SHOOTER_TARGET_VELOCITY = 1200.0;
    private static final double BLOCKER_CLOSED_POS = 0.2;
    private static final double BLOCKER_OPEN_POS = 0.8;

    @Override
    public void runOpMode() {
        // Mirrored starting pose for Red side (+X instead of -X, 180° heading)
        Pose2d initialPose = new Pose2d(60, 12, Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        // 1. Strafe and turn (mirrored angles and X coordinates)
        Action moveToShoot = drive.actionBuilder(initialPose)
                .strafeTo(new Vector2d(60, 27))
                .turn(Math.toRadians(25))
                .build();

        // 2. Total 3s wait: ramp shooter, open blocker, shoot, close blocker
        Action shootAction = new SequentialAction(Arrays.<Action>asList(
                packet -> {
                    shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();
                    return false;
                },
                new SleepAction(1.5), // Ramp up time
                packet -> {
                    shooterBlocker.setPosition(BLOCKER_OPEN_POS);
                    intakeTransfer.setPower(IntakeTransfer.SPEED);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();
                    return false;
                },
                new SleepAction(1.5), // Shooting duration
                packet -> {
                    intakeTransfer.setPower(0.0);
                    shooter.setVelocity(0.0);
                    shooterBlocker.setPosition(BLOCKER_CLOSED_POS);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();
                    return false;
                }
        ));

        // 3. Return turn and parking trajectory (mirrored)
        Pose2d poseAfterShoot = new Pose2d(60, 27, Math.toRadians(180 + 25));
        Action parkAction = drive.actionBuilder(poseAfterShoot)
                .turn(Math.toRadians(-27))
                .strafeTo(new Vector2d(60, 52))
                .strafeTo(new Vector2d(30, 52))
                .build();

        Action fullAuto = new SequentialAction(Arrays.<Action>asList(
                moveToShoot,
                shootAction,
                parkAction
        ));

        shooter.display_telemetry(telemetry);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Match starting state with blocker closed
        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        Actions.runBlocking(fullAuto);

        shooter.display_telemetry(telemetry);
        telemetry.update();
    }
}