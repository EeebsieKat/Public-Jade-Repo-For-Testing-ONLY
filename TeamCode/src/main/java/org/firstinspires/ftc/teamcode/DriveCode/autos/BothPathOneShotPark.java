package org.firstinspires.ftc.teamcode.DriveCode.autos;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Arrays;

@Config
@Autonomous(name = "Both Path 1-Shot Park")
public class BothPathOneShotPark extends LinearOpMode {
    private static final double SHOOTER_TARGET_VELOCITY = 1200.0;
    private static final double BLOCKER_CLOSED_POS = 0.2;
    private static final double BLOCKER_OPEN_POS = 0.8;

    @Override
    public void runOpMode() {
        Pose2d initialPose = new Pose2d(-60, 12, Math.toRadians(0));
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        // 1. Strafe left 15 to (-60, 27) and turn -25 deg to match MeepMeep path
        Action moveToShoot = drive.actionBuilder(initialPose)
                .strafeTo(new Vector2d(-60, 27))
                .turn(Math.toRadians(-25))
                .build();

        // 2. Total 3s wait (matching MeepMeep waitSeconds(3)): ramp shooter, open blocker, shoot, close blocker
        Action shootAction = new SequentialAction(Arrays.<Action>asList(
                packet -> {
                    shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();
                    return false;
                },
                new SleepAction(4.0), // Ramp up time
                packet -> {
                    shooterBlocker.setPosition(BLOCKER_OPEN_POS);
                    intakeTransfer.setPower(IntakeTransfer.SPEED);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();
                    return false;
                },
                new SleepAction(5.0), // Shooting duration
                packet -> {
                    intakeTransfer.setPower(0.0);
                    shooter.setVelocity(0.0);
                    shooterBlocker.setPosition(BLOCKER_CLOSED_POS);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();
                    return false;
                }
        ));

        // 3. Turn back +25 deg, strafe left 25 to (-60, 52), and move forward 90 to (30, 52) using strafeTo
        Pose2d poseAfterShoot = new Pose2d(-60, 27, Math.toRadians(-25));
        Action parkAction = drive.actionBuilder(poseAfterShoot)
                .turn(Math.toRadians(27))
                .strafeTo(new Vector2d(-60, 52))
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

        // Match TeleOp starting state with blocker closed
        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        Actions.runBlocking(fullAuto);

        shooter.display_telemetry(telemetry);
        telemetry.update();
    }
}