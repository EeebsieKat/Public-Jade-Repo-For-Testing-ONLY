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
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader; // Make sure this import matches your package structure
import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Arrays;

@Config
@Autonomous(name = "Blue Path Weak Park")
public class BluePathWeakPark extends LinearOpMode {
    private static final double SHOOTER_TARGET_VELOCITY = 1200.0;
    private static final double BLOCKER_CLOSED_POS = 0.2;
    private static final double BLOCKER_OPEN_POS = 0.8;

    @Override
    public void runOpMode() {
        // Start matches MeepMeep: (60, 10) facing 180 deg
        Pose2d initialPose = new Pose2d(60, 10, Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        // Initialize the Limelight Tag Reader (adjust "limelight" to match your hardware config name)
        LimelightTagReader tagReader = new LimelightTagReader(hardwareMap, "limelight");
        tagReader.start();

        // 1. Spin up shooter, wait until AprilTags are visible (with a safety timeout, e.g., max 10 seconds),
        //    then let it spin up/ramp for a brief moment before shooting.
        Action waitAndShoot = new SequentialAction(Arrays.<Action>asList(
                packet -> {
                    shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
                    tagReader.addTelemetry(telemetry);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();

                    // Return true when at least 1 tag is visible, or you can require more (e.g., tagReader.getVisibleTagCount() >= 1)
                    return tagReader.getVisibleTagCount() >= 1;
                },
                new SleepAction(1.5), // Short stabilization sleep after seeing the tag before opening the blocker
                packet -> {
                    shooterBlocker.setPosition(BLOCKER_OPEN_POS);
                    intakeTransfer.setPower(IntakeTransfer.SPEED);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();
                    return false;
                },
                new SleepAction(5.0), // 5s shooting duration
                packet -> {
                    intakeTransfer.setPower(0.0);
                    shooter.setVelocity(0.0);
                    shooterBlocker.setPosition(BLOCKER_CLOSED_POS);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();
                    return false;
                }
        ));

        // Math calculations for target coordinates using strafeTo based on heading changes
        double xAfterFirstMove = 60.0 + 20.0 * Math.cos(Math.toRadians(180)); // 40.0
        double yAfterFirstMove = 10.0 + 20.0 * Math.sin(Math.toRadians(180)); // 10.0

        double headingAfterTurn = Math.toRadians(180 - 80);

        double xFinal = xAfterFirstMove + 40.0 * Math.cos(headingAfterTurn);
        double yFinal = yAfterFirstMove + 40.0 * Math.sin(headingAfterTurn);

        Action afterShoot = drive.actionBuilder(initialPose)
                .strafeTo(new Vector2d(xAfterFirstMove, yAfterFirstMove))
                .turn(Math.toRadians(-76))
                .strafeTo(new Vector2d(xFinal, yFinal))
                .build();

        Action lastStrafeToPark = drive.actionBuilder(new Pose2d(xFinal, yFinal, Math.toRadians(100)))
                .turn(Math.toRadians(-10))
                .strafeTo(new Vector2d(xFinal - 11, yFinal + 6))
                .build();

        Action fullAuto = new SequentialAction(Arrays.<Action>asList(
                waitAndShoot,
                afterShoot,
                lastStrafeToPark
        ));

        shooter.display_telemetry(telemetry);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            tagReader.stop();
            return;
        }

        // Match starting state with blocker closed
        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        Actions.runBlocking(fullAuto);

        shooter.display_telemetry(telemetry);
        telemetry.update();

        tagReader.stop();
    }
}