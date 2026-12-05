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
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;
import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Arrays;

@Config
@Autonomous(name = "Blue Path Weak Park")
public class BluePathWeakPark extends LinearOpMode {
    // --- Tuning and Hardware Constants ---
    private static final double SHOOTER_TARGET_VELOCITY = 1200.0;
    private static final double BLOCKER_CLOSED_POS = 0.2;
    private static final double BLOCKER_OPEN_POS = 0.8;

    @Override
    public void runOpMode() {
        // --- Initialization Phase ---
        // Set starting robot pose: X = 60 inches, Y = 10 inches, Heading = 180 degrees
        Pose2d initialPose = new Pose2d(60, 10, Math.toRadians(180));

        // Instantiate hardware controllers and drive base
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        // Initialize and start the Limelight AprilTag vision reader
        LimelightTagReader tagReader = new LimelightTagReader(hardwareMap, "awesome_sauce_apriltags");
        tagReader.start();

        // --- Action Sequence 1: Wait and Shoot ---
        // This sequential action waits for vision confirmation before shooting game pieces.
        Action waitAndShoot = new SequentialAction(Arrays.<Action>asList(
                packet -> {
                    // Step A: Spin up shooter and update telemetry until at least 1 AprilTag is visible
                    shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
                    tagReader.addTelemetry(telemetry);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();

                    // Returns true (finishing this lambda step) once a tag is detected
                    return tagReader.getVisibleTagCount() >= 1;
                },
                new SleepAction(1.5), // Short pause to let shooter wheel reach steady velocity
                packet -> {
                    // Step B: Open the blocker and turn on the intake/transfer to feed game pieces
                    shooterBlocker.setPosition(BLOCKER_OPEN_POS);
                    intakeTransfer.setPower(IntakeTransfer.SPEED);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();
                    return false;
                },
                new SleepAction(5.0), // Duration for shooting game pieces (5 seconds)
                packet -> {
                    // Step C: Turn off intake, stop shooter, and close the blocker
                    intakeTransfer.setPower(0.0);
                    shooter.setVelocity(0.0);
                    shooterBlocker.setPosition(BLOCKER_CLOSED_POS);
                    shooter.display_telemetry(telemetry);
                    telemetry.update();
                    return false;
                }
        ));

        // --- Trajectory Math Calculations ---
        // Calculate intermediate and final coordinates using vector math for RoadRunner trajectories
        double xAfterFirstMove = 60.0 + 20.0 * Math.cos(Math.toRadians(180)); // 40.0
        double yAfterFirstMove = 10.0 + 20.0 * Math.sin(Math.toRadians(180)); // 10.0

        double headingAfterTurn = Math.toRadians(180 - 80);

        double xFinal = xAfterFirstMove + 40.0 * Math.cos(headingAfterTurn);
        double yFinal = yAfterFirstMove + 40.0 * Math.sin(headingAfterTurn);

        // --- Action Sequence 2: Movement After Shooting ---
        // Strafe to intermediate position, turn, and strafe to final position
        Action afterShoot = drive.actionBuilder(initialPose)
                .strafeTo(new Vector2d(xAfterFirstMove, yAfterFirstMove))
                .turn(Math.toRadians(-76))
                .strafeTo(new Vector2d(xFinal, yFinal))
                .build();

        // --- Action Sequence 3: Final Parking ---
        // Turn slightly and make a final adjustment strafe to park correctly
        Action lastStrafeToPark = drive.actionBuilder(new Pose2d(xFinal, yFinal, Math.toRadians(100)))
                .turn(Math.toRadians(-10))
                .strafeTo(new Vector2d(xFinal - 11, yFinal + 6))
                .build();

        // Combine all individual actions into one complete autonomous routine
        Action fullAuto = new SequentialAction(Arrays.<Action>asList(
                waitAndShoot,
                afterShoot,
                lastStrafeToPark
        ));

        // Display initial telemetry before match starts
        shooter.display_telemetry(telemetry);
        telemetry.update();

        // Wait for the START button to be pressed on the Driver Station
        waitForStart();

        if (isStopRequested()) {
            tagReader.stop();
            return;
        }

        // Ensure shooter blocker starts in the closed position when autonomous begins
        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        // Run the complete RoadRunner action sequence blocking the thread until finished
        Actions.runBlocking(fullAuto);

        // Final telemetry and cleanup after match routine completes
        shooter.display_telemetry(telemetry);
        telemetry.update();

        tagReader.stop();
    }
}