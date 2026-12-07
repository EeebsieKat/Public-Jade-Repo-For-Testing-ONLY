package org.firstinspires.ftc.teamcode.DriveCode.autos;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.Arrays;

@Config
@Autonomous(name = "Weak Path Park Left")
public class WeakPathParkLeft extends LinearOpMode {
    // --- Tuning and Hardware Constants ---
    public static double SHOOTER_TARGET_VELOCITY = 1200.0;
    public static double BLOCKER_CLOSED_POS = 0.2;
    public static double BLOCKER_OPEN_POS = 0.8;

    public static double TAG_WAIT_TIMEOUT_SEC = 3.0;
    public static double SPIN_UP_SEC = 1.5;
    public static double SHOOT_SEC = 5.0;

    // --- Path constants (degrees, inches) ---
    private static final double START_X = 62.0;
    private static final double START_Y = 10.0;
    private static final double START_HEADING_DEG = 180.0;

    private static final double FIRST_MOVE_DIST = 20.0;
    private static final double FIRST_TURN_DEG = -90.0;
    private static final double SECOND_MOVE_DIST = 50.0;
    private static final double PARK_TURN_DEG = 0.0;
    private static final double PARK_DX = -16.0;
    private static final double PARK_DY = 0.0;

    // ------------------------------------------------------------------
    // Named actions
    // ------------------------------------------------------------------

    /**
     * Spins up the shooter and waits until a tag is visible or the timeout expires.
     * Road Runner convention: run() returns true while still running, false when done.
     */
    private static class WaitForTagAction implements Action {
        private final LimelightTagReader tagReader;
        private final Shooter shooter;
        private final Telemetry telemetry;
        private final double timeoutSeconds;
        private long startNanos = -1;

        WaitForTagAction(LimelightTagReader tagReader, Shooter shooter,
                         Telemetry telemetry, double timeoutSeconds) {
            this.tagReader = tagReader;
            this.shooter = shooter;
            this.telemetry = telemetry;
            this.timeoutSeconds = timeoutSeconds;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (startNanos < 0) {
                startNanos = System.nanoTime();
            }
            double elapsed = (System.nanoTime() - startNanos) / 1e9;

            shooter.setVelocity(SHOOTER_TARGET_VELOCITY);

            boolean tagSeen = tagReader.hasTag();
            boolean timedOut = elapsed >= timeoutSeconds;

            tagReader.addTelemetry(telemetry);
            shooter.display_telemetry(telemetry);
            telemetry.addData("Tag wait", "%.1fs / %.1fs (seen: %b)",
                    elapsed, timeoutSeconds, tagSeen);
            telemetry.update();

            return !tagSeen && !timedOut;
        }
    }

    /** Opens the blocker and starts the intake/transfer to feed game pieces. One-shot. */
    private static class StartFeedingAction implements Action {
        private final Servo blocker;
        private final IntakeTransfer intakeTransfer;
        private final Shooter shooter;
        private final Telemetry telemetry;

        StartFeedingAction(Servo blocker, IntakeTransfer intakeTransfer,
                           Shooter shooter, Telemetry telemetry) {
            this.blocker = blocker;
            this.intakeTransfer = intakeTransfer;
            this.shooter = shooter;
            this.telemetry = telemetry;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            blocker.setPosition(BLOCKER_OPEN_POS);
            intakeTransfer.setPower(RobotConstants.IntakeTransferConstants.SPEED);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return false;
        }
    }

    /** Stops intake and shooter and closes the blocker. One-shot. */
    private static class StopShootingAction implements Action {
        private final Servo blocker;
        private final IntakeTransfer intakeTransfer;
        private final Shooter shooter;
        private final Telemetry telemetry;

        StopShootingAction(Servo blocker, IntakeTransfer intakeTransfer,
                           Shooter shooter, Telemetry telemetry) {
            this.blocker = blocker;
            this.intakeTransfer = intakeTransfer;
            this.shooter = shooter;
            this.telemetry = telemetry;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            intakeTransfer.setPower(0.0);
            shooter.setVelocity(0.0);
            blocker.setPosition(BLOCKER_CLOSED_POS);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return false;
        }
    }

    // ------------------------------------------------------------------
    // OpMode
    // ------------------------------------------------------------------

    @Override
    public void runOpMode() {
        // --- Initialization Phase ---
        Pose2d initialPose = new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING_DEG));

        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        LimelightTagReader tagReader = new LimelightTagReader(hardwareMap, "awesome_sauce_apriltags");
        tagReader.start();

        // --- Action Sequence 1: Wait for tag, then shoot ---
        Action waitAndShoot = new SequentialAction(Arrays.<Action>asList(
                new WaitForTagAction(tagReader, shooter, telemetry, TAG_WAIT_TIMEOUT_SEC),
                new SleepAction(SPIN_UP_SEC),
                new StartFeedingAction(shooterBlocker, intakeTransfer, shooter, telemetry),
                new SleepAction(SHOOT_SEC),
                new StopShootingAction(shooterBlocker, intakeTransfer, shooter, telemetry)
        ));

        // --- Trajectory math (single source of truth for headings) ---
        double startHeadingRad = Math.toRadians(START_HEADING_DEG);

        double xAfterFirstMove = START_X + FIRST_MOVE_DIST * Math.cos(startHeadingRad);
        double yAfterFirstMove = START_Y + FIRST_MOVE_DIST * Math.sin(startHeadingRad);

        // Heading after the turn is derived from the same constant the turn uses
        double headingAfterTurnRad = startHeadingRad + Math.toRadians(FIRST_TURN_DEG);

        double xFinal = xAfterFirstMove + SECOND_MOVE_DIST * Math.cos(headingAfterTurnRad);
        double yFinal = yAfterFirstMove + SECOND_MOVE_DIST * Math.sin(headingAfterTurnRad);

        // --- Action Sequence 2: Movement after shooting ---
        Action afterShoot = drive.actionBuilder(initialPose)
                .strafeTo(new Vector2d(xAfterFirstMove, yAfterFirstMove))
                .turn(Math.toRadians(FIRST_TURN_DEG))
                .strafeTo(new Vector2d(xFinal, yFinal))
                .build();

        // --- Action Sequence 3: Final parking ---
        // Starts from the real end pose of afterShoot (same heading the turn produced)
        Action lastStrafeToPark = drive.actionBuilder(new Pose2d(xFinal, yFinal, headingAfterTurnRad))
                .turn(Math.toRadians(PARK_TURN_DEG))
                .strafeTo(new Vector2d(xFinal + PARK_DX, yFinal + PARK_DY))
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

        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        Actions.runBlocking(fullAuto);

        shooter.display_telemetry(telemetry);
        telemetry.update();

        tagReader.stop();
    }
}