package org.firstinspires.ftc.teamcode.DriveCode.autos;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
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
@Autonomous(name = "Two Tip Park Left")
public class TwoTipParkLeft extends LinearOpMode {
    public static double SHOOTER_TARGET_VELOCITY = RobotConstants.ShooterConstants.TARGET_VELOCITY;
    public static double BLOCKER_CLOSED_POS = 0.2;
    public static double BLOCKER_OPEN_POS = 0.8;

    public static int REQUIRED_TAGS = 3;
    public static double TAG_WAIT_TIMEOUT_SEC = 15.0;
    public static double SPIN_UP_SEC = 4.0;
    public static double SHOOT_SEC = 5.0;
    public static double PRE_PARK_HEADING_DEG = 180.0;

    public static double MID_X = -52.0; // Curves inward away from the wall
    public static double MID_Y = 36.0;
    public static double FINAL_X = -60.0;
    public static double FINAL_Y = 60.0;

    private static final double START_X = -60.0;
    private static final double START_Y = 12.0;
    private static final double START_HEADING_DEG = 0.0;

    public static double TO_SECOND_HIVE_POS_X = 60.0;
    public static double TO_SECOND_HIVE_POS_Y = 12.0;
    public static double SECOND_HIVE_HEADING_DEG = 180.0;
    public static double HIVE_CURVE_X = 12.0;
    public static double HIVE_CURVE_Y = 60.0;

    private static class StartShooterAction implements Action {
        private final Shooter shooter;
        private final Telemetry telemetry;

        StartShooterAction(Shooter shooter, Telemetry telemetry) {
            this.shooter = shooter;
            this.telemetry = telemetry;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return true;
        }
    }

    /**
     * Waits until at least requiredTags are visible or the timeout expires.
     * RoadRunner convention: run() returns true while still running, false when done.
     */
    private static class WaitForTagAction implements Action {
        private final LimelightTagReader tagReader;
        private final Shooter shooter;
        private final Telemetry telemetry;
        private final int requiredTags;
        private final double timeoutSeconds;

        private long startNanos = -1;
        private int loopCount = 0;
        private String lastExitReason = "NOT_STARTED";

        WaitForTagAction(LimelightTagReader tagReader, Shooter shooter,
                         Telemetry telemetry, int requiredTags, double timeoutSeconds) {
            this.tagReader = tagReader;
            this.shooter = shooter;
            this.telemetry = telemetry;
            this.requiredTags = Math.max(1, requiredTags);
            this.timeoutSeconds = timeoutSeconds;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            loopCount++;
            if (startNanos < 0) {
                startNanos = System.nanoTime();
            }

            double elapsed = (System.nanoTime() - startNanos) / 1e9;

            int visibleTags = tagReader.getVisibleTagCount();
            boolean tagsReady = visibleTags >= requiredTags;
            boolean timedOut = elapsed >= timeoutSeconds;
            boolean keepRunning = !tagsReady && !timedOut;

            if (tagsReady && timedOut) {
                lastExitReason = "BOTH_TAGS_AND_TIMEOUT";
            } else if (tagsReady) {
                lastExitReason = "MIN_TAGS_SEEN_EARLY";
            } else if (timedOut) {
                lastExitReason = "TIMED_OUT";
            } else {
                lastExitReason = "WAITING";
            }

            telemetry.addData("Tag wait", "%.2fs / %.2fs (tags: %d/%d, ready: %b)",
                    elapsed, timeoutSeconds, visibleTags, requiredTags, tagsReady);
            telemetry.addData("ExitReason", "%s (elapsed=%.2fs, loop=%d)",
                    lastExitReason, elapsed, loopCount);

            tagReader.addTelemetry(telemetry);
            tagReader.addFiducialDetailsTelemetry(telemetry);
            shooter.display_telemetry(telemetry);
            telemetry.update();

            return keepRunning;
        }
    }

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
            return true;
        }
    }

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
            return true;
        }
    }

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(50);

        Pose2d initialPose = new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
        Pose2d midPose = new Pose2d(
                MID_X,
                MID_Y,
                Math.toRadians(PRE_PARK_HEADING_DEG)
        );
        Pose2d postStrafePose = new Pose2d(
                FINAL_X,
                FINAL_Y,
                Math.toRadians(PRE_PARK_HEADING_DEG)
        );
        Pose2d secondHivePose = new Pose2d(
                TO_SECOND_HIVE_POS_X,
                TO_SECOND_HIVE_POS_Y,
                Math.toRadians(SECOND_HIVE_HEADING_DEG)
        );
        Pose2d hiveCurvePose = new Pose2d(
                HIVE_CURVE_X,
                HIVE_CURVE_Y,
                Math.toRadians(SECOND_HIVE_HEADING_DEG)
        );

        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        LimelightTagReader tagReader = new LimelightTagReader(hardwareMap, "awesome_sauce_apriltags");
        tagReader.start();

        Action shootAction = new SequentialAction(Arrays.<Action>asList(
                new StartShooterAction(shooter, telemetry),
                new SleepAction(SPIN_UP_SEC),
                new StartFeedingAction(shooterBlocker, intakeTransfer, shooter, telemetry),
                new SleepAction(SHOOT_SEC),
                new StopShootingAction(shooterBlocker, intakeTransfer, shooter, telemetry)
        ));

        Action preParkStrafeAction = drive.actionBuilder(initialPose)
                .splineToSplineHeading(midPose, Math.toRadians(90.0))
                .strafeTo(postStrafePose.position)
                .build();

        Action toSecondHiveAction = drive.actionBuilder(postStrafePose)
                .splineToSplineHeading(hiveCurvePose, Math.toRadians(0.0))
                .splineToSplineHeading(secondHivePose, Math.toRadians(-65.0))
                .build();

        Action waitForTags = new WaitForTagAction(
                tagReader, shooter, telemetry, REQUIRED_TAGS, TAG_WAIT_TIMEOUT_SEC
        );

        Action shootAfterTagsAction = new SequentialAction(Arrays.<Action>asList(
                new StartShooterAction(shooter, telemetry),
                new SleepAction(SPIN_UP_SEC),
                new StartFeedingAction(shooterBlocker, intakeTransfer, shooter, telemetry),
                new SleepAction(SHOOT_SEC),
                new StopShootingAction(shooterBlocker, intakeTransfer, shooter, telemetry)
        ));

        tagReader.addTelemetry(telemetry);
        shooter.display_telemetry(telemetry);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            tagReader.stop();
            return;
        }

        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        Actions.runBlocking(shootAction);

        Actions.runBlocking(preParkStrafeAction);

        Actions.runBlocking(toSecondHiveAction);

        Actions.runBlocking(waitForTags);

        if (!isStopRequested()) {
            Actions.runBlocking(shootAfterTagsAction);
        }

        shooter.display_telemetry(telemetry);
        tagReader.addTelemetry(telemetry);
        telemetry.update();

        tagReader.stop();
    }
}