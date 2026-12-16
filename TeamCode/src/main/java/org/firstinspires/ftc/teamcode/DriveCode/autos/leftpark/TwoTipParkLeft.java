package org.firstinspires.ftc.teamcode.DriveCode.autos.leftpark;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.ShooterPSV;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.Arrays;
import java.util.Locale;

@Config
@Autonomous(name = "Two Tip Park Left", group = "Left")
public class TwoTipParkLeft extends LinearOpMode {
    public static double SHOOTER_TARGET_RPM = RobotConstants.ShooterConstants.TARGET_VELOCITY;
    public static double BLOCKER_CLOSED_POS = 0.2;
    public static double BLOCKER_OPEN_POS = 0.8;

    public static int REQUIRED_TAGS = RobotConstants.AutoConstants.REQUIRED_TAGS;
    public static double TAG_WAIT_TIMEOUT_SEC = RobotConstants.AutoConstants.TAG_WAIT_TIMEOUT_SECONDS;
    public static double SPIN_UP_SEC = RobotConstants.AutoConstants.SPIN_UP_SECONDS;
    public static double SHOOT_SEC = RobotConstants.AutoConstants.SHOOT_SECONDS;

    private static final double START_X = -60.0;
    private static final double START_Y = 12.0;
    private static final double START_HEADING_DEG = 0.0;

    public static double MID_X = -52.0; // Curves inward away from the wall
    public static double MID_Y = 36.0;
    public static double FINAL_X = -60.0;
    public static double FINAL_Y = 54.0;

    public static double HIVE_CURVE_X = -12.0;
    public static double HIVE_CURVE_Y = 54.0;
    public static double SECOND_HIVE_X = 60.0;
    public static double SECOND_HIVE_Y = 12.0;
    private static final double SECOND_HIVE_HEADING_DEG = 180.0;

    // ------------------------------------------------------------------
    // Debug helper action
    // ------------------------------------------------------------------

    /** Logs a one-shot step label and elapsed auto runtime for easier log/telemetry tracing. */
    private static class DebugStepAction implements Action {
        private final String stepName;
        private final Telemetry telemetry;
        private final long autoStartNanos;

        DebugStepAction(String stepName, Telemetry telemetry, long autoStartNanos) {
            this.stepName = stepName;
            this.telemetry = telemetry;
            this.autoStartNanos = autoStartNanos;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            double autoSec = (System.nanoTime() - autoStartNanos) / 1e9;
            telemetry.addData("[DBG] CurrentStep", stepName);
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            telemetry.update();
            return false;
        }
    }

    // ------------------------------------------------------------------
    // Intake action
    // ------------------------------------------------------------------

    /** One-shot: starts the bottom-two intake (intake + bottom transfer) so we collect while driving.
     *  Top transfer stays off so nothing gets fed into the shooter. */
    private static class StartIntakeAction implements Action {
        private final IntakeTransfer intakeTransfer;
        private final Telemetry telemetry;

        StartIntakeAction(IntakeTransfer intakeTransfer, Telemetry telemetry) {
            this.intakeTransfer = intakeTransfer;
            this.telemetry = telemetry;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            intakeTransfer.setIntakeOnlyPower(RobotConstants.IntakeTransferConstants.SPEED);
            telemetry.addData("[DBG] CurrentStep", "INTAKE_STARTED_AFTER_FIRST_SPLINE");
            telemetry.update();
            return false;
        }
    }

    // ------------------------------------------------------------------
    // Shooter actions (per-loop control, ported from the working weak side)
    // ------------------------------------------------------------------

    /** Drives ShooterPSV at targetRPM for durationSec while updating P + FF control each loop. */
    private static class RunShooterForDurationAction implements Action {
        private final ShooterPSV shooter;
        private final double targetRPM;
        private final double durationSec;
        private final Telemetry telemetry;
        private final long autoStartNanos;
        private long startNanos = -1;

        RunShooterForDurationAction(ShooterPSV shooter, double targetRPM, double durationSec,
                                    Telemetry telemetry, long autoStartNanos) {
            this.shooter = shooter;
            this.targetRPM = targetRPM;
            this.durationSec = durationSec;
            this.telemetry = telemetry;
            this.autoStartNanos = autoStartNanos;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (startNanos < 0) {
                startNanos = System.nanoTime();
            }
            long now = System.nanoTime();
            double elapsed = (now - startNanos) / 1e9;
            double autoSec = (now - autoStartNanos) / 1e9;

            shooter.setMotorRPM(targetRPM);

            telemetry.addData("[DBG] CurrentStep", "SPIN_UP");
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            telemetry.addData("[DBG] TargetShooterRPM", "%.1f", targetRPM);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return elapsed < durationSec;
        }
    }

    /** Keeps the shooter at RPM while waiting for tags, or until timeout. */
    private static class WaitForTagAction implements Action {
        private final LimelightTagReader tagReader;
        private final ShooterPSV shooter;
        private final Telemetry telemetry;
        private final int requiredTags;
        private final double timeoutSeconds;
        private final long autoStartNanos;

        private long startNanos = -1;
        private int loopCount = 0;
        private String lastExitReason = "NOT_STARTED";

        WaitForTagAction(LimelightTagReader tagReader, ShooterPSV shooter,
                         Telemetry telemetry, int requiredTags, double timeoutSeconds,
                         long autoStartNanos) {
            this.tagReader = tagReader;
            this.shooter = shooter;
            this.telemetry = telemetry;
            this.requiredTags = Math.max(1, requiredTags);
            this.timeoutSeconds = timeoutSeconds;
            this.autoStartNanos = autoStartNanos;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            loopCount++;
            if (startNanos < 0) {
                startNanos = System.nanoTime();
            }

            long now = System.nanoTime();
            double elapsed = (now - startNanos) / 1e9;
            double autoElapsed = (now - autoStartNanos) / 1e9;

            shooter.setMotorRPM(SHOOTER_TARGET_RPM);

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

            telemetry.addData("[DBG] CurrentStep", "WAIT_FOR_TAG");
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoElapsed);
            telemetry.addData("[DBG] WaitLoops", loopCount);
            telemetry.addData("[DBG] VisibleTags", "%d/%d", visibleTags, requiredTags);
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

    /** Opens the blocker, starts intake/transfer, and keeps ShooterPSV running for durationSec. */
    private static class FeedForDurationAction implements Action {
        private final Servo blocker;
        private final IntakeTransfer intakeTransfer;
        private final ShooterPSV shooter;
        private final double targetRPM;
        private final double durationSec;
        private final Telemetry telemetry;
        private final long autoStartNanos;
        private long startNanos = -1;

        FeedForDurationAction(Servo blocker, IntakeTransfer intakeTransfer,
                              ShooterPSV shooter, double targetRPM, double durationSec,
                              Telemetry telemetry, long autoStartNanos) {
            this.blocker = blocker;
            this.intakeTransfer = intakeTransfer;
            this.shooter = shooter;
            this.targetRPM = targetRPM;
            this.durationSec = durationSec;
            this.telemetry = telemetry;
            this.autoStartNanos = autoStartNanos;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (startNanos < 0) {
                startNanos = System.nanoTime();
            }
            long now = System.nanoTime();
            double elapsed = (now - startNanos) / 1e9;
            double autoSec = (now - autoStartNanos) / 1e9;

            blocker.setPosition(BLOCKER_OPEN_POS);
            intakeTransfer.setPower(RobotConstants.IntakeTransferConstants.SPEED);
            shooter.setMotorRPM(targetRPM);

            telemetry.addData("[DBG] CurrentStep", "FEEDING");
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return elapsed < durationSec;
        }
    }

    /** Stops intake and shooter and closes the blocker. One-shot. */
    private static class StopShootingAction implements Action {
        private final Servo blocker;
        private final IntakeTransfer intakeTransfer;
        private final ShooterPSV shooter;
        private final Telemetry telemetry;
        private final long autoStartNanos;

        StopShootingAction(Servo blocker, IntakeTransfer intakeTransfer,
                           ShooterPSV shooter, Telemetry telemetry, long autoStartNanos) {
            this.blocker = blocker;
            this.intakeTransfer = intakeTransfer;
            this.shooter = shooter;
            this.telemetry = telemetry;
            this.autoStartNanos = autoStartNanos;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            double autoSec = (System.nanoTime() - autoStartNanos) / 1e9;
            intakeTransfer.setPower(0.0);
            shooter.stopMotors();
            blocker.setPosition(BLOCKER_CLOSED_POS);

            telemetry.addData("[DBG] CurrentStep", "STOP_SHOOTING");
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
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
        telemetry.setMsTransmissionInterval(50);

        Pose2d initialPose = new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING_DEG));

        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        ShooterPSV shooter = new ShooterPSV(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        LimelightTagReader tagReader = new LimelightTagReader(hardwareMap, "awesome_sauce_apriltags");
        tagReader.start();

        // 180 degree spin to garden
        Action preParkAction = drive.actionBuilder(initialPose)
                .splineTo(new Vector2d(MID_X, MID_Y + 21), Math.toRadians(188.0))
                .stopAndAdd(new StartIntakeAction(intakeTransfer, telemetry))
                .strafeTo(new Vector2d(FINAL_X, FINAL_Y + 9))
                .waitSeconds(2)
                .strafeTo(new Vector2d(FINAL_X, FINAL_Y))
                .build();

        // Strafe to second hive pos
        Pose2d afterPreParkPose = new Pose2d(FINAL_X, FINAL_Y, Math.toRadians(180.0));
        Action toSecondHiveAction = drive.actionBuilder(afterPreParkPose)
                .strafeTo(new Vector2d(HIVE_CURVE_X, HIVE_CURVE_Y))
                .strafeTo(new Vector2d(SECOND_HIVE_X, SECOND_HIVE_Y + 28))
                .turnTo(Math.toRadians(SECOND_HIVE_HEADING_DEG + 30))
                .build();

        Pose2d rightBeforeParkPose = new Pose2d(SECOND_HIVE_X, SECOND_HIVE_Y + 28, Math.toRadians(180 + 30));
        Action goToParkAction = drive.actionBuilder(rightBeforeParkPose)
                .turn(Math.toRadians(-30))
                //.strafeTo(new Vector2d(60 - 36, 60 - 12))
                .strafeTo(new Vector2d(60 - 36, 60 + 7))
                .build();

        telemetry.addData("[DBG] InitPose", String.format(Locale.US, "(%.1f, %.1f, %.1f deg)",
                START_X, START_Y, START_HEADING_DEG));
        telemetry.addData("[DBG] AfterPrePark", String.format(Locale.US, "(%.1f, %.1f, %.1f deg)",
                FINAL_X, FINAL_Y, START_HEADING_DEG));
        telemetry.addData("[DBG] SecondHive", String.format(Locale.US, "(%.1f, %.1f, %.1f deg)",
                SECOND_HIVE_X, SECOND_HIVE_Y, SECOND_HIVE_HEADING_DEG));
        telemetry.addData("[DBG] Status", "INIT_COMPLETE - Waiting for Start");
        tagReader.addTelemetry(telemetry);
        shooter.display_telemetry(telemetry);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            telemetry.addData("[DBG] Status", "STOP_REQUESTED_DURING_INIT");
            telemetry.update();
            tagReader.stop();
            return;
        }

        long autoStartNanos = System.nanoTime();

        // 1. First shot: preloads, fired immediately from the start pose.
        Action firstShot = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("1_SPIN_UP_FIRST_SHOT", telemetry, autoStartNanos),
                new RunShooterForDurationAction(shooter, SHOOTER_TARGET_RPM, SPIN_UP_SEC,
                        telemetry, autoStartNanos),
                new DebugStepAction("2_FEED_FIRST_SHOT", telemetry, autoStartNanos),
                new FeedForDurationAction(shooterBlocker, intakeTransfer, shooter,
                        SHOOTER_TARGET_RPM, SHOOT_SEC, telemetry, autoStartNanos),
                new StopShootingAction(shooterBlocker, intakeTransfer, shooter,
                        telemetry, autoStartNanos)
        ));

        // 2. Drive: pre-park curve (intake starts after the 180 spline), then across and down
        //    to the second hive. Intake keeps running the whole way.
        Action goToHive = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("3_DRIVE_TO_SECOND_HIVE", telemetry, autoStartNanos),
                preParkAction,
                toSecondHiveAction
        ));

        // 3. Second shot: spin up, wait for tags (motor stays at RPM the whole wait), feed, stop.
        Action secondShot = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("4_SPIN_UP_SECOND_SHOT", telemetry, autoStartNanos),
                new RunShooterForDurationAction(shooter, SHOOTER_TARGET_RPM, SPIN_UP_SEC,
                        telemetry, autoStartNanos),
                new WaitForTagAction(tagReader, shooter, telemetry,
                        REQUIRED_TAGS, TAG_WAIT_TIMEOUT_SEC, autoStartNanos),
                new DebugStepAction("5_FEED_SECOND_SHOT", telemetry, autoStartNanos),
                new FeedForDurationAction(shooterBlocker, intakeTransfer, shooter,
                        SHOOTER_TARGET_RPM, SHOOT_SEC, telemetry, autoStartNanos),
                new StopShootingAction(shooterBlocker, intakeTransfer, shooter,
                        telemetry, autoStartNanos)
        ));

        Action goPark = new SequentialAction(Arrays.<Action>asList(
                goToParkAction
        ));

        Action fullAuto = new SequentialAction(Arrays.<Action>asList(
                firstShot,
                goToHive,
                secondShot,
                goPark
        ));

        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);
        telemetry.addData("[DBG] Status", "AUTO_RUNNING");
        telemetry.update();

        Actions.runBlocking(fullAuto);

        intakeTransfer.setPower(0.0);
        shooter.stopMotors();

        double totalAutoSec = (System.nanoTime() - autoStartNanos) / 1e9;
        telemetry.addData("[DBG] CurrentStep", "6_DONE");
        telemetry.addData("[DBG] TotalAutoDurationSec", "%.2fs", totalAutoSec);
        shooter.display_telemetry(telemetry);
        tagReader.addTelemetry(telemetry);
        telemetry.update();

        tagReader.stop();
    }
}
