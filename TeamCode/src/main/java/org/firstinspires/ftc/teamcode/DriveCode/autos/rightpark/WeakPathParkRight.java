package org.firstinspires.ftc.teamcode.DriveCode.autos.rightpark;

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
@Autonomous(name = "Weak Path Park Right", group = "Right")
public class WeakPathParkRight extends LinearOpMode {
    // --- Tuning and Hardware Constants ---
    public static double SHOOTER_TARGET_RPM = RobotConstants.ShooterConstants.TARGET_VELOCITY;
    public static double BLOCKER_CLOSED_POS = 0.2;
    public static double BLOCKER_OPEN_POS = 0.8;

    public static int REQUIRED_TAGS = RobotConstants.AutoConstants.REQUIRED_TAGS;
    public static double TAG_WAIT_TIMEOUT_SEC = RobotConstants.AutoConstants.TAG_WAIT_TIMEOUT_SECONDS + 9.0;
    public static double SPIN_UP_SEC = RobotConstants.AutoConstants.SPIN_UP_SECONDS;
    public static double SHOOT_SEC = RobotConstants.AutoConstants.SHOOT_SECONDS;

    // --- Path constants (degrees, inches) ---
    private static final double START_X = 62.0;
    private static final double START_Y = 10.0;
    private static final double START_HEADING_DEG = 180.0;

    private static final double FIRST_MOVE_DIST = 20.0;
    private static final double FIRST_TURN_DEG = -90.0;
    private static final double SECOND_MOVE_DIST = 50.0;
    private static final double PARK_TURN_DEG = -0.1;
    private static final double PARK_DX = -16.0;
    private static final double PARK_DY = 0.0;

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
    // Named actions
    // ------------------------------------------------------------------

    /** Drives ShooterPSV at targetRPM for durationSec while updating P + FF control each loop. */
    private static class SpinUpShooterAction implements Action {
        private final ShooterPSV shooter;
        private final double targetRPM;
        private final double durationSec;
        private final Telemetry telemetry;
        private final long autoStartNanos;
        private long startNanos = -1;

        SpinUpShooterAction(ShooterPSV shooter, double targetRPM, double durationSec,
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

            telemetry.addData("[DBG] CurrentStep", "1_SPIN_UP_MOTOR");
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            telemetry.addData("[DBG] TargetShooterRPM", "%.1f", targetRPM);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return elapsed < durationSec;
        }
    }

    /**
     * Keeps the shooter spinning and waits until at least requiredTags are visible
     * or the timeout expires.
     * Road Runner convention: run() returns true while still running, false when done.
     */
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

            telemetry.addData("[DBG] CurrentStep", "2_WAIT_FOR_TAG");
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoElapsed);
            telemetry.addData("[DBG] WaitLoops", loopCount);
            telemetry.addData("[DBG] RequiredTags", requiredTags);
            telemetry.addData("[DBG] VisibleTags", visibleTags);
            telemetry.addData("[DBG] ConfiguredTimeoutSec", "%.2fs", timeoutSeconds);
            telemetry.addData("[DBG] TargetShooterRPM", "%.1f", SHOOTER_TARGET_RPM);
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

            telemetry.addData("[DBG] CurrentStep", "3_FEEDING");
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            telemetry.addData("[DBG] BlockerPosSet", "%.2f", BLOCKER_OPEN_POS);
            telemetry.addData("[DBG] IntakePowerSet", "%.2f", RobotConstants.IntakeTransferConstants.SPEED);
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

            telemetry.addData("[DBG] CurrentStep", "4_STOP_SHOOTING");
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            telemetry.addData("[DBG] BlockerPosSet", "%.2f", BLOCKER_CLOSED_POS);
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

        // --- Initialization Phase ---
        Pose2d initialPose = new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING_DEG));

        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        ShooterPSV shooter = new ShooterPSV(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        LimelightTagReader tagReader = new LimelightTagReader(hardwareMap, "awesome_sauce_apriltags");
        tagReader.start();

        // --- Trajectory math (single source of truth for headings) ---
        double startHeadingRad = Math.toRadians(START_HEADING_DEG);

        double xAfterFirstMove = START_X + FIRST_MOVE_DIST * Math.cos(startHeadingRad);
        double yAfterFirstMove = START_Y + FIRST_MOVE_DIST * Math.sin(startHeadingRad);

        // Heading after the turn is derived from the same constant the turn uses
        double headingAfterTurnRad = startHeadingRad + Math.toRadians(FIRST_TURN_DEG);

        double xFinal = xAfterFirstMove + SECOND_MOVE_DIST * Math.cos(headingAfterTurnRad);
        double yFinal = yAfterFirstMove + SECOND_MOVE_DIST * Math.sin(headingAfterTurnRad);

        telemetry.addData("[DBG] InitPose", String.format(Locale.US, "(%.1f, %.1f, %.1f deg)",
                START_X, START_Y, START_HEADING_DEG));
        telemetry.addData("[DBG] AfterMove1", String.format(Locale.US, "(%.1f, %.1f)",
                xAfterFirstMove, yAfterFirstMove));
        telemetry.addData("[DBG] FinalPose", String.format(Locale.US, "(%.1f, %.1f, %.1f deg)",
                xFinal, yFinal, Math.toDegrees(headingAfterTurnRad)));
        telemetry.addData("[DBG] ParkTarget", String.format(Locale.US, "(%.1f, %.1f)",
                xFinal + PARK_DX, yFinal + PARK_DY));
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

        // 1. Spin up shooter motor
        Action spinUpMotor = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("1_SPIN_UP_MOTOR(" + SPIN_UP_SEC + "s)", telemetry, autoStartNanos),
                new SpinUpShooterAction(shooter, SHOOTER_TARGET_RPM, SPIN_UP_SEC, telemetry, autoStartNanos)
        ));

        // 2. Wait for AprilTags (15s timeout)
        Action waitForTags = new WaitForTagAction(
                tagReader, shooter, telemetry, REQUIRED_TAGS, TAG_WAIT_TIMEOUT_SEC, autoStartNanos
        );

        // 3. Shoot for 3s
        Action shootBalls = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("3_SHOOT(" + SHOOT_SEC + "s)", telemetry, autoStartNanos),
                new FeedForDurationAction(
                        shooterBlocker, intakeTransfer, shooter, SHOOTER_TARGET_RPM, SHOOT_SEC, telemetry, autoStartNanos
                ),
                new StopShootingAction(shooterBlocker, intakeTransfer, shooter, telemetry, autoStartNanos)
        ));

        // 4. Go park
        Action goPark = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("5_PARK_DRIVE", telemetry, autoStartNanos),
                drive.actionBuilder(initialPose)
                        .strafeTo(new Vector2d(xAfterFirstMove, yAfterFirstMove))
                        .turn(Math.toRadians(FIRST_TURN_DEG))
                        .strafeTo(new Vector2d(xFinal + 6, yFinal))
                        .turn(Math.toRadians(PARK_TURN_DEG))
                        //.strafeTo(new Vector2d(xFinal + PARK_DX, yFinal + PARK_DY))
                        .build()
        ));

        Action fullAuto = new SequentialAction(Arrays.<Action>asList(
                spinUpMotor,
                waitForTags,
                shootBalls,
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