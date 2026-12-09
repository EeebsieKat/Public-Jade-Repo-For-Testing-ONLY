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
import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * "Two tip" auto: shoot from the strong side, restock balls at the close corner, then a
 * Limelight-gated decision tree for the second volley, with a weak-side fallback.
 *
 * The shooter motor is started early and never stopped during the auto run.
 */
@Config
@Autonomous(name = "Two Tip Strong Park Left")
public class TwoTipStrongParkLeft extends LinearOpMode {
    // --- Tuning and hardware constants ---
    public static double SHOOTER_TARGET_VELOCITY = RobotConstants.ShooterConstants.TARGET_VELOCITY;
    public static double BLOCKER_CLOSED_POS = 0.2;
    public static double BLOCKER_OPEN_POS = 0.8;

    // --- Volley 1 (blind shot; timings proven in StrongPathParkLeft) ---
    public static double FIRST_SPIN_UP_SEC = 4.0;
    public static double FIRST_SHOOT_SEC = 5.0;

    // --- Volleys 2/3 (minimum spin-up sleep before each Limelight check, then feed time) ---
    public static double SPIN_UP_SEC = 1.5;
    public static double SHOOT_SEC = 3.0;

    // --- Limelight checks (each keeps the shooter spinning while it waits) ---
    public static int STRONG_REQUIRED_TAGS = 3;
    public static int WEAK_REQUIRED_TAGS = 3;
    public static double STRONG_TAG_WAIT_SEC = 2.0;
    public static double WEAK_TAG_WAIT_SEC = 2.5;

    // --- Time spent sitting in the corner facing out with the intake running ---
    public static double INTAKE_SEC = 1.5;

    // --- Strong side path (mirrors StrongPathParkLeft; proven, keep as-is) ---
    private static final double START_X = -60.0;
    private static final double START_Y = 12.0;
    private static final double START_HEADING_DEG = 0.0;

    private static final double SHOOT_X = -60.0;
    private static final double SHOOT_Y = 27.0;
    private static final double SHOOT_TURN_DEG = -25.0;

    private static final double PARK_TURN_DEG = 10.0;
    private static final double FINAL_PARK_X = 26.0;
    private static final double FINAL_PARK_Y = 56.0;

    // --- Close corner intake spot (TUNE ME: set to wherever the balls actually are) ---
    public static double CORNER_X = -52.0;
    public static double CORNER_Y = 52.0;
    public static double CORNER_HEADING_DEG = 135.0;

    // --- Weak side shoot stance (defaults to the proven WeakPathParkLeft start pose) ---
    public static double WEAK_SHOOT_X = 62.0;
    public static double WEAK_SHOOT_Y = 10.0;
    public static double WEAK_SHOOT_HEADING_DEG = 180.0;

    // --- Weak branch park target (defaults to the same spot as the strong branch) ---
    public static double WEAK_PARK_X = 26.0;
    public static double WEAK_PARK_Y = 56.0;

    // ------------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------------

    /** Wraps a relative turn into (-180, 180] so new turns always take the short way around. */
    private static double normDeg(double deg) {
        double d = deg % 360.0;
        if (d > 180.0) {
            d -= 360.0;
        }
        if (d < -180.0) {
            d += 360.0;
        }
        return d;
    }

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
    // Conditional helper (branching for Road Runner actions)
    // ------------------------------------------------------------------

    private static class ConditionalAction implements Action {
        private final String label;
        private final BooleanSupplier condition;
        private final Action action;

        ConditionalAction(String label, BooleanSupplier condition, Action action) {
            this.label = label;
            this.condition = condition;
            this.action = action;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (!condition.getAsBoolean()) {
                packet.put("SkippedStep", label);
                return false;
            }
            packet.put("RunningStep", label);
            return action.run(packet);
        }
    }

    // ------------------------------------------------------------------
    // Named actions
    // ------------------------------------------------------------------

    /** Sets shooter target velocity. One-shot. */
    private static class SpinUpShooterAction implements Action {
        private final String stepName;
        private final Shooter shooter;
        private final double targetVelocity;
        private final Telemetry telemetry;
        private final long autoStartNanos;

        SpinUpShooterAction(String stepName, Shooter shooter, double targetVelocity,
                            Telemetry telemetry, long autoStartNanos) {
            this.stepName = stepName;
            this.shooter = shooter;
            this.targetVelocity = targetVelocity;
            this.telemetry = telemetry;
            this.autoStartNanos = autoStartNanos;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            double autoSec = (System.nanoTime() - autoStartNanos) / 1e9;
            shooter.setVelocity(targetVelocity);

            telemetry.addData("[DBG] CurrentStep", stepName);
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            telemetry.addData("[DBG] TargetShooterVel", "%.1f", targetVelocity);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return false;
        }
    }

    /** Opens the blocker and starts the intake/transfer to feed game pieces while keeping shooter running. */
    private static class StartFeedingAction implements Action {
        private final String stepName;
        private final Servo blocker;
        private final IntakeTransfer intakeTransfer;
        private final Shooter shooter;
        private final Telemetry telemetry;
        private final long autoStartNanos;

        StartFeedingAction(String stepName, Servo blocker, IntakeTransfer intakeTransfer,
                           Shooter shooter, Telemetry telemetry, long autoStartNanos) {
            this.stepName = stepName;
            this.blocker = blocker;
            this.intakeTransfer = intakeTransfer;
            this.shooter = shooter;
            this.telemetry = telemetry;
            this.autoStartNanos = autoStartNanos;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            double autoSec = (System.nanoTime() - autoStartNanos) / 1e9;
            shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
            blocker.setPosition(BLOCKER_OPEN_POS);
            intakeTransfer.setPower(RobotConstants.IntakeTransferConstants.SPEED);

            telemetry.addData("[DBG] CurrentStep", stepName);
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            telemetry.addData("[DBG] BlockerPosSet", "%.2f", BLOCKER_OPEN_POS);
            telemetry.addData("[DBG] IntakePowerSet", "%.2f", RobotConstants.IntakeTransferConstants.SPEED);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return false;
        }
    }

    /** Stops feeding (intake + blocker) while keeping the shooter motor running. */
    private static class StopFeedingAction implements Action {
        private final String stepName;
        private final Servo blocker;
        private final IntakeTransfer intakeTransfer;
        private final Shooter shooter;
        private final Telemetry telemetry;
        private final long autoStartNanos;

        StopFeedingAction(String stepName, Servo blocker, IntakeTransfer intakeTransfer,
                          Shooter shooter, Telemetry telemetry, long autoStartNanos) {
            this.stepName = stepName;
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
            blocker.setPosition(BLOCKER_CLOSED_POS);
            shooter.setVelocity(SHOOTER_TARGET_VELOCITY);

            telemetry.addData("[DBG] CurrentStep", stepName);
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            telemetry.addData("[DBG] BlockerPosSet", "%.2f", BLOCKER_CLOSED_POS);
            telemetry.addData("[DBG] ShooterState", "RUNNING_CONTINUOUS");
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return false;
        }
    }

    /**
     * Starts the intake/transfer to collect loose balls. The blocker stays closed so balls
     * stack up in the transfer for the next volley instead of passing through.
     */
    private static class StartIntakeAction implements Action {
        private final String stepName;
        private final IntakeTransfer intakeTransfer;
        private final Shooter shooter;
        private final Telemetry telemetry;
        private final long autoStartNanos;

        StartIntakeAction(String stepName, IntakeTransfer intakeTransfer, Shooter shooter,
                          Telemetry telemetry, long autoStartNanos) {
            this.stepName = stepName;
            this.intakeTransfer = intakeTransfer;
            this.shooter = shooter;
            this.telemetry = telemetry;
            this.autoStartNanos = autoStartNanos;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            double autoSec = (System.nanoTime() - autoStartNanos) / 1e9;
            shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
            intakeTransfer.setPower(RobotConstants.IntakeTransferConstants.SPEED);

            telemetry.addData("[DBG] CurrentStep", stepName);
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            telemetry.addData("[DBG] IntakePowerSet", "%.2f", RobotConstants.IntakeTransferConstants.SPEED);
            telemetry.addData("[DBG] Blocker", "HELD_CLOSED");
            telemetry.update();
            return false;
        }
    }

    /** Stops the intake/transfer and re-closes the blocker while keeping shooter running. */
    private static class StopIntakeAction implements Action {
        private final String stepName;
        private final Servo blocker;
        private final IntakeTransfer intakeTransfer;
        private final Shooter shooter;
        private final Telemetry telemetry;
        private final long autoStartNanos;

        StopIntakeAction(String stepName, Servo blocker, IntakeTransfer intakeTransfer,
                         Shooter shooter, Telemetry telemetry, long autoStartNanos) {
            this.stepName = stepName;
            this.blocker = blocker;
            this.intakeTransfer = intakeTransfer;
            this.shooter = shooter;
            this.telemetry = telemetry;
            this.autoStartNanos = autoStartNanos;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            double autoSec = (System.nanoTime() - autoStartNanos) / 1e9;
            shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
            intakeTransfer.setPower(0.0);
            blocker.setPosition(BLOCKER_CLOSED_POS);

            telemetry.addData("[DBG] CurrentStep", stepName);
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoSec);
            telemetry.addData("[DBG] BlockerPosSet", "%.2f", BLOCKER_CLOSED_POS);
            telemetry.update();
            return false;
        }
    }

    /**
     * Keeps the shooter spinning and waits until at least requiredTags are visible or the
     * timeout expires. Sets sawTags to true the moment the requirement is met.
     */
    private static class WaitForTagAction implements Action {
        private final LimelightTagReader tagReader;
        private final Shooter shooter;
        private final Telemetry telemetry;
        private final String stepName;
        private final int requiredTags;
        private final double timeoutSeconds;
        private final long autoStartNanos;

        private long startNanos = -1;
        private int loopCount = 0;
        private String lastExitReason = "NOT_STARTED";
        public boolean sawTags = false;

        WaitForTagAction(LimelightTagReader tagReader, Shooter shooter, Telemetry telemetry,
                         String stepName, int requiredTags, double timeoutSeconds,
                         long autoStartNanos) {
            this.tagReader = tagReader;
            this.shooter = shooter;
            this.telemetry = telemetry;
            this.stepName = stepName;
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

            shooter.setVelocity(SHOOTER_TARGET_VELOCITY);

            int visibleTags = tagReader.getVisibleTagCount();
            boolean tagsReady = visibleTags >= requiredTags;
            boolean timedOut = elapsed >= timeoutSeconds;
            boolean keepRunning = !tagsReady && !timedOut;

            if (tagsReady) {
                sawTags = true;
            }

            if (tagsReady && timedOut) {
                lastExitReason = "BOTH_TAGS_AND_TIMEOUT";
            } else if (tagsReady) {
                lastExitReason = "MIN_TAGS_SEEN_EARLY";
            } else if (timedOut) {
                lastExitReason = "TIMED_OUT";
            } else {
                lastExitReason = "WAITING";
            }

            telemetry.addData("[DBG] CurrentStep", stepName);
            telemetry.addData("[DBG] AutoElapsedSec", "%.2fs", autoElapsed);
            telemetry.addData("[DBG] WaitLoops", loopCount);
            telemetry.addData("[DBG] RequiredTags", requiredTags);
            telemetry.addData("[DBG] VisibleTags", visibleTags);
            telemetry.addData("[DBG] ConfiguredTimeoutSec", "%.2fs", timeoutSeconds);
            telemetry.addData("[DBG] TargetShooterVel", "%.1f", SHOOTER_TARGET_VELOCITY);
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

    // ------------------------------------------------------------------
    // OpMode
    // ------------------------------------------------------------------

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(50);

        // --- Initialization Phase ---
        Pose2d initialPose = new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING_DEG));

        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        LimelightTagReader tagReader = new LimelightTagReader(hardwareMap, "awesome_sauce_apriltags");
        tagReader.start();

        telemetry.addData("[DBG] InitPose", String.format(Locale.US, "(%.1f, %.1f, %.1f deg)",
                START_X, START_Y, START_HEADING_DEG));
        telemetry.addData("[DBG] ShootPose", String.format(Locale.US, "(%.1f, %.1f, %.1f deg)",
                SHOOT_X, SHOOT_Y, SHOOT_TURN_DEG));
        telemetry.addData("[DBG] CornerPose", String.format(Locale.US, "(%.1f, %.1f, %.1f deg)",
                CORNER_X, CORNER_Y, CORNER_HEADING_DEG));
        telemetry.addData("[DBG] WeakShootPose", String.format(Locale.US, "(%.1f, %.1f, %.1f deg)",
                WEAK_SHOOT_X, WEAK_SHOOT_Y, WEAK_SHOOT_HEADING_DEG));
        telemetry.addData("[DBG] StrongParkTarget", String.format(Locale.US, "(%.1f, %.1f)",
                FINAL_PARK_X, FINAL_PARK_Y));
        telemetry.addData("[DBG] WeakParkTarget", String.format(Locale.US, "(%.1f, %.1f)",
                WEAK_PARK_X, WEAK_PARK_Y));
        telemetry.addData("[DBG] Flow", "SHOOT1 -> COLLECT -> CHECK_STRONG -> [SHOOT2 | WEAK_CHECK(+SHOOT3)] -> PARK");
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

        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        // ------------------------------------------------------------------
        // Poses
        // ------------------------------------------------------------------
        Pose2d shootPose = new Pose2d(SHOOT_X, SHOOT_Y, Math.toRadians(SHOOT_TURN_DEG));
        Pose2d cornerPose = new Pose2d(CORNER_X, CORNER_Y, Math.toRadians(CORNER_HEADING_DEG));
        Pose2d weakShootPose = new Pose2d(WEAK_SHOOT_X, WEAK_SHOOT_Y, Math.toRadians(WEAK_SHOOT_HEADING_DEG));

        // ------------------------------------------------------------------
        // Trajectories
        // ------------------------------------------------------------------
        Action moveToShoot = drive.actionBuilder(initialPose)
                .strafeTo(new Vector2d(SHOOT_X, SHOOT_Y))
                .turn(Math.toRadians(SHOOT_TURN_DEG))
                .build();

        Action goToCorner = drive.actionBuilder(shootPose)
                .strafeTo(new Vector2d(CORNER_X, CORNER_Y))
                .turn(Math.toRadians(normDeg(CORNER_HEADING_DEG - SHOOT_TURN_DEG)))
                .build();

        Action returnToShoot = drive.actionBuilder(cornerPose)
                .strafeTo(new Vector2d(SHOOT_X, SHOOT_Y))
                .turn(Math.toRadians(normDeg(SHOOT_TURN_DEG - CORNER_HEADING_DEG)))
                .build();

        Action goToWeakShoot = drive.actionBuilder(shootPose)
                .strafeTo(new Vector2d(WEAK_SHOOT_X, WEAK_SHOOT_Y))
                .turn(Math.toRadians(normDeg(WEAK_SHOOT_HEADING_DEG - SHOOT_TURN_DEG)))
                .build();

        Action strongPark = drive.actionBuilder(shootPose)
                .turn(Math.toRadians(PARK_TURN_DEG))
                .strafeTo(new Vector2d(FINAL_PARK_X, FINAL_PARK_Y))
                .build();

        Action weakPark = drive.actionBuilder(weakShootPose)
                .strafeTo(new Vector2d(WEAK_PARK_X, WEAK_PARK_Y))
                .build();

        // ------------------------------------------------------------------
        // Phase 1: blind volley 1 from the strong side
        // ------------------------------------------------------------------
        Action volley1 = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("1_SHOOT1_SPINUP", telemetry, autoStartNanos),
                new SpinUpShooterAction("1_SHOOT1_SPINUP_MOTOR", shooter, SHOOTER_TARGET_VELOCITY,
                        telemetry, autoStartNanos),
                new DebugStepAction("1_SHOOT1_SPINUP_SLEEP(" + FIRST_SPIN_UP_SEC + "s)", telemetry, autoStartNanos),
                new SleepAction(FIRST_SPIN_UP_SEC),
                new DebugStepAction("1_SHOOT1_FEED(" + FIRST_SHOOT_SEC + "s)", telemetry, autoStartNanos),
                new StartFeedingAction("1_SHOOT1_START_FEEDING", shooterBlocker, intakeTransfer, shooter,
                        telemetry, autoStartNanos),
                new SleepAction(FIRST_SHOOT_SEC),
                new StopFeedingAction("1_SHOOT1_STOP_FEEDING", shooterBlocker, intakeTransfer, shooter,
                        telemetry, autoStartNanos)
        ));

        // ------------------------------------------------------------------
        // Phase 2: intake trip - dive to the close corner facing out, then come back
        // ------------------------------------------------------------------
        Action collectExcursion = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("2_COLLECT_INTAKE_ON", telemetry, autoStartNanos),
                new StartIntakeAction("2_COLLECT_START_INTAKE", intakeTransfer, shooter, telemetry, autoStartNanos),
                new DebugStepAction("2_COLLECT_DRIVE_TO_CORNER", telemetry, autoStartNanos),
                goToCorner,
                new DebugStepAction("2_COLLECT_DWELL(" + INTAKE_SEC + "s)", telemetry, autoStartNanos),
                new SleepAction(INTAKE_SEC),
                new DebugStepAction("2_COLLECT_RETURN_TO_SHOOT", telemetry, autoStartNanos),
                returnToShoot,
                new DebugStepAction("2_COLLECT_INTAKE_OFF", telemetry, autoStartNanos),
                new StopIntakeAction("2_COLLECT_STOP_INTAKE", shooterBlocker, intakeTransfer, shooter,
                        telemetry, autoStartNanos)
        ));

        // ------------------------------------------------------------------
        // Phase 3: strong-side Limelight check
        // ------------------------------------------------------------------
        WaitForTagAction strongTagCheck = new WaitForTagAction(tagReader, shooter, telemetry,
                "3_WAIT_TAGS_STRONG", STRONG_REQUIRED_TAGS, STRONG_TAG_WAIT_SEC, autoStartNanos);

        Action strongCheckPhase = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("3_STRONG_SPINUP", telemetry, autoStartNanos),
                new SpinUpShooterAction("3_STRONG_SPINUP_MOTOR", shooter, SHOOTER_TARGET_VELOCITY,
                        telemetry, autoStartNanos),
                new DebugStepAction("3_STRONG_SPINUP_SLEEP(" + SPIN_UP_SEC + "s)", telemetry, autoStartNanos),
                new SleepAction(SPIN_UP_SEC),
                strongTagCheck
        ));

        Action volley2 = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("4_STRONG_FEED(" + SHOOT_SEC + "s)", telemetry, autoStartNanos),
                new StartFeedingAction("4_STRONG_START_FEEDING", shooterBlocker, intakeTransfer, shooter,
                        telemetry, autoStartNanos),
                new SleepAction(SHOOT_SEC),
                new StopFeedingAction("4_STRONG_STOP_FEEDING", shooterBlocker, intakeTransfer, shooter,
                        telemetry, autoStartNanos)
        ));

        // ------------------------------------------------------------------
        // Phase 4 (fallback): strong check failed -> strafe to the weak side and check there
        // ------------------------------------------------------------------
        WaitForTagAction weakTagCheck = new WaitForTagAction(tagReader, shooter, telemetry,
                "5_WAIT_TAGS_WEAK", WEAK_REQUIRED_TAGS, WEAK_TAG_WAIT_SEC, autoStartNanos);

        Action volley3 = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("6_WEAK_FEED(" + SHOOT_SEC + "s)", telemetry, autoStartNanos),
                new StartFeedingAction("6_WEAK_START_FEEDING", shooterBlocker, intakeTransfer, shooter,
                        telemetry, autoStartNanos),
                new SleepAction(SHOOT_SEC),
                new StopFeedingAction("6_WEAK_STOP_FEEDING", shooterBlocker, intakeTransfer, shooter,
                        telemetry, autoStartNanos)
        ));

        Action weakExcursion = new SequentialAction(Arrays.<Action>asList(
                new DebugStepAction("5_WEAK_DRIVE", telemetry, autoStartNanos),
                goToWeakShoot,
                new DebugStepAction("5_WEAK_SPINUP", telemetry, autoStartNanos),
                new SpinUpShooterAction("5_WEAK_SPINUP_MOTOR", shooter, SHOOTER_TARGET_VELOCITY,
                        telemetry, autoStartNanos),
                new DebugStepAction("5_WEAK_SPINUP_SLEEP(" + SPIN_UP_SEC + "s)", telemetry, autoStartNanos),
                new SleepAction(SPIN_UP_SEC),
                weakTagCheck,
                new ConditionalAction("6_WEAK_SHOOT", () -> weakTagCheck.sawTags, volley3),
                // Stops feeding/blocker after the weak branch without stopping the shooter
                new StopFeedingAction("5_WEAK_ENSURE_FEED_STOPPED", shooterBlocker, intakeTransfer, shooter,
                        telemetry, autoStartNanos)
        ));

        // ------------------------------------------------------------------
        // Phase 5: park
        // ------------------------------------------------------------------
        Action parkPhase = new SequentialAction(Arrays.<Action>asList(
                new ConditionalAction("7_PARK_STRONG", () -> strongTagCheck.sawTags, strongPark),
                new ConditionalAction("7_PARK_WEAK", () -> !strongTagCheck.sawTags, weakPark)
        ));

        Action fullAuto = new SequentialAction(Arrays.<Action>asList(
                // Start shooter at the beginning so it never stops
                new SpinUpShooterAction("0_INIT_SHOOTER_START", shooter, SHOOTER_TARGET_VELOCITY,
                        telemetry, autoStartNanos),
                new DebugStepAction("0_DRIVE_TO_SHOOT", telemetry, autoStartNanos),
                moveToShoot,
                volley1,
                collectExcursion,
                strongCheckPhase,
                new ConditionalAction("4_STRONG_SHOOT2", () -> strongTagCheck.sawTags, volley2),
                new ConditionalAction("5_WEAK_EXCURSION", () -> !strongTagCheck.sawTags, weakExcursion),
                parkPhase
        ));

        telemetry.addData("[DBG] Status", "AUTO_RUNNING");
        telemetry.update();

        Actions.runBlocking(fullAuto);

        double totalAutoSec = (System.nanoTime() - autoStartNanos) / 1e9;
        telemetry.addData("[DBG] CurrentStep", "8_DONE");
        telemetry.addData("[DBG] TotalAutoDurationSec", "%.2fs", totalAutoSec);
        telemetry.addData("[DBG] StrongShot2Taken", strongTagCheck.sawTags);
        telemetry.addData("[DBG] WeakShot3Taken", weakTagCheck.sawTags);
        shooter.display_telemetry(telemetry);
        tagReader.addTelemetry(telemetry);
        telemetry.update();

        tagReader.stop();
    }
}