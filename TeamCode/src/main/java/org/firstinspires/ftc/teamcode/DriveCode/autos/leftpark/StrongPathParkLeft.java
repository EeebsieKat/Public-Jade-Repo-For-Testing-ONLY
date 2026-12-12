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

@Config
@Autonomous(name = "Strong Path Park Left", group = "Left")
public class StrongPathParkLeft extends LinearOpMode {
    public static double SHOOTER_TARGET_RPM = RobotConstants.ShooterConstants.TARGET_VELOCITY;
    public static double BLOCKER_CLOSED_POS = 0.2;
    public static double BLOCKER_OPEN_POS = 0.8;

    public static double SPIN_UP_SEC = RobotConstants.AutoConstants.SPIN_UP_SECONDS;
    public static double SHOOT_SEC = RobotConstants.AutoConstants.SHOOT_SECONDS;
    public static double PRE_PARK_STRAFE_LEFT_IN = 12.0;

    public static double TAG_LOST_WAIT_SEC = RobotConstants.AutoConstants.TAG_WAIT_TIMEOUT_SECONDS;
    public static int MIN_VISIBLE_TAGS = RobotConstants.AutoConstants.REQUIRED_TAGS;
    public static int TAG_LOST_DEBOUNCE_LOOPS = 3;

    private static final String LIMELIGHT_PIPELINE = "awesome_sauce_apriltags";

    private static final double START_X = -60.0;
    private static final double START_Y = 12.0;
    private static final double START_HEADING_DEG = 0.0;

    private static final double PARK_TURN_DEG = -5.0;
    private static final double FINAL_PARK_X = 26.0;
    private static final double FINAL_PARK_Y = 48.0;

    /** Runs ShooterPSV at targetRPM each loop while active; returns false when duration elapses. */
    private static class RunShooterForDurationAction implements Action {
        private final ShooterPSV shooter;
        private final double targetRPM;
        private final double durationSec;
        private final Telemetry telemetry;
        private long startNanos = -1;

        RunShooterForDurationAction(ShooterPSV shooter, double targetRPM,
                                    double durationSec, Telemetry telemetry) {
            this.shooter = shooter;
            this.targetRPM = targetRPM;
            this.durationSec = durationSec;
            this.telemetry = telemetry;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (startNanos < 0) {
                startNanos = System.nanoTime();
            }
            double elapsed = (System.nanoTime() - startNanos) / 1e9;
            shooter.setMotorRPM(targetRPM);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return elapsed < durationSec;
        }
    }

    /**
     * Opens the blocker, starts intake/transfer, and keeps ShooterPSV under active
     * closed-loop control for the entire feed duration (fixes RPM sag under load).
     */
    private static class FeedForDurationAction implements Action {
        private final Servo blocker;
        private final IntakeTransfer intakeTransfer;
        private final ShooterPSV shooter;
        private final double targetRPM;
        private final double durationSec;
        private final Telemetry telemetry;
        private long startNanos = -1;

        FeedForDurationAction(Servo blocker, IntakeTransfer intakeTransfer,
                              ShooterPSV shooter, double targetRPM,
                              double durationSec, Telemetry telemetry) {
            this.blocker = blocker;
            this.intakeTransfer = intakeTransfer;
            this.shooter = shooter;
            this.targetRPM = targetRPM;
            this.durationSec = durationSec;
            this.telemetry = telemetry;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (startNanos < 0) {
                startNanos = System.nanoTime();
            }
            double elapsed = (System.nanoTime() - startNanos) / 1e9;

            blocker.setPosition(BLOCKER_OPEN_POS);
            intakeTransfer.setPower(RobotConstants.IntakeTransferConstants.SPEED);
            shooter.setMotorRPM(targetRPM);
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

        StopShootingAction(Servo blocker, IntakeTransfer intakeTransfer,
                           ShooterPSV shooter, Telemetry telemetry) {
            this.blocker = blocker;
            this.intakeTransfer = intakeTransfer;
            this.shooter = shooter;
            this.telemetry = telemetry;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            intakeTransfer.setPower(0.0);
            shooter.stopMotors();
            blocker.setPosition(BLOCKER_CLOSED_POS);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return false;
        }
    }

    /**
     * One-shot: sets the intake/transfer to the given power. Intake motors are open-loop
     * (RUN_WITHOUT_ENCODER), so the power persists until changed - no per-loop updates needed.
     */
    private static class SetIntakePowerAction implements Action {
        private final IntakeTransfer intakeTransfer;
        private final double power;

        SetIntakePowerAction(IntakeTransfer intakeTransfer, double power) {
            this.intakeTransfer = intakeTransfer;
            this.power = power;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            intakeTransfer.setPower(power);
            return false;
        }
    }

    /**
     * Post-shoot wait for the strong side: continues while the AprilTags are visible
     * and gives up early once we can't see them. Ends at whichever comes first:
     * the tags staying invisible for TAG_LOST_DEBOUNCE_LOOPS consecutive loops, or
     * TAG_LOST_WAIT_SEC (6 s) elapsing with the tags still in view.
     * The debounce means a single dropped Limelight frame doesn't end the wait early.
     */
    private static class WaitForTagsLostAction implements Action {
        private final LimelightTagReader tagReader;
        private final Telemetry telemetry;
        private final double maxWaitSec;
        private final int minVisibleTags;
        private final int debounceLoops;

        private long startNanos = -1;
        private int loopCount = 0;
        private int consecutiveBlindLoops = 0;
        private boolean everSawTags = false;
        private String lastExitReason = "NOT_STARTED";

        WaitForTagsLostAction(LimelightTagReader tagReader, Telemetry telemetry,
                              double maxWaitSec, int minVisibleTags, int debounceLoops) {
            this.tagReader = tagReader;
            this.telemetry = telemetry;
            this.maxWaitSec = maxWaitSec;
            this.minVisibleTags = Math.max(1, minVisibleTags);
            this.debounceLoops = Math.max(1, debounceLoops);
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            loopCount++;
            if (startNanos < 0) {
                startNanos = System.nanoTime();
            }
            double elapsed = (System.nanoTime() - startNanos) / 1e9;

            int visibleTags = tagReader.getVisibleTagCount();
            boolean tagsVisible = visibleTags >= minVisibleTags;
            if (tagsVisible) {
                everSawTags = true;
                consecutiveBlindLoops = 0;
            } else {
                consecutiveBlindLoops++;
            }

            boolean timedOut = elapsed >= maxWaitSec;
            boolean tagsLost = consecutiveBlindLoops >= debounceLoops;
            boolean keepRunning = !timedOut && !tagsLost;

            if (timedOut && tagsLost) {
                lastExitReason = "MAX_WAIT_AND_TAGS_LOST";
            } else if (timedOut) {
                lastExitReason = "MAX_WAIT_ELAPSED_TAGS_STILL_VISIBLE";
            } else if (tagsLost) {
                lastExitReason = everSawTags ? "TAGS_LOST_EARLY" : "NEVER_SAW_TAGS";
            } else {
                lastExitReason = "WAITING";
            }

            telemetry.addData("[DBG] CurrentStep", "2_WAIT_FOR_TAGS_LOST");
            telemetry.addData("[DBG] WaitLoops", loopCount);
            telemetry.addData("[DBG] VisibleTags", visibleTags);
            telemetry.addData("[DBG] MinVisibleTags", minVisibleTags);
            telemetry.addData("[DBG] ConsecutiveBlindLoops", "%d / %d",
                    consecutiveBlindLoops, debounceLoops);
            telemetry.addData("[DBG] EverSawTags", everSawTags);
            telemetry.addData("Tag-lost wait", "%.2fs / %.2fs (tags: %d, blind: %d/%d)",
                    elapsed, maxWaitSec, visibleTags, consecutiveBlindLoops, debounceLoops);
            telemetry.addData("ExitReason", "%s (elapsed=%.2fs, loop=%d)",
                    lastExitReason, elapsed, loopCount);
            tagReader.addTelemetry(telemetry);
            telemetry.update();

            return keepRunning;
        }
    }

    @Override
    public void runOpMode() {
        Pose2d initialPose = new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING_DEG));

        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        ShooterPSV shooter = new ShooterPSV(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        LimelightTagReader tagReader = new LimelightTagReader(hardwareMap, LIMELIGHT_PIPELINE);
        tagReader.start();

        Action shootAction = new SequentialAction(Arrays.<Action>asList(
                new RunShooterForDurationAction(shooter, SHOOTER_TARGET_RPM, SPIN_UP_SEC, telemetry),
                new FeedForDurationAction(shooterBlocker, intakeTransfer, shooter,
                        SHOOTER_TARGET_RPM, SHOOT_SEC, telemetry),
                new StopShootingAction(shooterBlocker, intakeTransfer, shooter, telemetry)
        ));

        // After shooting: hold position while the tags are visible, up to 6 s,
        // and continue to park as soon as we can't see them (debounced).
        Action waitAfterShoot = new WaitForTagsLostAction(
                tagReader, telemetry, TAG_LOST_WAIT_SEC, MIN_VISIBLE_TAGS, TAG_LOST_DEBOUNCE_LOOPS
        );

        Pose2d poseAfterShoot = initialPose;

        Action parkAction = drive.actionBuilder(poseAfterShoot)
                .strafeTo(new Vector2d(START_X, START_Y + PRE_PARK_STRAFE_LEFT_IN))
                .turn(Math.toRadians(PARK_TURN_DEG))
                .strafeTo(new Vector2d(FINAL_PARK_X, FINAL_PARK_Y + 8))
                .build();

        // Spin the intake OUT for the entire park drive, then stop it.
        double outtakePower = -RobotConstants.IntakeTransferConstants.SPEED * 0.5;
        Action parkWithOuttake = new SequentialAction(Arrays.<Action>asList(
                new SetIntakePowerAction(intakeTransfer, outtakePower),
                parkAction,
                new SetIntakePowerAction(intakeTransfer, 0.0)
        ));

        Action fullAuto = new SequentialAction(Arrays.<Action>asList(
                shootAction,
                waitAfterShoot,
                parkWithOuttake
        ));

        shooter.display_telemetry(telemetry);
        tagReader.addTelemetry(telemetry);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            tagReader.stop();
            return;
        }

        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        Actions.runBlocking(fullAuto);

        // Safety: make sure the intake is off no matter how the auto ended.
        intakeTransfer.setPower(0.0);

        shooter.display_telemetry(telemetry);
        tagReader.addTelemetry(telemetry);
        telemetry.update();

        tagReader.stop();
    }
}