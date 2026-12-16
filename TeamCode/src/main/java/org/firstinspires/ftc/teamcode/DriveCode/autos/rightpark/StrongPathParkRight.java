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
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.Arrays;

@Config
@Autonomous(name = "Strong Path Park Right", group = "Right")
public class StrongPathParkRight extends LinearOpMode {
    public static double SHOOTER_TARGET_RPM = RobotConstants.ShooterConstants.TARGET_VELOCITY;
    public static double BLOCKER_CLOSED_POS = 0.2;
    public static double BLOCKER_OPEN_POS = 0.8;

    public static double SPIN_UP_SEC = RobotConstants.AutoConstants.SPIN_UP_SECONDS;
    public static double SHOOT_SEC = RobotConstants.AutoConstants.SHOOT_SECONDS;
    public static double PRE_PARK_STRAFE_LEFT_IN = 12.0;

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

    @Override
    public void runOpMode() {
        Pose2d initialPose = new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING_DEG));

        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        ShooterPSV shooter = new ShooterPSV(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        Action shootAction = new SequentialAction(Arrays.<Action>asList(
                new RunShooterForDurationAction(shooter, SHOOTER_TARGET_RPM, SPIN_UP_SEC, telemetry),
                new FeedForDurationAction(shooterBlocker, intakeTransfer, shooter,
                        SHOOTER_TARGET_RPM, SHOOT_SEC, telemetry),
                new StopShootingAction(shooterBlocker, intakeTransfer, shooter, telemetry)
        ));

        Pose2d poseAfterShoot = initialPose;

        Action parkAction = drive.actionBuilder(poseAfterShoot)
                .strafeTo(new Vector2d(START_X, START_Y + PRE_PARK_STRAFE_LEFT_IN))
                .turn(Math.toRadians(PARK_TURN_DEG))
                .strafeTo(new Vector2d(FINAL_PARK_X, FINAL_PARK_Y + 8))
                .strafeTo(new Vector2d(FINAL_PARK_X + 20, FINAL_PARK_Y + 8))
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
                parkWithOuttake
        ));

        shooter.display_telemetry(telemetry);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        Actions.runBlocking(fullAuto);

        intakeTransfer.setPower(0.0);
        shooter.stopMotors();

        // Safety: make sure the intake is off no matter how the auto ended.
        intakeTransfer.setPower(0.0);

        shooter.display_telemetry(telemetry);
        telemetry.update();
    }
}