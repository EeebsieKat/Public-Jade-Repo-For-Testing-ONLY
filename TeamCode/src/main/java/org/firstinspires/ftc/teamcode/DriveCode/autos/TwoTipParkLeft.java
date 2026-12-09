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
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.Arrays;

@Config
@Autonomous(name = "Two Tip Park Left")
public class TwoTipParkLeft extends LinearOpMode {
    public static double SHOOTER_TARGET_VELOCITY = RobotConstants.ShooterConstants.TARGET_VELOCITY;
    public static double BLOCKER_CLOSED_POS = 0.2;
    public static double BLOCKER_OPEN_POS = 0.8;

    public static double SPIN_UP_SEC = 4.0;
    public static double SHOOT_SEC = 5.0;
    public static double PRE_PARK_STRAFE_LEFT_IN = 6.0;

    private static final double START_X = -60.0;
    private static final double START_Y = 12.0;
    private static final double START_HEADING_DEG = 0.0;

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
            return false;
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
            return false;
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
            return false;
        }
    }

    @Override
    public void runOpMode() {
        Pose2d initialPose = new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING_DEG));

        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        Shooter shooter = new Shooter(hardwareMap);
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Servo shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        Action shootAction = new SequentialAction(Arrays.<Action>asList(
                new StartShooterAction(shooter, telemetry),
                new SleepAction(SPIN_UP_SEC),
                new StartFeedingAction(shooterBlocker, intakeTransfer, shooter, telemetry),
                new SleepAction(SHOOT_SEC),
                new StopShootingAction(shooterBlocker, intakeTransfer, shooter, telemetry)
        ));

        Action preParkStrafeAction = drive.actionBuilder(initialPose)
                .strafeTo(new Vector2d(START_X, START_Y + PRE_PARK_STRAFE_LEFT_IN))
                .build();

        shooter.display_telemetry(telemetry);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        // 1. Run the full shoot sequence and wait until it finishes
        Actions.runBlocking(shootAction);

        // 2. Run the initial strafe and wait until it finishes
        Actions.runBlocking(preParkStrafeAction);

        // Add next Actions here and call Actions.runBlocking(...) on each

        shooter.display_telemetry(telemetry);
        telemetry.update();
    }
}