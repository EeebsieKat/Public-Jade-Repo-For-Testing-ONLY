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

import java.util.Arrays;

@Config
@Autonomous(name = "Strong Path Park Left")
public class StrongPathParkLeft extends LinearOpMode {
    // --- Tuning and Hardware Constants ---
    public static double SHOOTER_TARGET_VELOCITY = 1200.0;
    public static double BLOCKER_CLOSED_POS = 0.2;
    public static double BLOCKER_OPEN_POS = 0.8;

    public static double SPIN_UP_SEC = 4.0;
    public static double SHOOT_SEC = 5.0;

    // --- Path constants (degrees, inches) ---
    private static final double START_X = -60.0;
    private static final double START_Y = 12.0;
    private static final double START_HEADING_DEG = 0.0;

    private static final double SHOOT_X = -60.0;
    private static final double SHOOT_Y = 27.0;
    private static final double SHOOT_TURN_DEG = -25.0;

    private static final double PARK_TURN_DEG = 27.0;
    private static final double PARK_WAYPOINT_X = -60.0;
    private static final double PARK_WAYPOINT_Y = 52.0;
    private static final double FINAL_PARK_X = 30.0;
    private static final double FINAL_PARK_Y = 52.0;

    // ------------------------------------------------------------------
    // Named actions
    // ------------------------------------------------------------------

    /** Spins up the shooter to target velocity. */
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

    /** Opens the blocker and starts the intake/transfer to feed game pieces. */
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
            intakeTransfer.setPower(IntakeTransfer.SPEED);
            shooter.display_telemetry(telemetry);
            telemetry.update();
            return false;
        }
    }

    /** Stops intake and shooter, then closes the blocker. */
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

        // --- Action Sequence 1: Move to shooting position ---
        Action moveToShoot = drive.actionBuilder(initialPose)
                .strafeTo(new Vector2d(SHOOT_X, SHOOT_Y))
                .turn(Math.toRadians(SHOOT_TURN_DEG))
                .build();

        // --- Action Sequence 2: Spin up, feed/shoot, and stop ---
        Action shootAction = new SequentialAction(Arrays.<Action>asList(
                new StartShooterAction(shooter, telemetry),
                new SleepAction(SPIN_UP_SEC),
                new StartFeedingAction(shooterBlocker, intakeTransfer, shooter, telemetry),
                new SleepAction(SHOOT_SEC),
                new StopShootingAction(shooterBlocker, intakeTransfer, shooter, telemetry)
        ));

        // --- Heading after the initial shoot turn ---
        double headingAfterShootRad = Math.toRadians(START_HEADING_DEG + SHOOT_TURN_DEG);
        Pose2d poseAfterShoot = new Pose2d(SHOOT_X, SHOOT_Y, headingAfterShootRad);

        // --- Action Sequence 3: Return from shoot and park ---
        Action parkAction = drive.actionBuilder(poseAfterShoot)
                .turn(Math.toRadians(PARK_TURN_DEG))
                .strafeTo(new Vector2d(PARK_WAYPOINT_X, PARK_WAYPOINT_Y))
                .strafeTo(new Vector2d(FINAL_PARK_X, FINAL_PARK_Y))
                .build();

        Action fullAuto = new SequentialAction(Arrays.<Action>asList(
                moveToShoot,
                shootAction,
                parkAction
        ));

        shooter.display_telemetry(telemetry);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Match TeleOp starting state with blocker closed
        shooterBlocker.setPosition(BLOCKER_CLOSED_POS);

        Actions.runBlocking(fullAuto);

        shooter.display_telemetry(telemetry);
        telemetry.update();
    }
}