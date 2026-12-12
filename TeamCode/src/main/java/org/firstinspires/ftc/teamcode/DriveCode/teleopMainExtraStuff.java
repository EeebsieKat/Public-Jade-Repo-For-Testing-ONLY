package org.firstinspires.ftc.teamcode.DriveCode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.IndicatorLightsPrism;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;
import org.firstinspires.ftc.teamcode.RobotConstants;

@Disabled
@Config
@TeleOp(name = "Teleop Main Extra Stuff", group = "1")
public class teleopMainExtraStuff extends LinearOpMode {

    Wheels wheels;
    IntakeTransfer intakeTransfer;
    Shooter shooter;
    // LiftarmThing liftarmThing;
    public Servo shooterBlocker;
    private LimelightTagReader tagReader;
    private IndicatorLightsPrism lights;
    public boolean isAtPosNine = false;
    private boolean lastButtonState = false;
    public boolean doRampUpPower = false;

    private boolean isReverseIntakeActive = false;
    private final ElapsedTime reverseIntakeTimer = new ElapsedTime();

    // Shooter velocity adjustment variables
    private double targetShooterVelocity = 1200.0;
    private boolean prevRightTrigger = false;
    private boolean prevLeftTrigger = false;

    ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {
        wheels = new Wheels(hardwareMap);
        intakeTransfer = new IntakeTransfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        // liftarmThing = new LiftarmThing(hardwareMap);

        shooterBlocker = hardwareMap.get(Servo.class, RobotConstants.TeleopConstants.SHOOTER_BLOCKER_NAME);
        tagReader = new LimelightTagReader(hardwareMap, RobotConstants.TeleopConstants.TAG_READER_NAME);
        lights = new IndicatorLightsPrism(hardwareMap, RobotConstants.TeleopConstants.INDICATOR_LIGHTS_NAME);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        // Initialize lights to locked and blocker to closed
        lights.setAlignment(LimelightTagReader.Alignment.LOCKED);
        tagReader.start();

        shooterBlocker.setPosition(RobotConstants.TeleopConstants.BLOCKER_CLOSED_POS);

        runtime.reset();

        while (opModeIsActive()) {
            boolean currentButtonState = gamepad2.y;

            if (currentButtonState && !lastButtonState) {
                isAtPosNine = !isAtPosNine;

                if (isAtPosNine) {
                    shooterBlocker.setPosition(RobotConstants.TeleopConstants.BLOCKER_OPEN_POS);
                    intakeTransfer.setPower(RobotConstants.TeleopConstants.REVERSE_INTAKE_POWER);
                    reverseIntakeTimer.reset();
                    isReverseIntakeActive = true;
                } else {
                    shooterBlocker.setPosition(RobotConstants.TeleopConstants.BLOCKER_CLOSED_POS);
                    if (isReverseIntakeActive) {
                        intakeTransfer.setPower(0.0);
                        isReverseIntakeActive = false;
                    }
                }
            }

            if (isReverseIntakeActive && reverseIntakeTimer.seconds() >= RobotConstants.TeleopConstants.REVERSE_INTAKE_DURATION_SEC) {
                intakeTransfer.setPower(0.0);
                isReverseIntakeActive = false;
            }

            doRampUpPower = isAtPosNine;

            shooter.rampuppower(doRampUpPower);

            lastButtonState = currentButtonState;

            // Manage indicator lights based on whether the shooter is open or closed
            LimelightTagReader.Alignment alignment = tagReader.getAlignment();
            if (!isAtPosNine) {
                lights.setAlignment(LimelightTagReader.Alignment.CLOSED);
            } else {
                lights.setAlignment(alignment);
            }

            telemetry.addData("Alignment", alignment);

            wheels.TeleOP_Drive(gamepad1);
            if (!isReverseIntakeActive) {
                intakeTransfer.update(gamepad2, false);
            }

            // --- Shooter Trigger Speed Adjustment Logic ---
            boolean currentRightTrigger = gamepad2.right_trigger > 0.5;
            boolean currentLeftTrigger = gamepad2.left_trigger > 0.5;

            if (currentRightTrigger && !prevRightTrigger) {
                targetShooterVelocity += 10;
            }
            if (currentLeftTrigger && !prevLeftTrigger) {
                targetShooterVelocity -= 10;
                if (targetShooterVelocity < 0) {
                    targetShooterVelocity = 0;
                }
            }

            prevRightTrigger = currentRightTrigger;
            prevLeftTrigger = currentLeftTrigger;

            // Update shooter normally (handles X toggle)
            shooter.update(gamepad2);

            // If the shooter is currently active (power > 0), override with our tuned velocity
            if (RobotConstants.ShooterConstants.TARGET_VELOCITY > 0) {
                shooter.setVelocity(targetShooterVelocity);
            }
            // ---------------------------------------------

            // liftarmThing.update(gamepad2);

            wheels.display_telemetry(telemetry);
            intakeTransfer.display_telemetry(telemetry);
            shooter.display_telemetry(telemetry);
            telemetry.addData("Ramping up power?", doRampUpPower);
            telemetry.addData("Is shooter blocker open?", isAtPosNine);
            telemetry.addData("Target Shooter Velocity", targetShooterVelocity);
            // liftarmThing.display_telemetry(telemetry);
            telemetry.addData("Tags visible", tagReader.getVisibleTagCount());
            tagReader.addTelemetry(telemetry);
            telemetry.update();
        }

        if (tagReader != null) {
            tagReader.stop();
        }
    }
}