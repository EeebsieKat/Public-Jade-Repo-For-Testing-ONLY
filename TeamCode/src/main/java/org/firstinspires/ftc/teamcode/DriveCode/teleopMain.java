package org.firstinspires.ftc.teamcode.DriveCode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.LiftarmThing;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.ShooterOld;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.IndicatorLightsPrism;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;

@TeleOp(name = "Teleop Main", group = "Main")
public class teleopMain extends LinearOpMode {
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

    ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {
        wheels = new Wheels(hardwareMap);
        intakeTransfer = new IntakeTransfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        // liftarmThing = new LiftarmThing(hardwareMap);
        shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");
        tagReader = new LimelightTagReader(hardwareMap, "awesome_sauce_apriltags");
        lights = new IndicatorLightsPrism(hardwareMap, "indicator_prism");

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        lights.setAlignment(LimelightTagReader.Alignment.NO_TARGET_OR_BAD);
        tagReader.start();

        shooterBlocker.setPosition(0.9);

        runtime.reset();

        while (opModeIsActive()) {
            boolean currentButtonState = gamepad2.y;

            if (currentButtonState && !lastButtonState) {
                isAtPosNine = !isAtPosNine;

                if (isAtPosNine) {
                    shooterBlocker.setPosition(0.0);
                    intakeTransfer.setPower(-0.7);
                    reverseIntakeTimer.reset();
                    isReverseIntakeActive = true;
                } else {
                    shooterBlocker.setPosition(0.9);
                    if (isReverseIntakeActive) {
                        intakeTransfer.setPower(0.0);
                        isReverseIntakeActive = false;
                    }
                }
            }

            if (isReverseIntakeActive && reverseIntakeTimer.seconds() >= 1.0) {
                intakeTransfer.setPower(0.0);
                isReverseIntakeActive = false;
            }

            doRampUpPower = isAtPosNine;

            shooter.rampuppower(doRampUpPower);

            lastButtonState = currentButtonState;

            LimelightTagReader.Alignment alignment = tagReader.getAlignment();
            lights.setAlignment(alignment);
            telemetry.addData("Alignment", alignment);

            wheels.TeleOP_Drive(gamepad1);
            if (!isReverseIntakeActive) {
                intakeTransfer.update(gamepad2);
            }
            shooter.update(gamepad2);
            // liftarmThing.update(gamepad2);

            wheels.display_telemetry(telemetry);
            intakeTransfer.display_telemetry(telemetry);
            shooter.display_telemetry(telemetry);
            telemetry.addData("Ramping up power?", doRampUpPower);
            telemetry.addData("Is shooter blocker open?", isAtPosNine);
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