package org.firstinspires.ftc.teamcode.DriveCode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.LiftarmThing;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.ShooterOld;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;

@TeleOp(name = "Teleop Main", group = "Main")
public class teleopMain extends LinearOpMode {
    Wheels wheels;
    IntakeTransfer intakeTransfer;
    Shooter shooter;
    LiftarmThing liftarmThing;
    public Servo shooterBlocker;

    public boolean isAtPosNine = false;
    private boolean lastButtonState = false;
    public boolean doRampUpPower = false;

    @Override
    public void runOpMode() {
        // wheels = new Wheels(hardwareMap);
        intakeTransfer = new IntakeTransfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        liftarmThing = new LiftarmThing(hardwareMap);
        shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        shooterBlocker.setPosition(0.0);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean currentButtonState = gamepad2.y;

            if (currentButtonState && !lastButtonState) {
                isAtPosNine = !isAtPosNine;

                if (isAtPosNine) {
                    shooterBlocker.setPosition(0.9);
                } else {
                    shooterBlocker.setPosition(0.0);
                }
            }

            doRampUpPower = intakeTransfer.isIntakeIntaking() && isAtPosNine;

            shooter.rampuppower(doRampUpPower);

            lastButtonState = currentButtonState;

            // wheels.TeleOP_Drive(gamepad1);
            intakeTransfer.update(gamepad2);
            shooter.update(gamepad2);
            liftarmThing.update(gamepad2);

            // wheels.display_telemetry(telemetry);
            intakeTransfer.display_telemetry(telemetry);
            shooter.display_telemetry(telemetry);
            liftarmThing.display_telemetry(telemetry);
            telemetry.update();
        }
    }
}