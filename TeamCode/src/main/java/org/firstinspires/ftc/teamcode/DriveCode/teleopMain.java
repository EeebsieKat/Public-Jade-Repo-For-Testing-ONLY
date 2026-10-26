package org.firstinspires.ftc.teamcode.DriveCode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;

@TeleOp(name = "Teleop Main", group = "Main")
public class teleopMain extends LinearOpMode {
    Wheels wheels;
    IntakeTransfer intakeTransfer;
    Shooter shooter;

    @Override
    public void runOpMode() {
        wheels = new Wheels(hardwareMap);
        intakeTransfer = new IntakeTransfer(hardwareMap);
        shooter = new Shooter(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            wheels.TeleOP_Drive(gamepad1);
            intakeTransfer.update(gamepad2);
            shooter.update(gamepad2);

            wheels.display_telemetry(telemetry);
            intakeTransfer.display_telemetry(telemetry);
            shooter.display_telemetry(telemetry);
            telemetry.update();
        }
    }
}