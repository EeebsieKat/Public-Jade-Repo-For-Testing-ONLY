package org.firstinspires.ftc.teamcode.DriveCode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.ShooterPSV;
import org.firstinspires.ftc.teamcode.RobotConstants;

@Config
@TeleOp(name = "Shooter Motor Warmup", group = "Test")
public class ShooterMotorWarmup extends LinearOpMode {

    public static double TARGET_RPM = RobotConstants.ShooterConstants.TARGET_VELOCITY;

    @Override
    public void runOpMode() {
        ShooterPSV shooter = new ShooterPSV(hardwareMap);
        shooter.stopMotors();

        telemetry.addData("Status", "Ready - Target RPM: %.1f", TARGET_RPM);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            shooter.setMotorRPM(TARGET_RPM);
            telemetry.addData("Shooter RPM", "%.1f", shooter.getRPM());
            telemetry.addData("Target RPM", "%.1f", TARGET_RPM);
            telemetry.update();
        }

        shooter.stopMotors();
    }
}