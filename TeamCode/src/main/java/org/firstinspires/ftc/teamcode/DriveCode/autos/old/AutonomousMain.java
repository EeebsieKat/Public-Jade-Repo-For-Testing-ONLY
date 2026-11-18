package org.firstinspires.ftc.teamcode.DriveCode.autos.old;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.LiftarmThing;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Odometry;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;

@Autonomous(name = "Autonomous Main", group = "Main")
public class AutonomousMain extends LinearOpMode {
    Wheels wheels;
    IntakeTransfer intakeTransfer;
    Shooter shooter;
    LiftarmThing liftarmThing;
    Odometry odometry;
    public Servo shooterBlocker;

    @Override
    public void runOpMode() {
        wheels = new Wheels(hardwareMap);
        intakeTransfer = new IntakeTransfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        liftarmThing = new LiftarmThing(hardwareMap);
        odometry = new Odometry(hardwareMap);
        shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        shooterBlocker.setPosition(0.0);

        telemetry.addData("Status", "Autonomous Initialized");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            odometry.update(null);

            shooter.setVelocity(1580);
            sleep(1200);

            shooterBlocker.setPosition(1.0);
            sleep(800);

            shooterBlocker.setPosition(0.0);
            shooter.setVelocity(0.0);
            sleep(300);

            double targetX = odometry.getX() - 36.0;
            double targetY = odometry.getY();
            double targetHeading = odometry.getHeadingRadians();
            driveToPositionWithHeading(targetX, targetY, targetHeading, 0.3);
            sleep(300);

            targetY = odometry.getY() + 96.0;
            targetHeading = odometry.getHeadingRadians();
            driveToPositionWithHeading(targetX, targetY, targetHeading, 0.3);
            sleep(300);

            targetX = odometry.getX() - 8.0;
            targetHeading = odometry.getHeadingRadians();
            driveToPositionWithHeading(targetX, targetY, targetHeading, 0.3);

            wheels.stop();

            telemetry.addData("Status", "Path Complete");
            telemetry.update();
            sleep(1000);
        }
    }

    private void driveToPositionWithHeading(double targetX, double targetY, double targetHeading, double maxPower) {
        while (opModeIsActive()) {
            odometry.update(null);

            double currentX = odometry.getX();
            double currentY = odometry.getY();
            double currentHeading = odometry.getHeadingRadians();

            double errorY = targetY - currentY;
            double errorX = targetX - currentX;
            double errorHeading = targetHeading - currentHeading;

            errorHeading = Math.atan2(Math.sin(errorHeading), Math.cos(errorHeading));

            if (Math.abs(errorY) < 0.5 && Math.abs(errorX) < 0.5 && Math.abs(errorHeading) < 0.05) {
                break;
            }

            double drivePower = Math.min(Math.max(errorY * 0.05, -maxPower), maxPower);
            double strafePower = Math.min(Math.max(errorX * 0.05, -maxPower), maxPower);
            double turnPower = Math.min(Math.max(errorHeading * 0.8, -maxPower), maxPower);

            double frontLeftPower  = drivePower + strafePower + turnPower;
            double frontRightPower = drivePower - strafePower - turnPower;
            double backLeftPower   = drivePower - strafePower + turnPower;
            double backRightPower  = drivePower + strafePower - turnPower;

            wheels.driveRaw(frontLeftPower, frontRightPower, backLeftPower, backRightPower);

            odometry.display_telemetry(telemetry);
            telemetry.addData("Target Heading (rad)", targetHeading);
            telemetry.addData("Heading Error", "%.2f", errorHeading);
            telemetry.update();
        }
        wheels.stop();
    }

    private void turnToHeading(double targetHeading, double maxPower) {
        while (opModeIsActive()) {
            odometry.update(null);
            double currentHeading = odometry.getHeadingRadians();
            double errorHeading = targetHeading - currentHeading;

            errorHeading = Math.atan2(Math.sin(errorHeading), Math.cos(errorHeading));

            if (Math.abs(errorHeading) < 0.02) {
                break;
            }

            double turnPower = Math.min(Math.max(errorHeading * 1.0, -maxPower), maxPower);

            wheels.driveRaw(turnPower, -turnPower, turnPower, -turnPower);

            telemetry.addData("Turning Error", "%.2f", errorHeading);
            telemetry.update();
        }
        wheels.stop();
    }
}