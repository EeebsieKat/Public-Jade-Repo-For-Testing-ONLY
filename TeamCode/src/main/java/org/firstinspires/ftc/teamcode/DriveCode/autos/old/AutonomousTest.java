package org.firstinspires.ftc.teamcode.DriveCode.autos.old;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.LiftarmThing;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Odometry;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;

@Autonomous(name = "Autonomous Test", group = "Test")
public class AutonomousTest extends LinearOpMode {
    Wheels wheels;
    IntakeTransfer intakeTransfer;
    Shooter shooter;
    LiftarmThing liftarmThing;
    Odometry odometry;
    public Servo shooterBlocker;

    @Override
    public void runOpMode() {
        wheels = new Wheels(hardwareMap);
        wheels.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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
            driveToPosition(0.0, 24.0, 0.3);

            wheels.stop();

            telemetry.addData("Status", "Path Complete");
            telemetry.update();
            sleep(1000);
        }
    }

    private void driveToPosition(double targetX, double targetY, double maxPower) {
        while (opModeIsActive()) {
            odometry.update(null);

            double currentX = odometry.getX();
            double currentY = odometry.getY();

            double errorY = targetY - currentY;
            double errorX = targetX - currentX;

            if (Math.abs(errorY) < 0.5 && Math.abs(errorX) < 0.5) {
                break;
            }

            double drivePower = Math.min(Math.max(errorY * 0.05, -maxPower), maxPower);
            double strafePower = Math.min(Math.max(errorX * 0.05, -maxPower), maxPower);

            double frontLeftPower  = drivePower + strafePower;
            double frontRightPower = drivePower - strafePower;
            double backLeftPower   = drivePower - strafePower;
            double backRightPower  = drivePower + strafePower;

            wheels.driveRaw(frontLeftPower, frontRightPower, backLeftPower, backRightPower);

            odometry.display_telemetry(telemetry);
            telemetry.addData("Target Y", targetY);
            telemetry.addData("Error Y", "%.2f", errorY);
            telemetry.addData("LF Power", wheels.FLMotor.getPower());
            telemetry.addData("RF Power", wheels.FRMotor.getPower());
            telemetry.addData("LB Power", wheels.BLMotor.getPower());
            telemetry.addData("RB Power", wheels.BRMotor.getPower());
            telemetry.update();

            sleep(20);
        }

        wheels.stop();
    }
}