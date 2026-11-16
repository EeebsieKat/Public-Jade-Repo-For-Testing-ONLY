package org.firstinspires.ftc.teamcode.DriveCode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.Odometry;

@TeleOp(name = "Odometry Calibration Test", group = "Localization")
public class OdometryCalibrationTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Odometry odometry = new Odometry(hardwareMap);

        telemetry.addData("Status", "Ready. Press 'A' to reset position to zero.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            odometry.update(gamepad1);

            odometry.display_telemetry(telemetry);

            double x = odometry.getX();
            double y = odometry.getY();
            double distanceFromStart = Math.hypot(x, y);

            telemetry.addData("Total Distance (in)", "%.2f", distanceFromStart);
            odometry.display_telemetry(telemetry);
            telemetry.update();
        }
    }
}