package org.firstinspires.ftc.teamcode.DriveCode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;

@TeleOp(name = "Testing OpMode", group = "Test")
public class TurretRotationTest extends LinearOpMode {
    private Servo shooterBlocker;

    private boolean isAtPosNine = false;
    private boolean lastButtonState = false;

    @Override
    public void runOpMode() {
        shooterBlocker = hardwareMap.get(Servo.class, "shooterBlocker");

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        shooterBlocker.setPosition(0.5);

        while (opModeIsActive()) {
            boolean currentButtonState = gamepad2.y;

            if (currentButtonState && !lastButtonState) {
                isAtPosNine = !isAtPosNine;

                if (isAtPosNine) {
                    shooterBlocker.setPosition(0.67);
                } else {
                    shooterBlocker.setPosition(0.5);
                }
            }

            lastButtonState = currentButtonState;

            telemetry.update();
        }
    }
}