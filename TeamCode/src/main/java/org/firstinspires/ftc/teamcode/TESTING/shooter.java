package org.firstinspires.ftc.teamcode.TESTING;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Disabled
@TeleOp(name = "shooter test platform")
public class shooter extends OpMode {

    private DcMotor ShooterThing;
    private int speedprecent = 0;

    @Override
    public void init() {
        ShooterThing = hardwareMap.get(DcMotor.class, "LF");

        ShooterThing.setPower(0);
        ShooterThing.setDirection(DcMotorSimple.Direction.FORWARD);
        ShooterThing.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void loop() {

        boolean decrease = gamepad1.leftBumperWasPressed();
        boolean increase = gamepad1.rightBumperWasPressed();

        if (decrease) {
            speedprecent = Math.max(0, speedprecent - 10);
        }

        if (increase) {
            speedprecent = Math.min(100, speedprecent + 10);
        }

        double power = speedprecent / 100.0;
        ShooterThing.setPower(power);

        telemetry.addData("Left bumper held", gamepad1.left_bumper);
        telemetry.addData("Right bumper held", gamepad1.right_bumper);
        telemetry.addData("Speed percent", speedprecent);
        telemetry.addData("Power", power);
        telemetry.update();
    }

    @Override
    public void stop() {
        ShooterThing.setPower(0);
    }
}