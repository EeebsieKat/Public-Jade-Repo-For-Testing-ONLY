package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class ShooterOld {
    public static double SPEED = 1.0;
    public static boolean MOTOR_REVERSED = false;


    HardwareMap hardwareMap;
    private DcMotor shooterMotor;

    public ShooterOld(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        shooterMotor = this.hardwareMap.get(DcMotor.class, "shooter");

        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        DcMotorSimple.Direction direction = MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
        shooterMotor.setDirection(direction);
    }

    public void update(Gamepad gamepad) {
        boolean shootButton = gamepad.x;

        double power = 0.0;

        if (shootButton) {
            power = SPEED;
        }

        shooterMotor.setPower(power);
    }

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Shooter Power", "%.2f", shooterMotor.getPower());
    }
}