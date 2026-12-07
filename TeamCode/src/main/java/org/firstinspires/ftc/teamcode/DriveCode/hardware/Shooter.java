package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;

public class Shooter {
    HardwareMap hardwareMap;
    private DcMotorEx shooterMotor;

    public boolean allowNormalSpeed = true;

    private boolean isShooting = false;
    private boolean prevXButton = false;

    public Shooter(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        shooterMotor = this.hardwareMap.get(DcMotorEx.class, "shooter");

        shooterMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        DcMotorSimple.Direction direction = RobotConstants.ShooterConstants.MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
        shooterMotor.setDirection(direction);
    }

    public void update(Gamepad gamepad) {
        boolean currentX = gamepad.x;

        if (currentX && !prevXButton) {
            isShooting = !isShooting;
        }
        prevXButton = currentX;

        if (isShooting) {
            RobotConstants.ShooterConstants.POWER = RobotConstants.ShooterConstants.SHOOTER_RAMP_SPEED; //TODO: Tune this to our new shooter!
        } else {
            RobotConstants.ShooterConstants.POWER = 0;
        }

        shooterMotor.setVelocity(RobotConstants.ShooterConstants.POWER);
    }

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Shooter velocity", shooterMotor.getVelocity());
        telemetry.addData("Desired Velocity", RobotConstants.ShooterConstants.POWER);
        telemetry.addData("Shooter Status", isShooting ? "ON" : "OFF");
        telemetry.addData("Shooter Power", "%.2f", shooterMotor.getPower());
    }

    public void rampuppower(boolean rampuptoggle) {
        if (rampuptoggle) {
            allowNormalSpeed = false;
        } else {
            allowNormalSpeed = true;
        }
    }

    public void setVelocity(double velocity) {
        RobotConstants.ShooterConstants.POWER = (long) velocity;
        shooterMotor.setVelocity(velocity);
    }
}