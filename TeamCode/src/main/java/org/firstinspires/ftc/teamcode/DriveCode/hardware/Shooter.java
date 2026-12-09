package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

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

        // Apply initial PIDF coefficients from Constants
        applyPIDF();
    }

    private void applyPIDF() {
        PIDFCoefficients pidf = new PIDFCoefficients(
                RobotConstants.ShooterConstants.P,
                RobotConstants.ShooterConstants.I,
                RobotConstants.ShooterConstants.D,
                RobotConstants.ShooterConstants.F
        );
        shooterMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
    }

    public void update(Gamepad gamepad) {
        boolean currentX = gamepad.x;

        if (currentX && !prevXButton) {
            isShooting = !isShooting;
        }
        prevXButton = currentX;

        // Continuously apply PIDF in case you changed them live in FTC Dashboard
        applyPIDF();

        double targetVel = isShooting ? RobotConstants.ShooterConstants.TARGET_VELOCITY : 0.0;
        shooterMotor.setVelocity(targetVel);
    }

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Shooter Velocity", shooterMotor.getVelocity());
        telemetry.addData("Target Velocity", isShooting ? RobotConstants.ShooterConstants.TARGET_VELOCITY : 0.0);
        telemetry.addData("Shooter Status", isShooting ? "ON" : "OFF");
        telemetry.addData("Shooter Power (Output)", "%.2f", shooterMotor.getPower());

        // Print current PIDF to telemetry to verify dashboard updates
        PIDFCoefficients currentPidf = shooterMotor.getPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER);
        telemetry.addData("PIDF", "P=%.1f, I=%.1f, D=%.1f, F=%.1f", currentPidf.p, currentPidf.i, currentPidf.d, currentPidf.f);
    }

    public void rampuppower(boolean rampuptoggle) {
        allowNormalSpeed = !rampuptoggle;
    }

    public void setVelocity(double velocity) {
        RobotConstants.ShooterConstants.TARGET_VELOCITY = velocity;
        shooterMotor.setVelocity(velocity);
    }
}