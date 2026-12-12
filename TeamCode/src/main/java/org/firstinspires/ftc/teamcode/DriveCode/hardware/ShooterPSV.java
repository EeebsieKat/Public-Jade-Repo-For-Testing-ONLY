package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.Flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.RobotConstants;

public class ShooterPSV {
    Flywheel flywheel = Flywheel.getInstance();
    private final HardwareMap hardwareMap;
    private final DcMotorEx shooterMotor;

    // Encoder & drivetrain constants from Flywheel
    private static final double ENCODER_CPM = 28.0;
    private static final double GEAR_RATIO = 1.0;

    // Feedforward + Proportional gains
    private double kS = flywheel.kS;
    private double kV = flywheel.kV;
    private double kP = flywheel.kP;

    public boolean allowNormalSpeed = true;
    private boolean isShooting = false;
    private boolean prevXButton = false;
    private double currentTargetRPM = 0.0;

    public ShooterPSV(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        shooterMotor = this.hardwareMap.get(DcMotorEx.class, "shooter");
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        DcMotorSimple.Direction direction = RobotConstants.ShooterConstants.MOTOR_REVERSED
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD;
        shooterMotor.setDirection(direction);
    }

    public void setGains(double kS, double kV, double kP) {
        this.kS = kS;
        this.kV = kV;
        this.kP = kP;
    }

    public void setMotorPower(double power) {
        shooterMotor.setPower(power);
    }

    public void stopMotors() {
        currentTargetRPM = 0.0;
        shooterMotor.setPower(0.0);
    }

    public double getTicksPerSec() {
        return shooterMotor.getVelocity();
    }

    public double getRPM() {
        return ((getTicksPerSec() / ENCODER_CPM) * 60.0) / GEAR_RATIO;
    }

    public void setMotorRPM(double targetRPM) {
        if (targetRPM <= 0.0) {
            shooterMotor.setPower(0.0);
            return;
        }

        double error = targetRPM - getRPM();
        double ff = (kV * targetRPM) + kS;
        double fb = error * kP;
        double power = ff + fb;

        setMotorPower(power);
    }

    public void update(Gamepad gamepad) {
        boolean currentX = gamepad.x;

        if (currentX && !prevXButton) {
            isShooting = !isShooting;
        }
        prevXButton = currentX;

        currentTargetRPM = isShooting ? RobotConstants.ShooterConstants.TARGET_VELOCITY : 0.0;
        setMotorRPM(currentTargetRPM);
    }

    public void display_telemetry(Telemetry telemetry) {
        double currentRPM = getRPM();

        telemetry.addData("Shooter RPM", "%.1f", currentRPM);
        telemetry.addData("Target RPM", "%.1f", currentTargetRPM);
        telemetry.addData("Shooter Velocity (ticks/s)", "%.1f", getTicksPerSec());
        telemetry.addData("Shooter Status", isShooting ? "ON" : "OFF");
        telemetry.addData("Shooter Power (Output)", "%.3f", shooterMotor.getPower());
        telemetry.addData("Gains (kS, kV, kP)", "%.4f, %.6f, %.6f", kS, kV, kP);
    }

    public void rampuppower(boolean rampuptoggle) {
        allowNormalSpeed = !rampuptoggle;
    }

    public void setVelocity(double targetRPM) {
        RobotConstants.ShooterConstants.TARGET_VELOCITY = targetRPM;
        currentTargetRPM = isShooting ? targetRPM : 0.0;
        setMotorRPM(currentTargetRPM);
    }
}