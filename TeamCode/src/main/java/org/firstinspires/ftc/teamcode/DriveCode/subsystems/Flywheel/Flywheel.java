package org.firstinspires.ftc.teamcode.DriveCode.subsystems.Flywheel;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Flywheel {
    private DcMotorEx motor1;

    private double encoderCPM = 28;

    private double kS = 0.16, kV = 0.000488, kP = 0.0009;

    private double gearRatio = 3;

    public void init(HardwareMap hardware) {
        motor1 = hardware.get(DcMotorEx.class, "shooter");

        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setMotorPower(double power) {
        motor1.setPower(power);
    }

    public void stopMotors() {
        motor1.setPower(0);
    }

    public void setMotorRPM(double targetRPM) {
        // call this every loop
        double error = targetRPM - getRPM();
        double ff = (kV * targetRPM) + kS;
        double fb = error * kP;
        double power = ff + fb;

        setMotorPower(power);
    }

    public double getTicksPerSec() {
        return motor1.getVelocity();
    }

    public double getRPM() {
        return ((getTicksPerSec() / encoderCPM) * 60) / gearRatio;
    }
}
