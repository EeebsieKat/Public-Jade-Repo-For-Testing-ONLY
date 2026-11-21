package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntakeTransfer {

    public static double SPEED = 1.0;
    public static boolean MOTOR_REVERSED = false;
    public static boolean isIntakeIntaking = false;

    HardwareMap hardwareMap;
    private DcMotor transferMotor;
    private DcMotor intakeMotor;

    public IntakeTransfer(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        intakeMotor = this.hardwareMap.get(DcMotor.class, "intake");
        transferMotor = this.hardwareMap.get(DcMotor.class, "transfer");

        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        DcMotorSimple.Direction direction = MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;

        intakeMotor.setDirection(direction);
        transferMotor.setDirection(direction);
    }

    public void update(Gamepad gamepad) {
        boolean r2 = gamepad.a;
        boolean r1 = gamepad.options;

        double power = 0.0;

        if (r2) {
            power = SPEED;
        } else if (r1) {
            power = -SPEED * 0.5;
        }

        intakeMotor.setPower(power);
        transferMotor.setPower(power);

        isIntakeIntaking = (power > 0.0);
    }

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Intake Power", "%.2f", intakeMotor.getPower());
        telemetry.addData("Transfer Power", "%.2f", transferMotor.getPower());
    }

    public boolean isIntakeIntaking() {
        return isIntakeIntaking;
    }

    public void setPower(double power) {
        intakeMotor.setPower(power);
        transferMotor.setPower(power);
        isIntakeIntaking = (power > 0.0);
    }
}
