package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;

public class IntakeTransfer {

    public static boolean isIntakeIntaking = false;

    HardwareMap hardwareMap;
    private DcMotor intakeMotor;
    private DcMotor bottomTransferMotor;
    private DcMotor topTransferMotor;

    public IntakeTransfer(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        // Initialize hardware components (make sure names match your Robot Configuration)
        intakeMotor = this.hardwareMap.get(DcMotor.class, "intake");
        bottomTransferMotor = this.hardwareMap.get(DcMotor.class, "transfer");
        topTransferMotor = this.hardwareMap.get(DcMotor.class, "top_transfer");

        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bottomTransferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        topTransferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bottomTransferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        topTransferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        DcMotorSimple.Direction direction = RobotConstants.IntakeTransferConstants.MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;

        intakeMotor.setDirection(direction);
        bottomTransferMotor.setDirection(direction);
        topTransferMotor.setDirection(direction);

        // Stop the motor on startup
        topTransferMotor.setPower(0.0);
    }

    public void update(Gamepad gamepad, boolean IsDriving) { //IsDriving == true when driving
        boolean intakeButton = gamepad.a;
        boolean shootButton = gamepad.y;
        boolean reverseButton = gamepad.options || gamepad.right_bumper;

        double intakePower = 0.0;
        double bottomTransferPower = 0.0;
        double topTransferPower = 0.0;

        if (shootButton) {
            intakePower = RobotConstants.IntakeTransferConstants.SPEED;
            bottomTransferPower = RobotConstants.IntakeTransferConstants.SPEED;
            topTransferPower = RobotConstants.IntakeTransferConstants.SERVO_RUNNING_POWER;
            isIntakeIntaking = true;

        } else if (reverseButton) {
            intakePower = -RobotConstants.IntakeTransferConstants.SPEED ;
            bottomTransferPower = -RobotConstants.IntakeTransferConstants.SPEED ;
            topTransferPower = -RobotConstants.IntakeTransferConstants.SERVO_RUNNING_POWER;
            isIntakeIntaking = false;

        } else if (intakeButton) {
            intakePower = RobotConstants.IntakeTransferConstants.SPEED;
            bottomTransferPower = RobotConstants.IntakeTransferConstants.SPEED;
            topTransferPower = 0.0;
            isIntakeIntaking = true;

        } else if (IsDriving) {
            intakePower = -RobotConstants.IntakeTransferConstants.SPEED * 0.25;
            isIntakeIntaking = false;

        } else {
            intakePower = 0.0;
            bottomTransferPower = 0.0;
            topTransferPower = 0.0;
            isIntakeIntaking = false;
        }

        intakeMotor.setPower(intakePower);
        bottomTransferMotor.setPower(bottomTransferPower);
        topTransferMotor.setPower(topTransferPower);
    }

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Intake Power", "%.2f", intakeMotor.getPower());
        telemetry.addData("Bottom Transfer Power", "%.2f", bottomTransferMotor.getPower());
        telemetry.addData("Top Transfer Power", "%.2f", topTransferMotor.getPower());
        telemetry.addData("Intake Active", isIntakeIntaking);
    }

    public boolean isIntakeIntaking() {
        return isIntakeIntaking;
    }

    public void setPower(double power) {
        intakeMotor.setPower(power);
        bottomTransferMotor.setPower(power);
        topTransferMotor.setPower(power > 0.0 ? RobotConstants.IntakeTransferConstants.SERVO_RUNNING_POWER : 0.0);
        isIntakeIntaking = (power > 0.0);
    }

    /** Runs only the intake + bottom transfer (top transfer / shooter feed stays off). */
    public void setIntakeOnlyPower(double power) {
        intakeMotor.setPower(power);
        bottomTransferMotor.setPower(power);
        topTransferMotor.setPower(0.0);
        isIntakeIntaking = (power > 0.0);
    }
}