package org.firstinspires.ftc.teamcode.DriveCode.subsystems.Flywheel;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
@TeleOp
public class kPTuner extends OpMode {
    Flywheel flywheel = Flywheel.getInstance();

    public double kV = flywheel.kV;
    public double kS = flywheel.kS;
    public double kP = 0.0;
    public double goalRPM = 1400;

    double[] increments = {
            0.000001,
            0.00001,
            0.0001,
            0.001,
            0.01
    };

    int incrementIndex = 2;

    @Override
    public void init() {
        flywheel.init(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed() && incrementIndex < 4) {
            incrementIndex++;
        } else if (gamepad1.dpadLeftWasPressed() && incrementIndex > 0) {
            incrementIndex--;
        }

        if (gamepad1.a) {
            goalRPM = 1400;
        } else if (gamepad1.b) {
            goalRPM = 800;
        }
        double currentStep = increments[incrementIndex];

        if (gamepad1.dpadUpWasPressed()) {
            kP += currentStep;
        }
        if (gamepad1.dpadDownWasPressed()) {
            kP -= currentStep;
        }

        double feedForward = (kV * goalRPM) + kS;
        double error = goalRPM - flywheel.getRPM();
        double feedBack = error * kP;
        flywheel.setMotorPower(feedForward + feedBack);

        telemetry.addData("Step", "%.6f", currentStep);
        telemetry.addData("kP", "%.6f", kP);
        telemetry.addData("Current error", error);
        telemetry.addData("RPM", flywheel.getRPM());
    }
}
