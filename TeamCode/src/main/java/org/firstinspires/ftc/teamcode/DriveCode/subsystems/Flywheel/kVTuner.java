package org.firstinspires.ftc.teamcode.DriveCode.subsystems.Flywheel;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
@TeleOp
public class kVTuner extends OpMode {
    Flywheel flywheel = Flywheel.getInstance();

    public double kV = 0.0002;
    public double kS = flywheel.kS;
    public double goalRPM = 1400;

    double[] increments = {
            0.000001,
            0.00001,
            0.0001,
            0.001,
            0.01
    };

    int incrementIndex = 4;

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

        double currentStep = increments[incrementIndex];

        if (gamepad1.dpadUpWasPressed()) {
            kV += currentStep;
        }
        if (gamepad1.dpadDownWasPressed()) {
            kV -= currentStep;
        }

        double power = (kV * goalRPM) + kS;
        flywheel.setMotorPower(power);

        telemetry.addData("Step", "%.6f", currentStep);
        telemetry.addData("kV", "%.6f", kV);
        telemetry.addData("RPM", flywheel.getRPM());
        telemetry.addData("Ticks per second", flywheel.getTicksPerSec());
    }
}
