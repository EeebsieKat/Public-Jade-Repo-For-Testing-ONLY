package org.firstinspires.ftc.teamcode.DriveCode.subsystems.Flywheel;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
@TeleOp
public class kSTuner extends OpMode {
    Flywheel flywheel = Flywheel.getInstance();

    public double kS = 0;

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
            kS += currentStep;
        }
        if (gamepad1.dpadDownWasPressed()) {
            kS -= currentStep;
        }

        flywheel.setMotorPower(kS);

        telemetry.addData("Step", "%.6f", currentStep);
        telemetry.addData("kS", "%.6f", kS);
        telemetry.addData("RPM", flywheel.getRPM());
        telemetry.addData("Ticks per second", flywheel.getTicksPerSec());
    }
}
