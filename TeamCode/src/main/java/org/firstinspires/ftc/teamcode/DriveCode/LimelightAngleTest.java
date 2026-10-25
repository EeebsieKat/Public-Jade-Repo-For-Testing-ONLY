package org.firstinspires.ftc.teamcode.DriveCode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.DriveCode.subsystems.IndicatorLights;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;

@TeleOp(name = "Limelight Angle Test", group = "Test")
public class LimelightAngleTest extends OpMode {
    private LimelightTagReader tagReader;
    private IndicatorLights lights;

    @Override
    public void init() {
        tagReader = new LimelightTagReader(hardwareMap, "awesome_sauce_apriltags");
        lights = new IndicatorLights(hardwareMap, "indicator_left", "indicator_right");
        lights.setAlignment(LimelightTagReader.Alignment.NO_TARGET_OR_BAD);
        tagReader.start();
    }

    @Override
    public void init_loop() {
        lights.setAlignment(tagReader.getAlignment());
        telemetry.addData("Tags visible", tagReader.getVisibleTagCount());
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.a) {
            lights.setRaw(IndicatorLights.POS_RED);
            telemetry.addData("Forced", "RED held");
            telemetry.update();
            return;
        }

        LimelightTagReader.Alignment alignment = tagReader.getAlignment();
        lights.setAlignment(alignment);

        telemetry.addData("Alignment", alignment);
        telemetry.addData("Tags visible", tagReader.getVisibleTagCount());
        tagReader.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        lights.off();
        tagReader.stop();
    }
}