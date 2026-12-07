package org.firstinspires.ftc.teamcode.TESTING;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DriveCode.subsystems.IndicatorLightsPrism;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;
import org.firstinspires.ftc.teamcode.RobotConstants;

@Disabled
@TeleOp(name = "Limelight Angle Test Prism", group = "Test")
public class LimelightAngleTestPrism extends OpMode {
    private LimelightTagReader tagReader;
    private IndicatorLightsPrism lights;

    ElapsedTime runtime = new ElapsedTime();

    @Override
    public void init() {
        tagReader = new LimelightTagReader(hardwareMap, RobotConstants.TeleopConstants.TAG_READER_NAME);
        lights = new IndicatorLightsPrism(hardwareMap, RobotConstants.TeleopConstants.INDICATOR_LIGHTS_NAME);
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
            lights.setRaw(RobotConstants.IndicatorLightsConstants.POS_RED);
            telemetry.addData("Forced", "RED held");
            telemetry.update();
            return;
        }
        if (gamepad1.b) {
            lights.partyMode(runtime.seconds());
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
        tagReader.stop();
    }
}