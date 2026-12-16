package org.firstinspires.ftc.teamcode.DriveCode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.PollenArms;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.ShooterPSV;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.IndicatorLightsPrism;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;
import org.firstinspires.ftc.teamcode.RobotConstants;

@Config
@TeleOp(name = "Teleop Main PSV", group = "1")
public class teleopMainPSV extends LinearOpMode {

    Wheels wheels;
    IntakeTransfer intakeTransfer;
    ShooterPSV shooter;
    PollenArms pollenArms;
    private LimelightTagReader tagReader;
    private IndicatorLightsPrism lights;

    private boolean isReverseIntakeActive = false;
    private final ElapsedTime reverseIntakeTimer = new ElapsedTime();

    ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {
        wheels = new Wheels(hardwareMap);
        intakeTransfer = new IntakeTransfer(hardwareMap);
        shooter = new ShooterPSV(hardwareMap);
        pollenArms = new PollenArms(hardwareMap);

        tagReader = new LimelightTagReader(hardwareMap, RobotConstants.TeleopConstants.TAG_READER_NAME);
        lights = new IndicatorLightsPrism(hardwareMap, RobotConstants.TeleopConstants.INDICATOR_LIGHTS_NAME);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        wheels.stop();
        intakeTransfer.setPower(0.0);
        shooter.stopMotors();

        waitForStart();

        // Initialize lights to locked
        lights.setAlignment(LimelightTagReader.Alignment.LOCKED);
        tagReader.start();

        runtime.reset();

        while (opModeIsActive()) {
            // Reverse intake timing check if triggered
            if (isReverseIntakeActive && reverseIntakeTimer.seconds() >= RobotConstants.TeleopConstants.REVERSE_INTAKE_DURATION_SEC) {
                intakeTransfer.setPower(0.0);
                isReverseIntakeActive = false;
            }

            shooter.rampuppower(false);

            // Manage indicator lights based on alignment
            LimelightTagReader.Alignment alignment = tagReader.getAlignment();
            lights.setAlignment(alignment);

            telemetry.addData("Alignment", alignment);

            wheels.TeleOP_Drive(gamepad1);
            if (!isReverseIntakeActive) {
                intakeTransfer.update(gamepad2, false);
            }
            shooter.update(gamepad2);
            pollenArms.update(gamepad2);

            wheels.display_telemetry(telemetry);
            intakeTransfer.display_telemetry(telemetry);
            shooter.display_telemetry(telemetry);
            pollenArms.display_telemetry(telemetry);
            telemetry.addData("Tags visible", tagReader.getVisibleTagCount());
            tagReader.addTelemetry(telemetry);
            telemetry.update();
        }

        if (tagReader != null) {
            tagReader.stop();
        }
    }
}