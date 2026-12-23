package org.firstinspires.ftc.teamcode.DriveCode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.IntakeTransfer;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.PollenArms;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.ShooterPSV;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.FieldAlign;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.IndicatorLightsPrism;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;
import org.firstinspires.ftc.teamcode.RobotConstants;

@Config
@TeleOp(name = "Teleop Main PSV", group = "1")
public class teleopMainPSV extends LinearOpMode {
    public static boolean SET_START_POSE = true;
    public static double START_X_IN = -62;
    public static double START_Y_IN = 62;
    public static double START_HEADING_DEG = -90;

    Wheels wheels;
    IntakeTransfer intakeTransfer;
    ShooterPSV shooter;
    PollenArms pollenArms;
    private LimelightTagReader tagReader;
    private IndicatorLightsPrism lights;
    private FieldAlign align;

    private boolean isReverseIntakeActive = false;
    private final ElapsedTime reverseIntakeTimer = new ElapsedTime();

    private boolean lastAlignButton = false;

    ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {
        wheels = new Wheels(hardwareMap);
        intakeTransfer = new IntakeTransfer(hardwareMap);
        shooter = new ShooterPSV(hardwareMap);
        pollenArms = new PollenArms(hardwareMap);

        tagReader = new LimelightTagReader(hardwareMap, RobotConstants.TeleopConstants.TAG_READER_NAME);
        lights = new IndicatorLightsPrism(hardwareMap, RobotConstants.TeleopConstants.INDICATOR_LIGHTS_NAME);
        align = new FieldAlign();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        wheels.stop();
        intakeTransfer.setPower(0.0);
        shooter.stopMotors();

        waitForStart();

        // Initialize lights to locked
        lights.setAlignment(LimelightTagReader.Alignment.LOCKED);
        tagReader.start();

        if (SET_START_POSE) {
            wheels.setPose(new Pose2d(START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG)));
        }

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

            boolean alignPressed = gamepad1.dpad_up && !lastAlignButton;
            if (alignPressed) {
                if (align.isActive()) {
                    align.cancel();
                } else {
                    align.requestAlign(wheels);
                }
            }
            lastAlignButton = gamepad1.dpad_up;

            // --- Drive: align controller OR normal driver control ---
            // Never call both in the same loop; each updates odometry itself.
            if (align.isActive()) {
                align.update(gamepad1, wheels, tagReader);
            } else {
                wheels.TeleOP_Drive(gamepad1);
            }

            if (!isReverseIntakeActive) {
                intakeTransfer.update(gamepad2, false);
            }
            shooter.update(gamepad2);
            pollenArms.update(gamepad2);

            wheels.display_telemetry(telemetry);
            intakeTransfer.display_telemetry(telemetry);
            shooter.display_telemetry(telemetry);
            pollenArms.display_telemetry(telemetry);
            align.addTelemetry(telemetry);   // shows phase/target/error while aligning
            telemetry.addData("Tags visible", tagReader.getVisibleTagCount());
            tagReader.addTelemetry(telemetry);
            telemetry.update();
        }

        if (align.isActive()) {
            align.cancel();
        }
        if (tagReader != null) {
            tagReader.stop();
        }
    }
}