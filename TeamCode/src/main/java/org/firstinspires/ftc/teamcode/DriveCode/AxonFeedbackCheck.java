package org.firstinspires.ftc.teamcode.DriveCode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.DriveCode.subsystems.AxonAngleSource;

import java.util.Set;

@TeleOp(name = "Axon Feedback Check", group = "Test")
public class AxonFeedbackCheck extends OpMode {

    // Hardware map names - change these to match your robot config
    private static final String SERVO_NAME = "servo";
    private static final String FEEDBACK_NAME = "encoder";

    private static final double START_POWER = 0.15;
    private static final double MIN_TEST_POWER = 0.05;
    private static final double MAX_TEST_POWER = 0.5;
    private static final double POWER_STEP = 0.05;

    // Spin is cut past this angle (in turret degrees) so you don't drive into the end stop.
    // Hold right bumper to override.
    private static final double LIMIT_DEG = 150.0;

    private CRServo servo;
    private AxonAngleSource angleSource;

    private double testPower = START_POWER;
    private double angleRad = 0.0;
    private double minVoltage = Double.MAX_VALUE;
    private double maxVoltage = -Double.MAX_VALUE;

    private boolean prevStart, prevX, prevDpadUp, prevDpadDown;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        servo = hardwareMap.get(CRServo.class, SERVO_NAME);
        angleSource = new AxonAngleSource(hardwareMap.get(AnalogInput.class, FEEDBACK_NAME));
        servo.setPower(0.0);
    }

    @Override
    public void init_loop() {
        handleZeroAndReset();
        readFeedback();

        telemetry.addLine("Centre the turret, then press gamepad START to zero (also zeroes on OpMode start)");
        telemetry.addLine("Hold A = spin +, hold B = spin -");
        telemetry.addLine("Dpad up/down = spin power, X = reset min/max voltage");
        telemetry.addLine("Hold RB = ignore the angle limit");
        telemetry.addLine();
        sendTelemetry();

        prevStart = gamepad1.start;
        prevX = gamepad1.x;
        prevDpadUp = gamepad1.dpad_up;
        prevDpadDown = gamepad1.dpad_down;
    }

    @Override
    public void start() {
        angleSource.zero();
        angleRad = 0.0;
        resetMinMax();
    }

    @Override
    public void loop() {
        handleZeroAndReset();
        handlePowerAdjust();
        readFeedback();
        driveServo();

        sendTelemetry();

        prevStart = gamepad1.start;
        prevX = gamepad1.x;
        prevDpadUp = gamepad1.dpad_up;
        prevDpadDown = gamepad1.dpad_down;
    }

    @Override
    public void stop() {
        servo.setPower(0.0);
    }

    // ---------------------------------------------------------------- LOGIC

    private void handleZeroAndReset() {
        if (gamepad1.start && !prevStart) {
            angleSource.zero();
            angleRad = 0.0;
        }
        if (gamepad1.x && !prevX) {
            resetMinMax();
        }
    }

    private void handlePowerAdjust() {
        if (gamepad1.dpad_up && !prevDpadUp) {
            testPower = Math.min(MAX_TEST_POWER, testPower + POWER_STEP);
        }
        if (gamepad1.dpad_down && !prevDpadDown) {
            testPower = Math.max(MIN_TEST_POWER, testPower - POWER_STEP);
        }
    }

    // getAngleRads() updates the unwrap state, so call it once per loop only
    private void readFeedback() {
        angleRad = angleSource.getAngleRads();

        double v = angleSource.getVoltage();
        minVoltage = Math.min(minVoltage, v);
        maxVoltage = Math.max(maxVoltage, v);
    }

    private void driveServo() {
        double power = 0.0;
        if (gamepad1.a) power = testPower;
        if (gamepad1.b) power = -testPower;

        boolean overridden = gamepad1.right_bumper;
        double angleDeg = Math.toDegrees(angleRad);

        // Assumes + power increases the measured angle. If it doesn't, the limit cuts the wrong direction,
        // so check the sign first (see telemetry notes).
        if (!overridden) {
            if (angleDeg >= LIMIT_DEG && power > 0) power = 0.0;
            if (angleDeg <= -LIMIT_DEG && power < 0) power = 0.0;
        }

        servo.setPower(power);
    }

    private void resetMinMax() {
        minVoltage = Double.MAX_VALUE;
        maxVoltage = -Double.MAX_VALUE;
    }

    // ------------------------------------------------------------ TELEMETRY

    private void sendTelemetry() {
        double v = angleSource.getVoltage();

        telemetry.addData("Feedback voltage", "%.3f V", v);
        telemetry.addData("Raw servo angle (deg)", "%.1f", v / AxonAngleSource.MAX_VOLTAGE * 360.0);
        telemetry.addData("Voltage min / max", "%.3f / %.3f",
                minVoltage == Double.MAX_VALUE ? 0.0 : minVoltage,
                maxVoltage == -Double.MAX_VALUE ? 0.0 : maxVoltage);
        telemetry.addData("Unwrapped turret angle (deg)", "%.1f", Math.toDegrees(angleRad));
        telemetry.addData("Spin power", "%.2f", testPower);
        telemetry.addLine();

        telemetry.addLine("All analog inputs in the config:");
        for (AnalogInput input : hardwareMap.getAll(AnalogInput.class)) {
            Set<String> names = hardwareMap.getNamesOf(input);
            telemetry.addData(names.toString(), "%.3f V", input.getVoltage());
        }

        telemetry.update();
    }
}