package org.firstinspires.ftc.teamcode.DriveCode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.DriveCode.subsystems.AxonAngleSource;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.Turret;

@TeleOp(name = "Turret Test", group = "Test")
public class TurretTestTeleOp extends OpMode {

    // Hardware map names
    private static final String SERVO_NAME = "servo";
    private static final String FEEDBACK_NAME = "encoder";
    private static final String LIMELIGHT_NAME = "limelight";
    private static final int APRILTAG_PIPELINE = 0;

    private static final double HOLD_STEP_RAD = Math.toRadians(10);

    private Turret turret;
    private AxonAngleSource angleSource;
    private Limelight3A limelight;

    private double holdAngleRad = 0.0;

    private boolean prevA, prevB, prevX, prevY;
    private boolean prevDpadLeft, prevDpadRight, prevDpadUp, prevDpadDown;
    private boolean prevLeftBumper, prevRightBumper, prevRightStick, prevBack, prevStart;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        CRServo servo = hardwareMap.get(CRServo.class, SERVO_NAME);
        AnalogInput feedback = hardwareMap.get(AnalogInput.class, FEEDBACK_NAME);
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(APRILTAG_PIPELINE);

        angleSource = new AxonAngleSource(feedback);

        turret = new Turret(servo, limelight);
        turret.setAngleSource(angleSource);
        turret.setAlliance(true);
        turret.init(false);
    }

    @Override
    public void init_loop() {
        handleZero();

        telemetry.addLine("Center the turret by hand, then press START to zero the angle");
        telemetry.addData("Feedback voltage", "%.3f", angleSource.getVoltage());
        telemetry.addData("Turret angle (deg)", "%.1f", Math.toDegrees(turret.getAngleRads()));
        telemetry.addLine();
        telemetry.addLine("A=Track  B=Hold  X=Manual  Y=Center");
        telemetry.addLine("Dpad L/R=Nudge hold  Dpad U/D=Cell 0/1");
        telemetry.addLine("LB=Red  RB=Blue  RStick click=Flip cell");
        telemetry.addLine("Back=Freeze  Start=Zero  Left stick X=Manual power");
        telemetry.update();

        prevStart = gamepad1.start;
    }

    @Override
    public void start() {
        turret.start();
    }

    @Override
    public void loop() {
        handleZero();
        handleModeButtons();
        handleHoldNudge();
        handleAllianceAndCell();
        handleManualStick();

        turret.UpdateTurretPos();

        updateButtonHistory();
        sendTelemetry();
    }

    @Override
    public void stop() {
        turret.stop();
    }


    private void handleZero() {
        if (gamepad1.start && !prevStart) {
            angleSource.zero();
            turret.zeroHere();
            holdAngleRad = 0.0;
        }
    }

    private void handleModeButtons() {
        if (gamepad1.a && !prevA) {
            turret.setModeTrack();
        }
        if (gamepad1.b && !prevB) {
            turret.setModeHold(holdAngleRad);
        }
        if (gamepad1.x && !prevX) {
            turret.setModeManual(0.0);
        }
        if (gamepad1.y && !prevY) {
            holdAngleRad = 0.0;
            turret.setModeHold(holdAngleRad);
        }
        if (gamepad1.back && !prevBack) {
            turret.freeze();
            holdAngleRad = turret.getAngleRads();
        }
    }

    private void handleHoldNudge() {
        boolean changed = false;

        if (gamepad1.dpad_left && !prevDpadLeft) {
            holdAngleRad += HOLD_STEP_RAD;
            changed = true;
        }
        if (gamepad1.dpad_right && !prevDpadRight) {
            holdAngleRad -= HOLD_STEP_RAD;
            changed = true;
        }

        if (changed && turret.mode == Turret.Mode.HOLD_ANGLE) {
            turret.setModeHold(holdAngleRad);
        }
    }

    private void handleAllianceAndCell() {
        if (gamepad1.left_bumper && !prevLeftBumper) {
            turret.setAlliance(true);
        }
        if (gamepad1.right_bumper && !prevRightBumper) {
            turret.setAlliance(false);
        }
        if (gamepad1.dpad_up && !prevDpadUp) {
            turret.selectCell(0);
        }
        if (gamepad1.dpad_down && !prevDpadDown) {
            turret.selectCell(1);
        }
        if (gamepad1.right_stick_button && !prevRightStick) {
            turret.flipCell();
        }
    }

    private void handleManualStick() {
        if (turret.mode == Turret.Mode.MANUAL) {
            turret.setModeManual(-gamepad1.left_stick_x);
        }
    }

    private void updateButtonHistory() {
        prevA = gamepad1.a;
        prevB = gamepad1.b;
        prevX = gamepad1.x;
        prevY = gamepad1.y;
        prevDpadLeft = gamepad1.dpad_left;
        prevDpadRight = gamepad1.dpad_right;
        prevDpadUp = gamepad1.dpad_up;
        prevDpadDown = gamepad1.dpad_down;
        prevLeftBumper = gamepad1.left_bumper;
        prevRightBumper = gamepad1.right_bumper;
        prevRightStick = gamepad1.right_stick_button;
        prevBack = gamepad1.back;
        prevStart = gamepad1.start;
    }


    private void sendTelemetry() {
        telemetry.addData("Mode", turret.mode);
        telemetry.addData("Alliance", turret.RedOrBlueSide ? "RED" : "BLUE");
        telemetry.addData("Selected cell", turret.getSelectedCellIndex());
        telemetry.addLine();

        telemetry.addData("Real feedback", turret.hasRealFeedback());
        telemetry.addData("Feedback voltage", "%.3f", angleSource.getVoltage());
        telemetry.addData("Actual angle (deg)", "%.1f", Math.toDegrees(turret.getAngleRads()));
        telemetry.addData("Setpoint (deg)", "%.1f", Math.toDegrees(turret.getSetpointRads()));
        telemetry.addData("Target (deg)", "%.1f", Math.toDegrees(turret.targetAngleRads));
        telemetry.addData("Hold angle (deg)", "%.1f", Math.toDegrees(holdAngleRad));
        telemetry.addData("Servo power", "%.2f", turret.getLastPower());
        telemetry.addLine();

        telemetry.addData("Target visible", turret.targetVisible);
        telemetry.addData("Locked on", turret.isLockedOn());
        telemetry.addData("Distance to target (in)", "%.1f", turret.distanceToTargetIn);

        if (turret.lastKnownTargetPos != null) {
            telemetry.addData("Last tag pos (X,Y,Z)", "%.1f, %.1f, %.1f",
                    turret.lastKnownTargetPos.X,
                    turret.lastKnownTargetPos.Y,
                    turret.lastKnownTargetPos.Z);
        }

        telemetry.update();
    }
}