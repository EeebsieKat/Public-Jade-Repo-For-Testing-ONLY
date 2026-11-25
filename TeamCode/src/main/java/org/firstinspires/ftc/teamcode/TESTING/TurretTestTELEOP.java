package org.firstinspires.ftc.teamcode.TESTING;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.DriveCode.subsystems.Turret;

@Disabled
@TeleOp(name = "Turret Test TELEOP", group = "Test")
public class TurretTestTELEOP extends LinearOpMode {

    private static final double STEP_FINE = 1.0;
    private static final double STEP_COARSE = 10.0;

    private Turret turret;

    // Gamepad
    private boolean prevUp, prevDown, prevLeft, prevRight, prevA, prevB, prevY, prevX, prevBack;

    @Override
    public void runOpMode() {
        turret = new Turret(hardwareMap);

        telemetry.addLine("Turret zeroed at current position.");
        telemetry.addLine("Back: toggle MANUAL / HOLD_ANGLE");
        telemetry.addLine("MANUAL: bumpers drive the turret");
        telemetry.addLine("HOLD_ANGLE: DPad U/D: +/-" + STEP_COARSE + "  L/R: -/+" + STEP_FINE);
        telemetry.addLine("A: return to 0   B: 90   Y: -90   X: re-zero here");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            handleGamepadInput();
            turret.update();

            turret.addTelemetry(telemetry);
            telemetry.update();
        }

        turret.stop();
    }

    private void handleGamepadInput() {
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean a = gamepad1.a;
        boolean b = gamepad1.b;
        boolean y = gamepad1.y;
        boolean x = gamepad1.x;
        boolean back = gamepad1.back;

        double manual = (gamepad1.right_bumper ? 1.0 : 0.0) - (gamepad1.left_bumper ? 1.0 : 0.0);
        turret.setManualInput(manual);

        if (back && !prevBack) turret.toggleMode();

        if (turret.getMode() == Turret.Mode.HOLD_ANGLE) {
            if (up && !prevUp) turret.adjustTargetAngle(STEP_COARSE);
            if (down && !prevDown) turret.adjustTargetAngle(-STEP_COARSE);
            if (right && !prevRight) turret.adjustTargetAngle(STEP_FINE);
            if (left && !prevLeft) turret.adjustTargetAngle(-STEP_FINE);
            if (b && !prevB) turret.setTargetAngle(90.0);
            if (y && !prevY) turret.setTargetAngle(-90.0);
        }

        if (a && !prevA) turret.returnToZero();

        if (x && !prevX) turret.zero();

        prevUp = up;
        prevDown = down;
        prevLeft = left;
        prevRight = right;
        prevA = a;
        prevB = b;
        prevY = y;
        prevX = x;
        prevBack = back;
    }
}