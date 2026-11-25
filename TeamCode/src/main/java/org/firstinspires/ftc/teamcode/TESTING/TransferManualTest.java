package org.firstinspires.ftc.teamcode.TESTING;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;


// Motor named "LF"  runs at a speed level from -10 to 10.
// R2 (right trigger) press = one level faster forward (or less backward).
// R1 (right bumper)  press = one level faster backward (or less forward).
// Starts at 0 so nothing moves until you press R1 or R2.

@Disabled
@TeleOp(name = "Transfer Manual Test (R1/R2 speed)", group = "Transfer")
public class TransferManualTest extends LinearOpMode {
    /** Highest speed level in either direction. Level 10 is the full power-forward at least vice versa for backward. */
    public static int MAX_LEVEL = 10;

    /** How far R2 must be pulled (0.0 to 1.0) before it counts as pressed. */
    public static double TRIGGER_THRESHOLD = 0.1;

    public static boolean MOTOR_REVERSED = false;

    @Override
    public void runOpMode() {
        DcMotor transfer = hardwareMap.get(DcMotor.class, "LF");
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setDirection(MOTOR_REVERSED
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);

        telemetry.addLine("R2 = forward faster, R1 = backward faster. 0 = stop.");
        telemetry.update();

        waitForStart();

        int level = 0;
        boolean prevR2 = false;
        boolean prevR1 = false;

        while (opModeIsActive()) {
            boolean r2 = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            boolean r1 = gamepad1.right_bumper;

            // Only step on the moment the button goes down, not every loop it is held.
            if (r2 && !prevR2) level = Math.min(MAX_LEVEL, level + 1);
            if (r1 && !prevR1) level = Math.max(-MAX_LEVEL, level - 1);
            prevR2 = r2;
            prevR1 = r1;

            double power = (double) level / MAX_LEVEL;
            transfer.setPower(power);

            telemetry.addData("Direction", level > 0 ? "FORWARD" : level < 0 ? "BACKWARD" : "STOPPED");
            telemetry.addData("Level", "%d / %d", level, MAX_LEVEL);
            telemetry.addData("Power", "%.1f", power);
            telemetry.update();
        }

        transfer.setPower(0);
    }
}
