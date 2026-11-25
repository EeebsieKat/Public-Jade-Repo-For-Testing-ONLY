package org.firstinspires.ftc.teamcode.TESTING;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Disabled
@TeleOp(name = "Wheel Speed Test", group = "Test")
public class WheelSpeedTest extends LinearOpMode {
    private static final double TEST_POWER = 0.5;
    private static final long SPIN_UP_MS = 1500;
    private static final long SAMPLE_MS = 2000;

    @Override
    public void runOpMode() {
        String[] names = {"LF", "RF", "LB", "RB"};
        DcMotorEx[] motors = new DcMotorEx[4];
        double[] velocity = new double[4];
        double[] current = new double[4];

        for (int i = 0; i < 4; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, names[i]);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        // Same directions as Wheels.java
        motors[0].setDirection(DcMotor.Direction.FORWARD); // LF
        motors[1].setDirection(DcMotor.Direction.REVERSE); // RF
        motors[2].setDirection(DcMotor.Direction.FORWARD); // LB
        motors[3].setDirection(DcMotor.Direction.REVERSE); // RB

        telemetry.addLine("ROBOT ON BLOCKS. Press START to test each wheel in turn.");
        telemetry.update();
        waitForStart();

        for (int i = 0; i < 4 && opModeIsActive(); i++) {
            motors[i].setPower(TEST_POWER);
            sleep(SPIN_UP_MS);

            double velSum = 0;
            double curSum = 0;
            int samples = 0;
            long end = System.currentTimeMillis() + SAMPLE_MS;
            while (opModeIsActive() && System.currentTimeMillis() < end) {
                velSum += Math.abs(motors[i].getVelocity());
                curSum += motors[i].getCurrent(CurrentUnit.AMPS);
                samples++;
                sleep(20);
            }
            motors[i].setPower(0);

            if (samples > 0) {
                velocity[i] = velSum / samples;
                current[i] = curSum / samples;
            }
            sleep(500);
        }

        while (opModeIsActive()) {
            for (int i = 0; i < 4; i++) {
                telemetry.addData(names[i], "%.0f ticks/s   %.2f A", velocity[i], current[i]);
            }
            telemetry.update();
        }
    }
}