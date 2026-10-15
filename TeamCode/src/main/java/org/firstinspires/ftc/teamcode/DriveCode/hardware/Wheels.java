package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Wheels {
    public static double WHEELS_SLOW_MODE_PERCENT = 0.33; //makes our wheels 33% slower
    HardwareMap hardwareMap; //hold the hardware map
    private DcMotor FLMotor, FRMotor, BRMotor, BLMotor; //set a motor for each wheel

    double[] speeds = new double[4]; //create a double to hold our 4 speeds.
    private double Drive, Strafe, Turn, Max;

    private double deadband(double value) //deadband function to prevent drift on the joysticks
    {
        return Math.abs(value) < 0.05 ? 0 : value; //limit it for a small value, preventing the motors always on.
    }
    public Wheels(HardwareMap hardwareMap) //create a connection to Wheels, taking in the hardware map
    {
        this.hardwareMap = hardwareMap; //set the hardware map of wheels to the local-global hardware map

        ///---------Define the motor names, classes ---------\\\

        FLMotor = this.hardwareMap.get(DcMotor.class, "LF"); //left-front
        FRMotor = this.hardwareMap.get(DcMotor.class, "RF"); //right-front
        BRMotor = this.hardwareMap.get(DcMotor.class, "RB"); //right-back
        BLMotor = this.hardwareMap.get(DcMotor.class, "LB"); //left-back

        //we don't care about motor pos, but we track for a bit more accuracy.
        FLMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FRMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BLMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BRMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        //set the direction of the motors **May need to adjust**
        FLMotor.setDirection(DcMotor.Direction.FORWARD);
        FRMotor.setDirection(DcMotor.Direction.REVERSE);
        BRMotor.setDirection(DcMotor.Direction.REVERSE);
        BLMotor.setDirection(DcMotor.Direction.FORWARD);

        //add breaking, to keep some snappyness
        FLMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FRMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BLMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BRMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

    } // End of Wheels

    public void TeleOP_Drive(Gamepad Driving_Gamepad) //Take in the Gamepad that we use to drive (gamepad 1)
    {
        //do the math for the driving gamepad:
        //this will convert our stick directions to power for our motors.

        // ---------------------------------------------------------------

        Drive = deadband(Driving_Gamepad.left_stick_y);
        Strafe = deadband(Driving_Gamepad.left_stick_x);
        Turn = deadband(Driving_Gamepad.right_stick_x);

        speeds[0] = -Drive + Turn + Strafe;
        speeds[1] = -Drive - Turn - Strafe;
        speeds[2] = -Drive + Turn - Strafe;
        speeds[3] = -Drive - Turn + Strafe;

        Max = Math.abs(speeds[0]);
        for (int i = 1; i < speeds.length; ++i) {
            if (Max < Math.abs(speeds[i])) Max = Math.abs(speeds[i]);
        }

        if (Max > 1) {
            for (int i = 0; i < speeds.length; ++i) speeds[i] /= Max;
        }

        // ---------------------------------------------------------------

        //handle if right bumper (slow mode) is on
        if (Driving_Gamepad.right_bumper) {
            FLMotor.setPower(speeds[0] * WHEELS_SLOW_MODE_PERCENT);
            FRMotor.setPower(speeds[1] * WHEELS_SLOW_MODE_PERCENT);
            BLMotor.setPower(speeds[2] * WHEELS_SLOW_MODE_PERCENT);
            BRMotor.setPower(speeds[3] * WHEELS_SLOW_MODE_PERCENT);
        } else { //if no slowmode, drive normally
            FLMotor.setPower(speeds[0]);
            FRMotor.setPower(speeds[1]);
            BLMotor.setPower(speeds[2]);
            BRMotor.setPower(speeds[3]);
        }
    } //end of TeleOP_Drive

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("FrontLeftPower: ", FLMotor.getPower());
        telemetry.addData("FrontRightPower: ", FRMotor.getPower());
        telemetry.addData("BackLeftPower: ", BLMotor.getPower());
        telemetry.addData("BackRightPower: ", BRMotor.getPower());
    }

} // end of Wheels