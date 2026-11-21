package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Wheels {
    public static double WHEELS_SLOW_MODE_PERCENT = 0.33; // makes our wheels 33% slower

    // private static final double LF_MULTIPLIER = 1334.3 / 1373.8;
    // private static final double RF_MULTIPLIER = 1334.3 / 1434;
    // private static final double LB_MULTIPLIER = 1334.3 / 1334.3; // 1
    // private static final double RB_MULTIPLIER = 1334.3 / 1439.3;
    private static final double LF_MULTIPLIER = 1;
    private static final double RF_MULTIPLIER = 1;
    private static final double LB_MULTIPLIER = 1;
    private static final double RB_MULTIPLIER = 1;

    HardwareMap hardwareMap; // hold the hardware map
    public DcMotor FLMotor, FRMotor, BRMotor, BLMotor; // set a motor for each wheel

    double[] speeds = new double[4]; // create a double to hold our 4 speeds.
    private double Drive, Strafe, Turn, Max;

    private double deadband(double value) // deadband function to prevent drift on the joysticks
    {
        return Math.abs(value) < 0.05 ? 0 : value; // limit it for a small value, preventing the motors always on.
    }

    public Wheels(HardwareMap hardwareMap) // create a connection to Wheels, taking in the hardware map
    {
        this.hardwareMap = hardwareMap; // set the hardware map of wheels to the local-global hardware map

        ///---------Define the motor names, classes ---------\\\

        FLMotor = this.hardwareMap.get(DcMotor.class, "LF"); // left-front
        FRMotor = this.hardwareMap.get(DcMotor.class, "RF"); // right-front
        BRMotor = this.hardwareMap.get(DcMotor.class, "RB"); // right-back
        BLMotor = this.hardwareMap.get(DcMotor.class, "LB"); // left-back

        // we don't care about motor pos, but we track for a bit more accuracy.
        FLMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FRMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BLMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BRMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // set the direction of the motors **May need to adjust**
        FLMotor.setDirection(DcMotor.Direction.FORWARD);
        FRMotor.setDirection(DcMotor.Direction.REVERSE);
        BRMotor.setDirection(DcMotor.Direction.REVERSE);
        BLMotor.setDirection(DcMotor.Direction.FORWARD);

        // add breaking, to keep some snappyness
        FLMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FRMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BLMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BRMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

    } // End of Wheels

    public void TeleOP_Drive(Gamepad Driving_Gamepad) // Take in the Gamepad that we use to drive (gamepad 1)
    {
        // do the math for the driving gamepad:
        // this will convert our stick directions to power for our motors.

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

        // Apply slow mode if right bumper is pressed, alongside tick normalization multipliers
        double slowFactor = Driving_Gamepad.right_bumper ? WHEELS_SLOW_MODE_PERCENT : 1.0;

        FLMotor.setPower(speeds[0] * LF_MULTIPLIER * slowFactor);
        FRMotor.setPower(speeds[1] * RF_MULTIPLIER * slowFactor);
        BLMotor.setPower(speeds[2] * LB_MULTIPLIER * slowFactor);
        BRMotor.setPower(speeds[3] * RB_MULTIPLIER * slowFactor);

    } // end of TeleOP_Drive

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("FrontLeftPower: ", FLMotor.getPower());
        telemetry.addData("FrontRightPower: ", FRMotor.getPower());
        telemetry.addData("BackLeftPower: ", BLMotor.getPower());
        telemetry.addData("BackRightPower: ", BRMotor.getPower());
    }

    public void driveRaw(double fl, double fr, double bl, double br) {
        // Also apply normalization multipliers to raw drive commands
        FLMotor.setPower(fl * LF_MULTIPLIER);
        FRMotor.setPower(fr * RF_MULTIPLIER);
        BLMotor.setPower(bl * LB_MULTIPLIER);
        BRMotor.setPower(br * RB_MULTIPLIER);
    }

    public void setMode(DcMotor.RunMode mode) {
        FLMotor.setMode(mode);
        FRMotor.setMode(mode);
        BLMotor.setMode(mode);
        BRMotor.setMode(mode);
    }

    public void stop() {
        FLMotor.setPower(0);
        FRMotor.setPower(0);
        BLMotor.setPower(0);
        BRMotor.setPower(0);
    }

} // end of Wheels