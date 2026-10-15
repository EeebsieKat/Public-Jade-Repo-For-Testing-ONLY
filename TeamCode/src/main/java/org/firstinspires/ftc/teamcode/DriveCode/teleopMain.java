package org.firstinspires.ftc.teamcode.DriveCode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;

import java.util.List;


@TeleOp(name = "Teleop Main")
public class teleopMain extends OpMode {
    //load gamepads
    Gamepad DriveGamePad = new Gamepad();
    //load the wheels
    Wheels wheels;
    @Override
    public void init() {
        //DO NOT RUN ANY MOTORS
        //But good to init hardware
        wheels = new Wheels(hardwareMap); //load and send the hardware map, so we can load our wheel motors

        //remove the saved data automatically (so things like encoder pos we are done with), will save speed.
        List<LynxModule> allhubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allhubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

    } // End of INIT

    @Override
    public void loop() {
        //update gamepads:
        DriveGamePad.copy(gamepad1);

        wheels.TeleOP_Drive(DriveGamePad); //load the wheels, and set the drivepad to drive

        wheels.display_telemetry(telemetry);

        telemetry.update();
    }
}
