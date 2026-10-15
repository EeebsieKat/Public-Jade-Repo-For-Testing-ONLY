package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.MecanumDrive;

public class Turret {

    public Turret(Servo servo) {
        this.servo = servo;
    }

    public enum Mode {MANUAL, HOLD_ANGLE, TRACK};
    
    public static double
    private final Servo servo;

    public void realign(Limelight3A limelight, MecanumDrive drive) {
        limelight.
    }
}
