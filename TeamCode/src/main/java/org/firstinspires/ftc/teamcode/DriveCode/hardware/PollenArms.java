package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;

public class PollenArms {
    HardwareMap hardwareMap;
    private ServoImplEx leftArm;
    private ServoImplEx rightArm;

    private boolean armsUp = true;
    private boolean relaxed = false;
    private final ElapsedTime moveTimer = new ElapsedTime();

    public PollenArms(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        leftArm = this.hardwareMap.get(ServoImplEx.class, "leftarm");
        rightArm = this.hardwareMap.get(ServoImplEx.class, "rightarm");
    }

    public void update(Gamepad gamepad) {
        boolean holdDown = gamepad.dpad_down;
        if (holdDown && armsUp) {
            down();          // button just pressed
        } else if (!holdDown && !armsUp) {
            up();            // button let go: back to the resting position
        }

        // Arms DOWN long enough: switch servo power off so they rest without buzzing.
        double relaxSec = RobotConstants.PollenArmConstants.DOWN_RELAX_SEC;
        if (!armsUp && !relaxed && relaxSec >= 0 && moveTimer.seconds() >= relaxSec) {
            leftArm.setPwmDisable();
            rightArm.setPwmDisable();
            relaxed = true;
        }
    }

    public void up() {
        armsUp = true;
        relaxed = false;
        moveTimer.reset();

        leftArm.setPosition(RobotConstants.PollenArmConstants.LEFT_UP);
        rightArm.setPosition(RobotConstants.PollenArmConstants.RIGHT_UP);
        leftArm.setPwmEnable();
        rightArm.setPwmEnable();
    }

    public void down() {
        armsUp = false;
        relaxed = false;
        moveTimer.reset();
        leftArm.setPosition(RobotConstants.PollenArmConstants.LEFT_DOWN);
        rightArm.setPosition(RobotConstants.PollenArmConstants.RIGHT_DOWN);
        leftArm.setPwmEnable();
        rightArm.setPwmEnable();
    }

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Pollen Arms", (armsUp ? "UP" : "DOWN") + (relaxed ? " (resting, power off)" : ""));
        telemetry.addData("Arm Positions", "left %.3f, right %.3f", leftArm.getPosition(), rightArm.getPosition());
    }
}