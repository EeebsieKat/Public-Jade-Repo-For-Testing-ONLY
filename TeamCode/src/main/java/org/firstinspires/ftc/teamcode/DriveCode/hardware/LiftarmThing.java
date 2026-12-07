package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;

public class LiftarmThing {

    HardwareMap hardwareMap;
    private CRServo leftservo;
    private CRServo rightservo;
    private DigitalChannel forwardLimit;
    private DigitalChannel reverseLimit;

    private boolean isMoving = false;
    private boolean currentDirectionForward = true;
    private boolean prevButton = false;

    public LiftarmThing(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        leftservo = hardwareMap.get(CRServo.class, "leftarmservo");
        rightservo = hardwareMap.get(CRServo.class, "rightarmservo");
        forwardLimit = hardwareMap.get(DigitalChannel.class, "upLimit");
        reverseLimit = hardwareMap.get(DigitalChannel.class, "downLimit");

        forwardLimit.setMode(DigitalChannel.Mode.INPUT);
        reverseLimit.setMode(DigitalChannel.Mode.INPUT);

        stop();
    }

    public void update(Gamepad gamepad) {
        boolean currentButton = gamepad.dpad_up;

        if (currentButton && !prevButton) {
            if (!isMoving) {
                start();
            } else {
                currentDirectionForward = !currentDirectionForward;
                start();
            }
        }
        prevButton = currentButton;

        if (isMoving) {
            boolean fwdPressed = !forwardLimit.getState();
            boolean revPressed = !reverseLimit.getState();

            if (RobotConstants.LiftarmConstants.INVERT_LIMITS) {
                boolean tmp = fwdPressed; fwdPressed = revPressed; revPressed = tmp;
            }

            if (currentDirectionForward && fwdPressed) {
                stop();
                currentDirectionForward = false;
            } else if (!currentDirectionForward && revPressed) {
                stop();
                currentDirectionForward = true;
            }
        }
    }

    private void start() {
        isMoving = true;
        double power = currentDirectionForward ? RobotConstants.LiftarmConstants.SERVO_POWER : -RobotConstants.LiftarmConstants.SERVO_POWER;
        if (RobotConstants.LiftarmConstants.INVERT_SERVO) power = -power;
        leftservo.setPower(power);
        rightservo.setPower(power);
    }

    private void stop() {
        isMoving = false;
        leftservo.setPower(0.0);
        rightservo.setPower(0.0);
    }

    public void display_telemetry(Telemetry telemetry) {
        String state = isMoving ? (currentDirectionForward ? "FWD" : "REV") : "STOPPED";
        telemetry.addData("Servo State", state);
        telemetry.addData("Queued Dir", currentDirectionForward ? "FWD" : "REV");
        telemetry.addData("Fwd Limit", !forwardLimit.getState() ? "PRESSED" : "open");
        telemetry.addData("Rev Limit", !reverseLimit.getState() ? "PRESSED" : "open");
        telemetry.addData("Left Servo Power", "%.2f", leftservo.getPower());
        telemetry.addData("Right Servo Power", "%.2f", rightservo.getPower());
    }
}