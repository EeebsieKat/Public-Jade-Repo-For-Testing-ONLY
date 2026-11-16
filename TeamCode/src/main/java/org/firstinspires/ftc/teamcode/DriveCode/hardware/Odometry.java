package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Config
public class Odometry {
    public static double X_OFFSET = 106.0; // mm from center of rotation
    public static double Y_OFFSET = 150.0; // mm from center of rotation

    HardwareMap hardwareMap;
    private GoBildaPinpointDriver odo;

    private double currentX = 0.0;
    private double currentY = 0.0;
    private double currentHeading = 0.0;

    public Odometry(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        odo = this.hardwareMap.get(GoBildaPinpointDriver.class, "odo");

        odo.setOffsets(X_OFFSET, Y_OFFSET, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);

        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        odo.resetPosAndIMU();
    }

    public void update(Gamepad gamepad) {
        odo.update();

        if (gamepad != null && gamepad.start) {
            odo.resetPosAndIMU();
        }

        Pose2D pos = odo.getPosition();
        if (pos != null) {
            currentX = pos.getX(DistanceUnit.INCH);
            currentY = pos.getY(DistanceUnit.INCH);
            currentHeading = pos.getHeading(AngleUnit.DEGREES);
        }
    }

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Odometry Status", odo.getDeviceStatus());
        telemetry.addData("X Position (in)", "%.2f", currentX);
        telemetry.addData("Y Position (in)", "%.2f", currentY);
        telemetry.addData("Heading (deg)", "%.2f", currentHeading);
        telemetry.addData("Pinpoint Freq (Hz)", odo.getFrequency());
    }

    public double getX() {
        return currentX;
    }

    public double getY() {
        return currentY;
    }

    public double getHeading() {
        return currentHeading;
    }

    public double getHeadingRadians() {
        Pose2D pos = odo.getPosition();
        if (pos != null) {
            return pos.getHeading(AngleUnit.RADIANS);
        }
        return currentHeading;
    }

    public void resetPosition() {
        odo.resetPosAndIMU();
    }
}