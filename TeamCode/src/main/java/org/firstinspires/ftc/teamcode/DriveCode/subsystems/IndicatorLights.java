package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class IndicatorLights {
    public static double POS_OFF = 0.0;
    public static double POS_RED = 0.328;
    public static double POS_YELLOW = 0.370;
    public static double POS_GREEN = 0.500;

    private static final double GOBILDA_MIN_US = 500;
    private static final double GOBILDA_MAX_US = 2500;
    private static final double SDK_MIN_US = 600;
    private static final double SDK_MAX_US = 2400;

    private final Servo left;
    private final Servo right;

    public IndicatorLights(HardwareMap hardware, String leftName, String rightName) {
        left = hardware.get(Servo.class, leftName);
        right = hardware.get(Servo.class, rightName);
    }

    private static double convert(double goBildaPos) {
        double pulseUs = GOBILDA_MIN_US + goBildaPos * (GOBILDA_MAX_US - GOBILDA_MIN_US);
        double pos = (pulseUs - SDK_MIN_US) / (SDK_MAX_US - SDK_MIN_US);
        return Math.max(0.0, Math.min(1.0, pos));
    }

    public void setAlignment(LimelightTagReader.Alignment alignment) {
        switch (alignment) {
            case LOCKED:
                setBoth(POS_GREEN);
                break;
            case MARGINAL:
                setBoth(POS_YELLOW);
                break;
            case NO_TARGET_OR_BAD:
            default:
                setBoth(POS_RED);
                break;
        }
    }

    public void setRaw(double goBildaPos) {
        setBoth(goBildaPos);
    }

    public void off() {
        setBoth(POS_OFF);
    }

    private void setBoth(double goBildaPos) {
        double pos = convert(goBildaPos);
        left.setPosition(pos);
        right.setPosition(pos);
    }
}