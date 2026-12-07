package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime; // Added for time tracking
import org.firstinspires.ftc.teamcode.RobotConstants;

public class IndicatorLightsPrism {
    private static final double GOBILDA_MIN_US = 500;
    private static final double GOBILDA_MAX_US = 2500;
    private static final double SDK_MIN_US = 600;
    private static final double SDK_MAX_US = 2400;

    private final Servo driver;

    // Timer and state tracking variables
    private final ElapsedTime colorTimer = new ElapsedTime();
    private double currentTargetGoBildaPos = RobotConstants.IndicatorLightsConstants.POS_RED;
    private static final double HOLD_DURATION_SECONDS = 1.0;

    public IndicatorLightsPrism(HardwareMap hardware, String driverName) {
        driver = hardware.get(Servo.class, driverName);
        colorTimer.reset(); // Initialize timer
    }

    private static double convert(double goBildaPos) {
        double pulseUs = GOBILDA_MIN_US + goBildaPos * (GOBILDA_MAX_US - GOBILDA_MIN_US);
        double pos = (pulseUs - SDK_MIN_US) / (SDK_MAX_US - SDK_MIN_US);
        return Math.max(0.0, Math.min(1.0, pos));
    }

    public void setAlignment(LimelightTagReader.Alignment alignment) {
        double desiredPos;
        switch (alignment) {
            case LOCKED:
                desiredPos = RobotConstants.IndicatorLightsConstants.POS_GREEN;
                break;
            case MARGINAL:
                desiredPos = RobotConstants.IndicatorLightsConstants.POS_YELLOW;
                break;
            case CLOSED:
                desiredPos = RobotConstants.IndicatorLightsConstants.POS_CLOSED;
                break;
            case NO_TARGET_OR_BAD:
            default:
                desiredPos = RobotConstants.IndicatorLightsConstants.POS_RED;
                break;
        }

        // Check if enough time has passed or if the color is staying the same
        if (colorTimer.seconds() >= HOLD_DURATION_SECONDS || desiredPos == currentTargetGoBildaPos) {
            if (desiredPos != currentTargetGoBildaPos) {
                colorTimer.reset(); // Reset the timer only when a new color is actually applied
                currentTargetGoBildaPos = desiredPos;
            }
            setBoth(desiredPos);
        }
    }

    public void setRaw(double goBildaPos) {
        // Raw setting overrides the timer lock if called directly, or you can apply logic as needed
        currentTargetGoBildaPos = goBildaPos;
        setBoth(goBildaPos);
    }

    public void off() {
        currentTargetGoBildaPos = RobotConstants.IndicatorLightsConstants.POS_OFF;
        colorTimer.reset();
        setBoth(RobotConstants.IndicatorLightsConstants.POS_OFF);
    }

    public void setBoth(double goBildaPos) {
        double pos = convert(goBildaPos);
        driver.setPosition(pos);
    }

    public void partyMode(double cycleValue) {
        // Party mode usually handles its own continuous animation,
        // but if you want it subject to timer locks, handle it similarly.
        double minPos = 0.321;
        double maxPos = 0.75;
        double range = maxPos - minPos;

        double speedMultiplier = 0.1;

        double pos = minPos + (range * 0.5) * (1.0 + Math.sin(cycleValue * speedMultiplier));

        setBoth(pos);
    }
}