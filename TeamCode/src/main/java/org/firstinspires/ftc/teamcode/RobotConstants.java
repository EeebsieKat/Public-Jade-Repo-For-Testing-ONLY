package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class RobotConstants {

    @Config
    public static class IntakeTransferConstants {
        public static double SPEED = 1.0;
        public static boolean MOTOR_REVERSED = false;
        public static final double SERVO_RUNNING_POWER = 1.0;
    }

    @Config
    public static class LiftarmConstants {
        public static double SERVO_POWER = 1.0;
        public static boolean INVERT_SERVO = false;
        public static boolean INVERT_LIMITS = false;
    }

    @Config
    public static class OdometryConstants {
        public static double X_OFFSET = 106.0; // mm from center of rotation
        public static double Y_OFFSET = 150.0; // mm from center of rotation
    }

    @Config
    public static class ShooterConstants {
        public static boolean MOTOR_REVERSED = false;
        public static double TARGET_VELOCITY = 3060.0;
        public static double P = 15.0;
        public static double I = 0.1;
        public static double D = 0.0;
        public static double F = 15.0;
    }

    @Config
    public static class WheelsConstants {
        public static double WHEELS_SLOW_MODE_PERCENT = 0.33;
    }

    @Config
    public static class IndicatorLightsConstants {
        public static double POS_OFF = 0.0;
        public static double POS_RED = 0.321;
        public static double POS_YELLOW = 0.367;
        public static double POS_GREEN = 0.46;
        public static double POS_CLOSED = 0.666;
    }

    @Config
    public static class TeleopConstants {
        public static double BLOCKER_CLOSED_POS = 0.4;
        public static double BLOCKER_OPEN_POS = 0.8;
        public static double REVERSE_INTAKE_POWER = -0.7;
        public static double REVERSE_INTAKE_DURATION_SEC = 0.05;

        // Hardware Map Names
        public static String SHOOTER_BLOCKER_NAME = "shooterBlocker";
        public static String TAG_READER_NAME = "awesome_sauce_apriltags";
        public static String INDICATOR_LIGHTS_NAME = "indicator_prism";
        public static String COLOR_SENSOR_NAME = "colorSensor";
    }

    @Config
    public static class LimelightTagReaderConstants {
        public static int GREEN_MIN_TAGS = 4;
        public static int YELLOW_MIN_TAGS = 2;
        public static double GREEN_TX_DEG = 2.0;
        public static double YELLOW_TX_DEG = 6.0;
    }

    @Config
    public static class NectarShotAssistConstants {
        public static double POLLEN_HUE_MIN = 35;
        public static double POLLEN_HUE_MAX = 75;
        public static double NECTAR_HUE_MIN = 180;
        public static double NECTAR_HUE_MAX = 300;
        public static double MIN_SATURATION = 0.35;
        public static double MIN_VALUE = 0.08;
        public static double MAX_DISTANCE_CM = 5.0;
        public static float GAIN = 4.0f;

        public static double NECTAR_DELAY_MS = 0;
        public static double NECTAR_HOLD_MS = 150;
        public static double NECTAR_VELOCITY = 0;
        public static boolean ENABLED = true;
    }

    public static class PollenArmConstants {
        public static double LEFT_UP =  0.1;
        public static double RIGHT_UP = 0.1;
        public static double LEFT_DOWN = 0.860;
        public static double RIGHT_DOWN = 0.860;
        public static double DOWN_RELAX_SEC = 0.6;
    }

    public static class AutoConstants {
        public static double SPIN_UP_SECONDS = 1.5;
        public static double SHOOT_SECONDS = 3.0;
        public static double TAG_WAIT_TIMEOUT_SECONDS = 6.0;
        public static int REQUIRED_TAGS = 3;
    }
}