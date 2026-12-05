package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class RobotConstants {

    @Config
    public static class IntakeTransferConstants {
        public static double SPEED = 1.0;
        public static boolean MOTOR_REVERSED = false;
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
        public static double SPEED = 0.6;
        public static boolean MOTOR_REVERSED = false;
        public static long POWER = 0;
    }

    @Config
    public static class ShooterOldConstants {
        public static double SPEED = 1.0;
        public static boolean MOTOR_REVERSED = false;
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
    public static class LimelightAlignConstants {
        public static boolean ALLIANCE_BLUE = true;
        public static boolean DEFAULT_CELL_AUDIENCE_SIDE = true;

        // Field Geometry (inches)
        public static double HIVE_Y_OFFSET_IN = 12.4;
        public static double CELL_X_OFFSET_IN = 9.4;
        public static double TAG_HEIGHT_IN = 40.0;
        public static int RED_FAR_FIRST_ID = 30;
        public static int RED_AUDIENCE_FIRST_ID = 34;
        public static int BLUE_AUDIENCE_FIRST_ID = 38;
        public static int BLUE_FAR_FIRST_ID = 42;

        // Robot Geometry (inches)
        public static double CAMERA_FORWARD_IN = 0.0;
        public static double CAMERA_LEFT_IN = 0.0;
        public static double CAMERA_HEIGHT_IN = 10.0;
        public static double CAMERA_PITCH_DEG = 0.0;
        public static double CAMERA_YAW_OFFSET_DEG = 0.0;
        public static double SHOOTER_FORWARD_IN = 0.0;
        public static double SHOOTER_LEFT_IN = 0.0;
        public static double SHOOTER_YAW_OFFSET_DEG = 0.0;
        public static double SHOOTER_OFFSET_IN = 0.0;

        // Pinpoint Setup
        public static String PINPOINT_NAME = "odo";
        public static double POD_X_OFFSET_MM = 106.0;
        public static double POD_Y_OFFSET_MM = 150.0;
        public static boolean POD_X_REVERSED = true;
        public static boolean POD_Y_REVERSED = false;
        public static double START_X_IN = 0.0;
        public static double START_Y_IN = 0.0;
        public static double START_HEADING_DEG = 0.0;

        // Vision Fusion
        public static boolean FUSION_ENABLED = true;
        public static boolean FIRST_FIX_HARD = true;
        public static double FUSION_MAX_SPEED_IN_S = 8.0;
        public static double FUSION_MAX_TURN_DEG_S = 30.0;
        public static double FUSION_MAX_AGE_MS = 150.0;
        public static double FUSION_MAX_JUMP_IN = 30.0;
        public static double FUSION_MAX_RANGE_IN = 120.0;
        public static int FUSION_CONSENSUS_FRAMES = 3;
        public static double FUSION_TAU_S = 1.0;

        // Turn Control
        public static double TURN_GAIN = 0.04;
        public static double TURN_KD = 0.003;
        public static double TURN_MIN_POWER = 0.12;
        public static double TURN_MAX_POWER = 0.45;
        public static double TX_TOLERANCE_DEG = 0.8;
        public static double TX_EXIT_TOLERANCE_DEG = 2.5;
        public static double TX_FILTER = 0.5;
        public static double SETTLE_MS = 150;
        public static double SEARCH_POWER = 0.15;
        public static double INITIAL_SEARCH_DIRECTION = 1.0;

        // Vision Targeting
        public static boolean USE_ANY_TAG = true;
        public static double DEFAULT_TARGET_TX = 0.0;
        public static double DEFAULT_TARGET_TY = 0.0;
        public static double TY_GAIN = 0.03;
        public static double TY_TOLERANCE_DEG = 0.5;
        public static double DRIVE_WHEN_WITHIN_DEG = 10.0;
        public static double MIN_POWER = 0.08;
        public static double MAX_POWER = 0.3;
        public static double POWER_PER_SECOND = 1.0;
        public static int POLL_RATE_HZ = 100;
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
}