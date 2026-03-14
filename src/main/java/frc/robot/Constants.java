package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

public final class Constants {

    private Constants() {}

    public static final class CanBus {
        public static final String RIO = "rio";

        private CanBus() {}
    }

    public static final class CanIds {
        public static final int INTAKE_ROLLER = 14;
        public static final int INTAKE_ARM = 15;
        public static final int CONVEYOR = 16;
        public static final int SHOOTER_FLYWHEEL_LEADER = 18;
        public static final int SHOOTER_FLYWHEEL_FOLLOWER = 17;
        //public static final int CLIMBER_MOTOR = 18;

        public static final int PIGEON2 = 13;

        public static final int FRONT_LEFT_DRIVE = 5;
        public static final int FRONT_LEFT_STEER = 4;
        public static final int FRONT_LEFT_ENCODER = 6;

        public static final int FRONT_RIGHT_DRIVE = 8;
        public static final int FRONT_RIGHT_STEER = 7;
        public static final int FRONT_RIGHT_ENCODER = 9;

        public static final int BACK_LEFT_DRIVE = 2;
        public static final int BACK_LEFT_STEER = 1;
        public static final int BACK_LEFT_ENCODER = 3;

        public static final int BACK_RIGHT_DRIVE = 11;
        public static final int BACK_RIGHT_STEER = 10;
        public static final int BACK_RIGHT_ENCODER = 12;

        private CanIds() {}
    }

    public static final class PwmPorts {
        public static final int BLINKIN = 1;
        public static final int CLIMBER_LATCH_SERVO = 0;

        private PwmPorts() {}
    }

    
    public static final class Vision {
        public static final class Front {
            public static final String LIMELIGHT_NAME = "limelight";

            private Front() {}
        }

        private Vision() {}
    }

    public static final class Logging {
        public static final String ENABLE_CTRE_SIGNAL_LOGGER_KEY = "Logging/EnableCTRESignalLogger";
        public static final String CTRE_SIGNAL_LOG_EVERY_N_LOOPS_KEY = "Logging/CtreSignalLogEveryNLoops";

        public static final boolean ENABLE_CTRE_SIGNAL_LOGGER_DEFAULT = false;
        public static final int CTRE_SIGNAL_LOG_EVERY_N_LOOPS_DEFAULT = 5;

        private Logging() {}
    }

    public static final class ShooterTune {
        public static final String AT_SPEED_TOL_RPM_KEY = "Shooter/Tune/AtSpeedTolRPM";
        public static final String AT_SPEED_STABLE_SEC_KEY = "Shooter/Tune/AtSpeedStableSec";
        public static final String BOOST_ENABLED_KEY = "Shooter/Tune/BoostEnabled";
        public static final String BOOST_VOLTS_REQUESTED_KEY = "Shooter/Tune/BoostVoltsRequested";
        public static final String BOOST_ENTER_ERROR_RPM_KEY = "Shooter/Tune/BoostEnterErrorRPM";
        public static final String BOOST_EXIT_ERROR_RPM_KEY = "Shooter/Tune/BoostExitErrorRPM";
        public static final String HANDOFF_TIME_SEC_KEY = "Shooter/Tune/HandoffTimeSec";
        public static final String MIN_SLOPE_RPM_PER_SEC_KEY = "Shooter/Tune/MinSlopeRPMperSec";
        public static final String V_BAT_HIGH_KEY = "Shooter/Tune/VbatHigh";
        public static final String V_BAT_MID_KEY = "Shooter/Tune/VbatMid";
        public static final String V_BAT_LOW_KEY = "Shooter/Tune/VbatLow";
        public static final String BOOST_MAX_AT_HIGH_V_KEY = "Shooter/Tune/BoostMaxAtHighV";
        public static final String BOOST_MAX_AT_MID_V_KEY = "Shooter/Tune/BoostMaxAtMidV";
        public static final String BOOST_MAX_AT_LOW_V_KEY = "Shooter/Tune/BoostMaxAtLowV";
        public static final String BOOST_MAX_AT_VERY_LOW_V_KEY = "Shooter/Tune/BoostMaxAtVeryLowV";
        public static final String OVERRIDE_ENABLED_KEY = "Shooter/Tune/OverrideEnabled";
        public static final String OVERRIDE_RPM_KEY = "Shooter/Tune/OverrideRPM";
        public static final String PRESET_SHOT_RPM_KEY = "Shooter/Tune/PresetShotRPM";
        public static final String USE_DISTANCE_RPM_KEY = "Shooter/Tune/UseDistanceRPM";
        public static final String LIMELIGHT_HUB_DISTANCE_ALPHA_KEY = "Shooter/Tune/LimelightHubDistanceAlpha";
        public static final String LIMELIGHT_HUB_MIN_TAGS_KEY = "Shooter/Tune/LimelightHubMinTags";
        public static final String LIMELIGHT_HUB_MAX_AVG_TAG_DIST_KEY = "Shooter/Tune/LimelightHubMaxAvgTagDistM";
        public static final String HUB_SINGLE_TAG_CENTER_OFFSET_METERS_KEY =
            "Shooter/Tune/HubSingleTagCenterOffsetMeters";
        public static final String PAUSE_FEED_WHEN_BOOST_KEY = "Shooter/Tune/PauseFeedWhenBoost";
        public static final String CONVEYOR_FEED_POWER_KEY = "Shooter/Tune/ConveyorFeedPower";
        public static final String CONVEYOR_HOLD_POWER_KEY = "Shooter/Tune/ConveyorHoldPower";
        public static final String PID_P_KEY = "Shooter/Tune/PID/P";
        public static final String PID_I_KEY = "Shooter/Tune/PID/I";
        public static final String PID_D_KEY = "Shooter/Tune/PID/D";
        public static final String PID_FF_KEY = "Shooter/Tune/PID/VelocityFF";
        public static final String CURRENT_LIMIT_AMPS_KEY = "Shooter/Tune/CurrentLimitAmps";
        public static final String MIN_RPM_KEY = "Shooter/Tune/MinRPM";
        public static final String MAX_RPM_KEY = "Shooter/Tune/MaxRPM";
        public static final String DISTANCE_POINT_METERS_KEY_PREFIX = "Shooter/Tune/DistancePointMeters/";
        public static final String RPM_POINT_KEY_PREFIX = "Shooter/Tune/RpmPoint/";

        public static final double AT_SPEED_TOL_RPM_DEFAULT = 125.0;
        public static final double AT_SPEED_STABLE_SEC_DEFAULT = 0.03;
        public static final boolean BOOST_ENABLED_DEFAULT = false;
        public static final double BOOST_VOLTS_REQUESTED_DEFAULT = 8.5;
        public static final double BOOST_ENTER_ERROR_RPM_DEFAULT = 225.0;
        public static final double BOOST_EXIT_ERROR_RPM_DEFAULT = 90.0;
        public static final double HANDOFF_TIME_SEC_DEFAULT = 0.08;
        public static final double MIN_SLOPE_RPM_PER_SEC_DEFAULT = 250.0;
        public static final double V_BAT_HIGH_DEFAULT = 12.0;
        public static final double V_BAT_MID_DEFAULT = 11.2;
        public static final double V_BAT_LOW_DEFAULT = 10.5;
        public static final double BOOST_MAX_AT_HIGH_V_DEFAULT = 11.5;
        public static final double BOOST_MAX_AT_MID_V_DEFAULT = 10.5;
        public static final double BOOST_MAX_AT_LOW_V_DEFAULT = 9.0;
        public static final double BOOST_MAX_AT_VERY_LOW_V_DEFAULT = 7.0;
        public static final boolean OVERRIDE_ENABLED_DEFAULT = false;
        public static final double OVERRIDE_RPM_DEFAULT = RobotContainer.TEST_SHOOT_RPM;
        public static final double PRESET_SHOT_RPM_DEFAULT = RobotContainer.TEST_SHOOT_RPM;
        public static final boolean USE_DISTANCE_RPM_DEFAULT = false;
        public static final double LIMELIGHT_HUB_DISTANCE_ALPHA_DEFAULT = 0.35;
        public static final int LIMELIGHT_HUB_MIN_TAGS_DEFAULT = 1;
        public static final double LIMELIGHT_HUB_MAX_AVG_TAG_DIST_DEFAULT = 7.0;
        public static final double HUB_SINGLE_TAG_CENTER_OFFSET_METERS_DEFAULT = 0.1524;
        public static final boolean PAUSE_FEED_WHEN_BOOST_DEFAULT = true;
        public static final double CONVEYOR_FEED_POWER_DEFAULT = RobotContainer.SHOOT_CONVEYOR_PERCENT;
        public static final double CONVEYOR_HOLD_POWER_DEFAULT = 0.0;
        public static final double PID_P_DEFAULT = 0.006;
        public static final double PID_I_DEFAULT = 0.0;
        public static final double PID_D_DEFAULT = 0.0;
        public static final double PID_FF_DEFAULT = 0.00013;
        public static final int CURRENT_LIMIT_AMPS_DEFAULT = 60;
        public static final double MIN_RPM_DEFAULT = -6200.0;
        public static final double MAX_RPM_DEFAULT = 6200.0;
        public static final boolean FOLLOWER_INVERTED_DEFAULT = false;
        public static final double FEED_READY_TOL_RPM_DEFAULT = 175.0;
        public static final double FEED_DROPOUT_TOL_RPM_DEFAULT = 325.0;
        public static final double FEED_MIN_RUN_SEC_DEFAULT = 0.60;
        public static final double[] DISTANCE_POINT_METERS_DEFAULTS = {
            2.3 ,2.7 ,3.1 ,3.5 ,3.9
        };
        public static final double[] RPM_POINT_DEFAULTS = {
            2640 ,2750 ,2950 ,3200 ,3650
        };
        public static final int SHOOT_THREE_FIRST_FUEL_COUNT_DEFAULT = 3;
        public static final double SHOOT_THREE_CONVEYOR_ROTATIONS_PER_FUEL_DEFAULT = 1.0;
        public static final double SHOOT_THREE_ARM_DOWN_SETPOINT_ROT_DEFAULT = -13300.0 / 360.0;
        public static final double SHOOT_THREE_ARM_TOLERANCE_ROT_DEFAULT = 0.02;

        public static String distancePointMetersKey(int index) {
            return DISTANCE_POINT_METERS_KEY_PREFIX + (index + 1);
        }

        public static String rpmPointKey(int index) {
            return RPM_POINT_KEY_PREFIX + (index + 1);
        }

        private ShooterTune() {}
    }

    public static final class IntakeArm {
        public static final String SHUFFLEBOARD_TAB = "Intake Arm";
        public static final String UPPER_LIMIT_DEG_TITLE = "Upper Limit Deg";
        public static final String MIDDLE_SETPOINT_DEG_TITLE = "Middle Setpoint Deg";
        public static final String STORED_SETPOINT_DEG_TITLE = "Stored Setpoint Deg";
        public static final String LOWER_LIMIT_DEG_TITLE = "Lower Limit Deg";
        public static final String MANUAL_SPEED_SCALE_TITLE = "Manual Speed Scale";
        public static final String CURRENT_AMPS_TITLE = "Current Amps";

        public static final double HARD_MIN_DEG = -13300.0;
        public static final double HARD_MAX_DEG = 0.0;
        public static final double UPPER_LIMIT_DEG_DEFAULT = HARD_MAX_DEG;
        public static final double MIDDLE_SETPOINT_DEG_DEFAULT = -1010.0;
        public static final double STORED_SETPOINT_DEG_DEFAULT = -500.0;
        public static final double LOWER_LIMIT_DEG_DEFAULT = HARD_MIN_DEG;
        public static final double MANUAL_SPEED_SCALE_DEFAULT = 0.2;
        public static final double MANUAL_MAX_OUTPUT = 0.25;
        public static final double POSITION_MAX_OUTPUT = 0.35;
        public static final int CURRENT_LIMIT_AMPS = 40;
        public static final double NOMINAL_VOLTAGE = 12.0;
        public static final double PID_P = 0.5;
        public static final double PID_I = 0.0;
        public static final double PID_D = 0.05;

        private IntakeArm() {}
    }

    public static final class RobotContainer {
        public static final double MAX_SPEED = 4.5;
        public static final double MAX_ROT = 6.0;
        public static final double DRIVER_TRANSLATION_INVERT = 1.0;
        public static final double DRIVER_ROTATION_INVERT = -1.0;
        // DEBUG_TELEOP_FRONT: Mechanical/vision front is the shooter side,
        // but the driver wants teleop heading commands to feel intake-front.
        public static final double DRIVER_TELEOP_FRONT_OFFSET_DEG = 180.0;
        public static final double HEADING_STICK_ACTIVATE_RADIUS = 0.45;
        public static final double HEADING_HOLD_TOLERANCE_DEG = 1.5;

        public static final double HEADING_STICK_X_INVERT = -1.0;
        
        //This may be causing unwanted right stick up behaviour, need to test.
        public static final double HEADING_STICK_Y_INVERT = -1.0;

        public static final double DEADBAND = 0.10;
        public static final double CLIMBER_MAX_OUTPUT = 0.6;
        public static final double TRIGGER_DEADBAND = 0.05;
        public static final double TEST_SHOOT_RPM = 2900.0; //max rpm is 6784
        public static final double SHOOT_CONVEYOR_PERCENT = 0.40;
        public static final double FUEL_HUB_ALIGN_TIMEOUT_SEC = 1.5;
        public static final double FIELD_CENTRIC_ALIGN_TIMEOUT_SEC = 2.5;

        public static final Pose2d BLUE_OUTPOST =
            new Pose2d(4.5, 3.0, new Rotation2d());
        public static final Pose2d RED_OUTPOST =
            new Pose2d(12.0, 3.0, Rotation2d.fromDegrees(180));

        private RobotContainer() {}
    }
}
