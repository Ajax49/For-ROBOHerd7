package frc.robot.subsystems;

import java.util.Arrays;

import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class ShooterFlywheelSubsystem extends SubsystemBase {

    private static final int FLYWHEEL_LEADER_CAN_ID = Constants.CanIds.SHOOTER_FLYWHEEL_LEADER;
    private static final int FLYWHEEL_FOLLOWER_CAN_ID = Constants.CanIds.SHOOTER_FLYWHEEL_FOLLOWER;
    private static final boolean FLYWHEEL_INVERTED = true;
    private static final boolean FLYWHEEL_FOLLOWER_INVERTED =
        Constants.ShooterTune.FOLLOWER_INVERTED_DEFAULT;

    // Safe operating bounds for a single Vortex shooter
    private static final double HARD_MIN_RPM = Constants.ShooterTune.MIN_RPM_DEFAULT;
    private static final double HARD_MAX_RPM = Constants.ShooterTune.MAX_RPM_DEFAULT;
    private static final double TARGET_CHANGE_RESET_RPM = 10.0;

    private final double[] distanceBreakpointsMeters =
        Arrays.copyOf(
            Constants.ShooterTune.DISTANCE_POINT_METERS_DEFAULTS,
            Constants.ShooterTune.DISTANCE_POINT_METERS_DEFAULTS.length
        );
    private final double[] rpmBreakpoints =
        Arrays.copyOf(
            Constants.ShooterTune.RPM_POINT_DEFAULTS,
            Constants.ShooterTune.RPM_POINT_DEFAULTS.length
        );
    private final InterpolatingDoubleTreeMap distanceToRpmLookup =
        new InterpolatingDoubleTreeMap();

    private final SparkFlex flywheelLeaderMotor;
    private final SparkFlex flywheelFollowerMotor;
    private final SparkClosedLoopController flywheelVelocityController;

    private double requestedTargetRPM = 0.0;
    private double activeTargetRPM = 0.0;
    private boolean controlEnabled = false;
    private boolean usingBoost = false;
    private double rpmSlope = 0.0;
    private double lastRPM = 0.0;
    private double lastTimestampSec = 0.0;
    private double atSpeedStartSec = Double.NaN;
    private boolean atSpeedReady = false;

    @SuppressWarnings("removal")
    public ShooterFlywheelSubsystem() {
        flywheelLeaderMotor = new SparkFlex(FLYWHEEL_LEADER_CAN_ID, MotorType.kBrushless);
        flywheelFollowerMotor = new SparkFlex(FLYWHEEL_FOLLOWER_CAN_ID, MotorType.kBrushless);

        SparkFlexConfig leaderConfig = new SparkFlexConfig();
        leaderConfig.idleMode(IdleMode.kCoast);
        leaderConfig.smartCurrentLimit(Constants.ShooterTune.CURRENT_LIMIT_AMPS_DEFAULT);
        leaderConfig.inverted(FLYWHEEL_INVERTED);

        // Start-point tuning values for load disturbance rejection.
        leaderConfig.closedLoop.p(Constants.ShooterTune.PID_P_DEFAULT);
        leaderConfig.closedLoop.i(Constants.ShooterTune.PID_I_DEFAULT);
        leaderConfig.closedLoop.d(Constants.ShooterTune.PID_D_DEFAULT);
        leaderConfig.closedLoop.velocityFF(
            Math.min(
                Math.max(0.0, Constants.ShooterTune.PID_FF_DEFAULT),
                1.0 / Math.max(1.0, Math.abs(HARD_MAX_RPM))
            )
        );

        flywheelLeaderMotor.configure(
            leaderConfig,
            SparkFlex.ResetMode.kResetSafeParameters,
            SparkFlex.PersistMode.kPersistParameters
        );

        SparkFlexConfig followerConfig = new SparkFlexConfig();
        followerConfig.idleMode(IdleMode.kCoast);
        followerConfig.smartCurrentLimit(Constants.ShooterTune.CURRENT_LIMIT_AMPS_DEFAULT);
        // Flip follower inversion here if the second motor is physically mirrored.
        followerConfig.follow(FLYWHEEL_LEADER_CAN_ID, FLYWHEEL_FOLLOWER_INVERTED);

        flywheelFollowerMotor.configure(
            followerConfig,
            SparkFlex.ResetMode.kResetSafeParameters,
            SparkFlex.PersistMode.kPersistParameters
        );

        flywheelVelocityController = flywheelLeaderMotor.getClosedLoopController();
        lastTimestampSec = Timer.getFPGATimestamp();
        lastRPM = getCurrentRPM();

        refreshDistanceTableFromConstants();
    }

    @SuppressWarnings("removal")
    public void setTargetRPM(double rpm) {
        double clampedRPM = clampToConfiguredRange(rpm);

        if (Math.abs(clampedRPM) < 1e-3) {
            stop();
            return;
        }

        if (!controlEnabled || Math.abs(clampedRPM - requestedTargetRPM) > TARGET_CHANGE_RESET_RPM) {
            resetAtSpeedState();
        }

        requestedTargetRPM = clampedRPM;
        controlEnabled = true;
    }

    public void setTargetFromDistanceMeters(double distanceMeters) {
        setTargetRPM(getRecommendedRPMForDistanceMeters(distanceMeters));
    }

    public double getRecommendedRPMForDistanceMeters(double distanceMeters) {
        Double recommendedRpm = distanceToRpmLookup.get(distanceMeters);
        if (recommendedRpm == null || !Double.isFinite(recommendedRpm)) {
            return 0.0;
        }
        return recommendedRpm;
    }

    public double getCurrentRPM() {
        return flywheelLeaderMotor.getEncoder().getVelocity();
    }

    public double getPositionRotations() {
        return flywheelLeaderMotor.getEncoder().getPosition();
    }

    public double getPositionDegrees() {
        return getPositionRotations() * 360.0;
    }

    public double getTargetRPM() {
        return activeTargetRPM;
    }

    public boolean atSpeed() {
        return atSpeedReady;
    }

    public boolean atSpeed(double toleranceRPM) {
        if (!controlEnabled) {
            return false;
        }

        // Keep overload for compatibility; primary ready-to-feed logic uses atSpeed().
        return getCurrentRPM() >= (activeTargetRPM - Math.abs(toleranceRPM));
    }

    public boolean isUsingBoost() {
        return controlEnabled && usingBoost;
    }

    public boolean isReadyToFeed() {
        if (shouldPauseFeedWhileBoosting()) {
            return false;
        }
        return isNearTargetRPM(Constants.ShooterTune.FEED_READY_TOL_RPM_DEFAULT);
    }

    public boolean isBelowFeedDropoutThreshold() {
        return isBelowTargetRPM(Constants.ShooterTune.FEED_DROPOUT_TOL_RPM_DEFAULT);
    }

    public void stop() {
        controlEnabled = false;
        usingBoost = false;
        requestedTargetRPM = 0.0;
        activeTargetRPM = 0.0;
        resetAtSpeedState();
        flywheelLeaderMotor.set(0.0);
    }

    @Override
    @SuppressWarnings("removal")
    public void periodic() {
        double nowSec = Timer.getFPGATimestamp();
        double currentRPM = getCurrentRPM();
        double vbat = RobotController.getBatteryVoltage();

        updateSlope(nowSec, currentRPM);

        if (!controlEnabled) {
            activeTargetRPM = 0.0;
            usingBoost = false;
            resetAtSpeedState();
        } else {
            activeTargetRPM = getActiveTargetRPM();
            runControlLoop(currentRPM, vbat);
            updateAtSpeedState(nowSec, currentRPM);
        }

        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putNumber("Shooter/TargetRPM", activeTargetRPM);
        // SmartDashboard.putNumber("Shooter/CurrentRPM", currentRPM);
        // SmartDashboard.putNumber("Shooter/ErrorRPM", activeTargetRPM - currentRPM);
        // SmartDashboard.putNumber("Shooter/RPMSlope", rpmSlope);
        // SmartDashboard.putBoolean("Shooter/UsingBoost", usingBoost);
        // SmartDashboard.putNumber("Shooter/Vbat", vbat);
        // SmartDashboard.putBoolean("Shooter/AtSpeed", atSpeedReady);
        // SmartDashboard.putNumber("Aux/Shooter/PositionRot", getPositionRotations());
        // SmartDashboard.putNumber("Aux/Shooter/PositionDeg", getPositionDegrees());
        // SmartDashboard.putNumber("Aux/Shooter/SpeedRPM", currentRPM);
    }

    private double getActiveTargetRPM() {
        boolean overrideEnabled = Constants.ShooterTune.OVERRIDE_ENABLED_DEFAULT;

        if (!overrideEnabled) {
            return requestedTargetRPM;
        }

        double overrideRPM = Constants.ShooterTune.OVERRIDE_RPM_DEFAULT;
        return clampToConfiguredRange(overrideRPM);
    }

    @SuppressWarnings("removal")
    private void runControlLoop(double currentRPM, double vbat) {
        if (Math.abs(activeTargetRPM) < 1e-3) {
            usingBoost = false;
            flywheelLeaderMotor.set(0.0);
            return;
        }

        double errorRPM = activeTargetRPM - currentRPM;
        double minSlope = Math.abs(Constants.ShooterTune.MIN_SLOPE_RPM_PER_SEC_DEFAULT);
        double effectiveSlope = Math.max(Math.abs(rpmSlope), minSlope);
        double etaSec = Math.max(0.0, errorRPM) / effectiveSlope;
        double handoffTimeSec = Math.max(0.0, Constants.ShooterTune.HANDOFF_TIME_SEC_DEFAULT);
        double boostEnterErrorRpm = Math.abs(Constants.ShooterTune.BOOST_ENTER_ERROR_RPM_DEFAULT);
        double boostExitErrorRpm = Math.abs(Constants.ShooterTune.BOOST_EXIT_ERROR_RPM_DEFAULT);
        boolean boostEnabled = Constants.ShooterTune.BOOST_ENABLED_DEFAULT;
        boolean boostCandidate = errorRPM > 0.0 && etaSec > handoffTimeSec;
        if (!boostEnabled) {
            usingBoost = false;
        } else if (usingBoost) {
            usingBoost = boostCandidate && errorRPM > boostExitErrorRpm;
        } else {
            usingBoost = boostCandidate && errorRPM > boostEnterErrorRpm;
        }

        if (usingBoost) {
            double requestedBoostVolts = Math.abs(Constants.ShooterTune.BOOST_VOLTS_REQUESTED_DEFAULT);
            double maxBoostFromBattery = getBatteryAwareBoostCapVolts(vbat);
            double appliedBoostVolts = Math.min(requestedBoostVolts, maxBoostFromBattery);
            appliedBoostVolts = Math.min(appliedBoostVolts, Math.max(0.0, vbat));
            flywheelLeaderMotor.setVoltage(Math.copySign(appliedBoostVolts, activeTargetRPM));
        } else {
            flywheelVelocityController.setReference(
                activeTargetRPM,
                SparkFlex.ControlType.kVelocity
            );
        }
    }

    private double getBatteryAwareBoostCapVolts(double vbat) {
        double vbatHigh = Constants.ShooterTune.V_BAT_HIGH_DEFAULT;
        double vbatMid = Constants.ShooterTune.V_BAT_MID_DEFAULT;
        double vbatLow = Constants.ShooterTune.V_BAT_LOW_DEFAULT;

        if (vbat >= vbatHigh) {
            return Math.max(0.0, Constants.ShooterTune.BOOST_MAX_AT_HIGH_V_DEFAULT);
        }

        if (vbat >= vbatMid) {
            return Math.max(0.0, Constants.ShooterTune.BOOST_MAX_AT_MID_V_DEFAULT);
        }

        if (vbat >= vbatLow) {
            return Math.max(0.0, Constants.ShooterTune.BOOST_MAX_AT_LOW_V_DEFAULT);
        }

        return Math.max(0.0, Constants.ShooterTune.BOOST_MAX_AT_VERY_LOW_V_DEFAULT);
    }

    private void updateSlope(double nowSec, double currentRPM) {
        double dtSec = nowSec - lastTimestampSec;
        if (dtSec > 1e-4) {
            rpmSlope = (currentRPM - lastRPM) / dtSec;
        } else {
            rpmSlope = 0.0;
        }
        lastTimestampSec = nowSec;
        lastRPM = currentRPM;
    }

    private void updateAtSpeedState(double nowSec, double currentRPM) {
        if (!controlEnabled || Math.abs(activeTargetRPM) < 1e-3) {
            resetAtSpeedState();
            return;
        }

        double toleranceRPM = Math.abs(Constants.ShooterTune.AT_SPEED_TOL_RPM_DEFAULT);
        double stableSec = Math.max(0.0, Constants.ShooterTune.AT_SPEED_STABLE_SEC_DEFAULT);
        double readyThresholdRPM = activeTargetRPM - toleranceRPM;

        if (currentRPM >= readyThresholdRPM) {
            if (Double.isNaN(atSpeedStartSec)) {
                atSpeedStartSec = nowSec;
            }
            atSpeedReady = (nowSec - atSpeedStartSec) >= stableSec;
        } else {
            resetAtSpeedState();
        }
    }

    private void resetAtSpeedState() {
        atSpeedStartSec = Double.NaN;
        atSpeedReady = false;
    }

    private void refreshDistanceTableFromConstants() {
        distanceToRpmLookup.clear();
        for (int i = 0; i < distanceBreakpointsMeters.length; i++) {
            distanceBreakpointsMeters[i] = Constants.ShooterTune.DISTANCE_POINT_METERS_DEFAULTS[i];
            rpmBreakpoints[i] = Constants.ShooterTune.RPM_POINT_DEFAULTS[i];
            if (Double.isFinite(distanceBreakpointsMeters[i]) && Double.isFinite(rpmBreakpoints[i])) {
                distanceToRpmLookup.put(distanceBreakpointsMeters[i], rpmBreakpoints[i]);
            }
        }
    }

    private double clampToConfiguredRange(double rpm) {
        double minRpm = Constants.ShooterTune.MIN_RPM_DEFAULT;
        double maxRpm = Constants.ShooterTune.MAX_RPM_DEFAULT;

        minRpm = MathUtil.clamp(minRpm, HARD_MIN_RPM, HARD_MAX_RPM);
        maxRpm = MathUtil.clamp(maxRpm, HARD_MIN_RPM, HARD_MAX_RPM);

        if (minRpm > maxRpm) {
            double swap = minRpm;
            minRpm = maxRpm;
            maxRpm = swap;
        }

        return MathUtil.clamp(rpm, minRpm, maxRpm);
    }

    private boolean isNearTargetRPM(double toleranceRPM) {
        if (!controlEnabled) {
            return false;
        }

        double targetRPM = Math.abs(activeTargetRPM);
        if (targetRPM < 1e-3) {
            return false;
        }

        double currentRPM = Math.abs(getCurrentRPM());
        return currentRPM >= (targetRPM - Math.abs(toleranceRPM));
    }

    private boolean isBelowTargetRPM(double toleranceRPM) {
        if (!controlEnabled) {
            return true;
        }

        double targetRPM = Math.abs(activeTargetRPM);
        if (targetRPM < 1e-3) {
            return true;
        }

        double currentRPM = Math.abs(getCurrentRPM());
        return currentRPM < (targetRPM - Math.abs(toleranceRPM));
    }

    public boolean shouldPauseFeedWhileBoosting() {
        return Constants.ShooterTune.PAUSE_FEED_WHEN_BOOST_DEFAULT && isUsingBoost();
    }
}
