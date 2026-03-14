package frc.robot.subsystems;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class IntakeArmSubsystem extends SubsystemBase {

    private static final double DEGREES_PER_ROTATION = 360.0;

    private final SparkFlex armMotor;
    private final SparkClosedLoopController armPID;
    private final GenericEntry upperLimitDegEntry;
    private final GenericEntry middleSetpointDegEntry;
    private final GenericEntry storedSetpointDegEntry;
    private final GenericEntry lowerLimitDegEntry;
    private final GenericEntry manualSpeedScaleEntry;

    private double targetPositionRotations = 0.0;
    private boolean manualControlActive = false;

    @SuppressWarnings("removal")
    public IntakeArmSubsystem() {
        ShuffleboardTab intakeArmTab = Shuffleboard.getTab(Constants.IntakeArm.SHUFFLEBOARD_TAB);
        upperLimitDegEntry = intakeArmTab
                .addPersistent(
                        Constants.IntakeArm.UPPER_LIMIT_DEG_TITLE,
                        Constants.IntakeArm.UPPER_LIMIT_DEG_DEFAULT
                )
                .withPosition(0, 0)
                .withSize(2, 1)
                .getEntry();
        middleSetpointDegEntry = intakeArmTab
                .addPersistent(
                        Constants.IntakeArm.MIDDLE_SETPOINT_DEG_TITLE,
                        Constants.IntakeArm.MIDDLE_SETPOINT_DEG_DEFAULT
                )
                .withPosition(0, 1)
                .withSize(2, 1)
                .getEntry();
        storedSetpointDegEntry = intakeArmTab
                .addPersistent(
                        Constants.IntakeArm.STORED_SETPOINT_DEG_TITLE,
                        Constants.IntakeArm.STORED_SETPOINT_DEG_DEFAULT
                )
                .withPosition(0, 2)
                .withSize(2, 1)
                .getEntry();
        lowerLimitDegEntry = intakeArmTab
                .addPersistent(
                        Constants.IntakeArm.LOWER_LIMIT_DEG_TITLE,
                        Constants.IntakeArm.LOWER_LIMIT_DEG_DEFAULT
                )
                .withPosition(0, 3)
                .withSize(2, 1)
                .getEntry();
        manualSpeedScaleEntry = intakeArmTab
                .addPersistent(
                        Constants.IntakeArm.MANUAL_SPEED_SCALE_TITLE,
                        Constants.IntakeArm.MANUAL_SPEED_SCALE_DEFAULT
                )
                .withPosition(2, 0)
                .withSize(2, 1)
                .getEntry();
        // Realtime Shuffleboard widget disabled to reduce loop overflows.
        // intakeArmTab
        //         .addNumber(Constants.IntakeArm.CURRENT_AMPS_TITLE, this::getCurrentAmps)
        //         .withPosition(2, 1)
        //         .withSize(2, 1);

        armMotor = new SparkFlex(Constants.CanIds.INTAKE_ARM, MotorType.kBrushless); // rio CAN

        SparkFlexConfig config = new SparkFlexConfig();

        config.idleMode(IdleMode.kBrake);
        config.smartCurrentLimit(Constants.IntakeArm.CURRENT_LIMIT_AMPS);
        config.voltageCompensation(Constants.IntakeArm.NOMINAL_VOLTAGE);

        config.closedLoop.p(Constants.IntakeArm.PID_P);
        config.closedLoop.i(Constants.IntakeArm.PID_I);
        config.closedLoop.d(Constants.IntakeArm.PID_D);
        config.closedLoop.outputRange(
            -Constants.IntakeArm.POSITION_MAX_OUTPUT,
            Constants.IntakeArm.POSITION_MAX_OUTPUT
        );

        armMotor.configure(
            config,
            SparkFlex.ResetMode.kResetSafeParameters,
            SparkFlex.PersistMode.kPersistParameters
        );

        armPID = armMotor.getClosedLoopController();

        zeroEncoder();
    }

    // Move to a position (rotations)
    @SuppressWarnings("removal")
    public void setPosition(double position) {
        manualControlActive = false;
        targetPositionRotations = clampRotations(position);
        armPID.setReference(targetPositionRotations, SparkFlex.ControlType.kPosition);
    }

    public void setPositionDegrees(double positionDegrees) {
        setPosition(degreesToRotations(positionDegrees));
    }

    // Manual control (driver override)
    public void manualMove(double percent) {
        double currentPosition = getPosition();
        double limitedPercent = Math.max(-1.0, Math.min(1.0, percent));
        limitedPercent = Math.max(
                -Constants.IntakeArm.MANUAL_MAX_OUTPUT,
                Math.min(Constants.IntakeArm.MANUAL_MAX_OUTPUT, limitedPercent)
        );

        if (currentPosition >= degreesToRotations(getUpperLimitDegrees()) && limitedPercent > 0.0) {
            limitedPercent = 0.0;
        }

        if (currentPosition <= degreesToRotations(getLowerLimitDegrees()) && limitedPercent < 0.0) {
            limitedPercent = 0.0;
        }

        if (limitedPercent == 0.0) {
            setPosition(currentPosition);
            return;
        }

        manualControlActive = true;
        armMotor.set(limitedPercent);
        targetPositionRotations = clampRotations(currentPosition);
    }

    public double getPosition() {
        return armMotor.getEncoder().getPosition();
    }

    public double getPositionDegrees() {
        return rotationsToDegrees(getPosition());
    }

    public double getSpeedRPM() {
        return armMotor.getEncoder().getVelocity();
    }

    public double getCurrentAmps() {
        return armMotor.getOutputCurrent();
    }

    @SuppressWarnings("removal")
    public void zeroEncoder() {
        armMotor.getEncoder().setPosition(0.0);
        targetPositionRotations = 0.0;
        manualControlActive = false;
    }

    public double getUpperLimitDegrees() {
        return clampToHardLimits(Math.max(
                upperLimitDegEntry.getDouble(Constants.IntakeArm.UPPER_LIMIT_DEG_DEFAULT),
                lowerLimitDegEntry.getDouble(Constants.IntakeArm.LOWER_LIMIT_DEG_DEFAULT)
        ));
    }

    public double getLowerLimitDegrees() {
        return clampToHardLimits(Math.min(
                upperLimitDegEntry.getDouble(Constants.IntakeArm.UPPER_LIMIT_DEG_DEFAULT),
                lowerLimitDegEntry.getDouble(Constants.IntakeArm.LOWER_LIMIT_DEG_DEFAULT)
        ));
    }

    public double getTopSetpointDegrees() {
        return getUpperLimitDegrees();
    }

    public double getMiddleSetpointDegrees() {
        return clampDegrees(
                middleSetpointDegEntry.getDouble(Constants.IntakeArm.MIDDLE_SETPOINT_DEG_DEFAULT)
        );
    }

    public double getStoredSetpointDegrees() {
        return clampDegrees(
                storedSetpointDegEntry.getDouble(Constants.IntakeArm.STORED_SETPOINT_DEG_DEFAULT)
        );
    }

    public double getBottomSetpointDegrees() {
        return getLowerLimitDegrees();
    }

    public double getManualSpeedScale() {
        return Math.max(
                0.0,
                Math.min(
                        1.0,
                        manualSpeedScaleEntry.getDouble(Constants.IntakeArm.MANUAL_SPEED_SCALE_DEFAULT)
                )
        );
    }

    @SuppressWarnings("removal")
    @Override
    public void periodic() {
        if (!manualControlActive) {
            targetPositionRotations = clampRotations(targetPositionRotations);
            armPID.setReference(targetPositionRotations, SparkFlex.ControlType.kPosition);
        }

        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putNumber("Aux/IntakeArm/PositionRot", getPosition());
        // SmartDashboard.putNumber("Aux/IntakeArm/PositionDeg", getPositionDegrees());
        // SmartDashboard.putNumber("Aux/IntakeArm/SpeedRPM", getSpeedRPM());
        // SmartDashboard.putNumber("Aux/IntakeArm/TargetDeg", rotationsToDegrees(targetPositionRotations));
        // SmartDashboard.putNumber("Aux/IntakeArm/UpperLimitDeg", getUpperLimitDegrees());
        // SmartDashboard.putNumber("Aux/IntakeArm/MiddleSetpointDeg", getMiddleSetpointDegrees());
        // SmartDashboard.putNumber("Aux/IntakeArm/StoredSetpointDeg", getStoredSetpointDegrees());
        // SmartDashboard.putNumber("Aux/IntakeArm/LowerLimitDeg", getLowerLimitDegrees());
        // SmartDashboard.putNumber("Aux/IntakeArm/ManualSpeedScale", getManualSpeedScale());
        // SmartDashboard.putNumber("Aux/IntakeArm/CurrentAmps", getCurrentAmps());
    }

    private double clampDegrees(double positionDegrees) {
        return Math.max(getLowerLimitDegrees(), Math.min(getUpperLimitDegrees(), positionDegrees));
    }

    private double clampToHardLimits(double positionDegrees) {
        return Math.max(
                Constants.IntakeArm.HARD_MIN_DEG,
                Math.min(Constants.IntakeArm.HARD_MAX_DEG, positionDegrees)
        );
    }

    private double clampRotations(double positionRotations) {
        return degreesToRotations(clampDegrees(rotationsToDegrees(positionRotations)));
    }

    private static double degreesToRotations(double degrees) {
        return degrees / DEGREES_PER_ROTATION;
    }

    private static double rotationsToDegrees(double rotations) {
        return rotations * DEGREES_PER_ROTATION;
    }
}
