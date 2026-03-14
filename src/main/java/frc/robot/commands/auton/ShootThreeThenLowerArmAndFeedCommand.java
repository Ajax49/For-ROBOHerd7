package frc.robot.commands.auton;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.commands.ShooterFeedGate;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.IntakeArmSubsystem;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class ShootThreeThenLowerArmAndFeedCommand extends Command {

    private enum Stage {
        SHOOT_FIRST_THREE,
        LOWER_ARM,
        FEED_MORE
    }

    private final ShooterFlywheelSubsystem shooter;
    private final ConveyorSubsystem conveyor;
    private final IntakeArmSubsystem intakeArm;
    private final DoubleSupplier rpmSupplier;

    private Stage stage = Stage.SHOOT_FIRST_THREE;
    private double fedConveyorRotations = 0.0;
    private double lastConveyorPositionRot = 0.0;
    private String feedState = "Idle";
    private final ShooterFeedGate feedGate = new ShooterFeedGate();

    public ShootThreeThenLowerArmAndFeedCommand(
        ShooterFlywheelSubsystem shooter,
        ConveyorSubsystem conveyor,
        IntakeArmSubsystem intakeArm,
        DoubleSupplier rpmSupplier
    ) {
        this.shooter = shooter;
        this.conveyor = conveyor;
        this.intakeArm = intakeArm;
        this.rpmSupplier = rpmSupplier;

        addRequirements(shooter, conveyor, intakeArm);
    }

    @Override
    public void initialize() {
        stage = Stage.SHOOT_FIRST_THREE;
        fedConveyorRotations = 0.0;
        lastConveyorPositionRot = conveyor.getPositionRotations();
        feedGate.reset();

        conveyor.stop();
        feedState = "Seq_SpinningUpFirstThree";
        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putString("Shooter/FeedState", feedState);
        // SmartDashboard.putString("AutoShoot/State", feedState);
        // SmartDashboard.putString("Shooter/Seq/Stage", stage.name());
        // SmartDashboard.putNumber("Shooter/Seq/FedConveyorRot", fedConveyorRotations);
    }

    @Override
    public void execute() {
        shooter.setTargetRPM(rpmSupplier.getAsDouble());

        double feedPower = MathUtil.clamp(Constants.ShooterTune.CONVEYOR_FEED_POWER_DEFAULT, -1.0, 1.0);
        double holdPower = MathUtil.clamp(Constants.ShooterTune.CONVEYOR_HOLD_POWER_DEFAULT, -1.0, 1.0);

        int firstFuelCount = Math.max(0, Constants.ShooterTune.SHOOT_THREE_FIRST_FUEL_COUNT_DEFAULT);
        double rotationsPerFuel = Math.max(
            1e-4,
            Constants.ShooterTune.SHOOT_THREE_CONVEYOR_ROTATIONS_PER_FUEL_DEFAULT
        );
        double requiredFirstStageRotations = firstFuelCount * rotationsPerFuel;
        double armDownSetpointRot = Constants.ShooterTune.SHOOT_THREE_ARM_DOWN_SETPOINT_ROT_DEFAULT;
        double armToleranceRot =
            Math.max(0.0, Constants.ShooterTune.SHOOT_THREE_ARM_TOLERANCE_ROT_DEFAULT);

        boolean usingBoost = shooter.isUsingBoost();
        boolean canFeed = feedGate.shouldFeed(shooter);
        boolean feedingThisCycle = false;

        if (stage == Stage.SHOOT_FIRST_THREE && firstFuelCount == 0) {
            stage = Stage.LOWER_ARM;
        }

        switch (stage) {
            case SHOOT_FIRST_THREE:
                if (canFeed) {
                    conveyor.run(feedPower);
                    feedingThisCycle = true;
                    feedState = "Seq_FeedingFirstThree";
                } else {
                    conveyor.run(holdPower);
                    feedState = usingBoost ? "Seq_BoostingFirstThree" : "Seq_SpinningUpFirstThree";
                }

                if (fedConveyorRotations >= requiredFirstStageRotations) {
                    stage = Stage.LOWER_ARM;
                    feedGate.reset();
                    conveyor.run(holdPower);
                    feedState = "Seq_LoweringArm";
                }
                break;

            case LOWER_ARM:
                feedGate.reset();
                intakeArm.setPosition(armDownSetpointRot);
                conveyor.run(holdPower);
                feedState = "Seq_LoweringArm";

                if (Math.abs(intakeArm.getPosition() - armDownSetpointRot) <= armToleranceRot) {
                    stage = Stage.FEED_MORE;
                    feedState = "Seq_FeedingAfterLower";
                }
                break;

            case FEED_MORE:
                intakeArm.setPosition(armDownSetpointRot);
                if (canFeed) {
                    conveyor.run(feedPower);
                    feedingThisCycle = true;
                    feedState = "Seq_FeedingAfterLower";
                } else {
                    conveyor.run(holdPower);
                    feedState = usingBoost ? "Seq_BoostingAfterLower" : "Seq_ReadyHoldingAfterLower";
                }
                break;
        }

        double currentConveyorPositionRot = conveyor.getPositionRotations();
        if (feedingThisCycle) {
            fedConveyorRotations += Math.abs(currentConveyorPositionRot - lastConveyorPositionRot);
        }
        lastConveyorPositionRot = currentConveyorPositionRot;

        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putString("Shooter/FeedState", feedState);
        // SmartDashboard.putString("AutoShoot/State", feedState);
        // SmartDashboard.putString("Shooter/Seq/Stage", stage.name());
        // SmartDashboard.putNumber("Shooter/Seq/FedConveyorRot", fedConveyorRotations);
    }

    @Override
    public void end(boolean interrupted) {
        feedGate.reset();
        conveyor.stop();
        shooter.stop();
        SmartDashboard.putString("Shooter/FeedState", "Idle");
        SmartDashboard.putString("AutoShoot/State", interrupted ? "Interrupted" : "Idle");
        SmartDashboard.putString("Shooter/Seq/Stage", "Idle");
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
