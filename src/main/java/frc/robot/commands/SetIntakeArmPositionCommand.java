package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeArmSubsystem;

public class SetIntakeArmPositionCommand extends Command {

    private final IntakeArmSubsystem intakeArm;
    private final DoubleSupplier targetPositionDegreesSupplier;

    public SetIntakeArmPositionCommand(
        IntakeArmSubsystem intakeArm,
        DoubleSupplier targetPositionDegreesSupplier
    ) {
        this.intakeArm = intakeArm;
        this.targetPositionDegreesSupplier = targetPositionDegreesSupplier;
        addRequirements(intakeArm);
    }

    public SetIntakeArmPositionCommand(IntakeArmSubsystem intakeArm, double targetPositionDegrees) {
        this(intakeArm, () -> targetPositionDegrees);
    }

    @Override
    public void initialize() {
        intakeArm.setPositionDegrees(targetPositionDegreesSupplier.getAsDouble());
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
