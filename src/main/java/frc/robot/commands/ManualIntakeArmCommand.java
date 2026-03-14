package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeArmSubsystem;

public class ManualIntakeArmCommand extends Command {

    private final IntakeArmSubsystem intakeArm;
    private final DoubleSupplier rightYSupplier;
    private final DoubleSupplier manualScaleSupplier;
    private final double deadband;

    public ManualIntakeArmCommand(
        IntakeArmSubsystem intakeArm,
        DoubleSupplier rightYSupplier,
        double deadband,
        DoubleSupplier manualScaleSupplier
    ) {
        this.intakeArm = intakeArm;
        this.rightYSupplier = rightYSupplier;
        this.manualScaleSupplier = manualScaleSupplier;
        this.deadband = deadband;
        addRequirements(intakeArm);
    }

    public ManualIntakeArmCommand(
        IntakeArmSubsystem intakeArm,
        DoubleSupplier rightYSupplier,
        double deadband,
        double manualScale
    ) {
        this(intakeArm, rightYSupplier, deadband, () -> manualScale);
    }

    @Override
    public void execute() {
        double manualPercent = applyDeadband(-rightYSupplier.getAsDouble()) * manualScaleSupplier.getAsDouble();

        if (Math.abs(manualPercent) > 0.0) {
            intakeArm.manualMove(manualPercent);
        } else {
            intakeArm.setPosition(intakeArm.getPosition());
        }
    }

    @Override
    public void end(boolean interrupted) {
        intakeArm.setPosition(intakeArm.getPosition());
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    private double applyDeadband(double value) {
        return Math.abs(value) < deadband ? 0.0 : value;
    }
}
