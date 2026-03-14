package frc.robot.commands;

import java.util.Arrays;
import java.util.function.Consumer;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.Constants;
import frc.robot.FieldGeometry;
import frc.robot.LimelightHelpers;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class AlignToFuelHubCommand extends Command {

    private record HubCenterAimMeasurement(double centerErrorDeg, int visibleHubTagCount) {
        private static final HubCenterAimMeasurement EMPTY =
            new HubCenterAimMeasurement(Double.NaN, 0);

        private boolean isValid() {
            return Double.isFinite(centerErrorDeg);
        }
    }

    private static final double TX_TOLERANCE_DEG = 1.0;
    private static final int REQUIRED_STABLE_CYCLES = 5;
    private static final double MAX_ROT_RAD_PER_SEC = 5.0;
    private static final double DIRECT_AIM_LATCH_SEC = 0.10;
    private static final String FRONT_LIMELIGHT = Constants.Vision.Front.LIMELIGHT_NAME;

    private final CommandSwerveDrivetrain drivetrain;
    private final Consumer<Boolean> hubTagStatusConsumer;
    private final Runnable clearLedAction;
    private final PIDController txPid = new PIDController(0.06, 0.0, 0.001);

    private final SwerveRequest.FieldCentric holdAndTurnRequest =
        new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private int stableCycles = 0;
    private int[] hubTagIds = new int[0];
    private double lastGoodDirectCenterErrorDeg = Double.NaN;
    private double lastGoodDirectCenterTimestampSec = Double.NEGATIVE_INFINITY;

    public AlignToFuelHubCommand(CommandSwerveDrivetrain drivetrain) {
        this(drivetrain, ignored -> {}, () -> {});
    }

    public AlignToFuelHubCommand(
        CommandSwerveDrivetrain drivetrain,
        Consumer<Boolean> hubTagStatusConsumer,
        Runnable clearLedAction
    ) {
        this.drivetrain = drivetrain;
        this.hubTagStatusConsumer = hubTagStatusConsumer;
        this.clearLedAction = clearLedAction;
        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        stableCycles = 0;

        txPid.reset();

        hubTagIds = FieldGeometry.getFuelHubTagIds();
        lastGoodDirectCenterErrorDeg = Double.NaN;
        lastGoodDirectCenterTimestampSec = Double.NEGATIVE_INFINITY;
        LimelightHelpers.SetFiducialIDFiltersOverride(FRONT_LIMELIGHT, hubTagIds);

        SmartDashboard.putString("AutoShoot/State", "Aligning");
    }

    @Override
    public void execute() {
        Pose2d robotPose = drivetrain.getPose();
        Translation2d hubCenter = FieldGeometry.getFuelHubCenter();
        double distanceMeters = robotPose.getTranslation().getDistance(hubCenter);
        double nowSec = Timer.getFPGATimestamp();
        double omega;
        HubCenterAimMeasurement directMeasurement = getDirectHubCenterAimMeasurement(robotPose, hubCenter);
        boolean usingLatchedDirectAim = false;
        hubTagStatusConsumer.accept(directMeasurement.isValid());

        if (directMeasurement.isValid()) {
            double centerErrorDeg = directMeasurement.centerErrorDeg();
            lastGoodDirectCenterErrorDeg = centerErrorDeg;
            lastGoodDirectCenterTimestampSec = nowSec;
            omega = MathUtil.clamp(
                txPid.calculate(centerErrorDeg, 0.0),
                -MAX_ROT_RAD_PER_SEC,
                MAX_ROT_RAD_PER_SEC
            );

            // Realtime dashboard publishing disabled to reduce loop overflows.
            // SmartDashboard.putString(
            //     "AutoShoot/AlignSource",
            //     directMeasurement.visibleHubTagCount() >= 2
            //         ? "LimelightHubCenterRawMultiTag"
            //         : "LimelightHubCenterRawSingleTag"
            // );
            // SmartDashboard.putNumber("AutoShoot/AlignTxDeg", centerErrorDeg);
            // SmartDashboard.putNumber("AutoShoot/AlignErrorDeg", centerErrorDeg);

            if (Math.abs(centerErrorDeg) <= TX_TOLERANCE_DEG) {
                stableCycles++;
            } else {
                stableCycles = 0;
            }
        } else if (Double.isFinite(lastGoodDirectCenterErrorDeg)
                && (nowSec - lastGoodDirectCenterTimestampSec) <= DIRECT_AIM_LATCH_SEC) {
            usingLatchedDirectAim = true;
            omega = MathUtil.clamp(
                txPid.calculate(lastGoodDirectCenterErrorDeg, 0.0),
                -MAX_ROT_RAD_PER_SEC,
                MAX_ROT_RAD_PER_SEC
            );

            // Realtime dashboard publishing disabled to reduce loop overflows.
            // SmartDashboard.putString("AutoShoot/AlignSource", "LimelightHubCenterRawLatched");
            // SmartDashboard.putNumber("AutoShoot/AlignTxDeg", lastGoodDirectCenterErrorDeg);
            // SmartDashboard.putNumber("AutoShoot/AlignErrorDeg", lastGoodDirectCenterErrorDeg);

            if (Math.abs(lastGoodDirectCenterErrorDeg) <= TX_TOLERANCE_DEG) {
                stableCycles++;
            } else {
                stableCycles = 0;
            }
        } else {
            omega = 0.0;
            stableCycles = 0;
        }

        drivetrain.setControl(
            holdAndTurnRequest
                .withVelocityX(0.0)
                .withVelocityY(0.0)
                .withRotationalRate(omega)
        );

        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putNumber("AutoShoot/HubDistanceMeters", distanceMeters);
        // SmartDashboard.putNumber(
        //     "AutoShoot/AlignDirectVisibleTagCount",
        //     directMeasurement.visibleHubTagCount()
        // );
        // SmartDashboard.putBoolean("AutoShoot/AlignDirectLatched", usingLatchedDirectAim);
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
        clearLedAction.run();
        LimelightHelpers.SetFiducialIDFiltersOverride(FRONT_LIMELIGHT, new int[0]);
        SmartDashboard.putString("AutoShoot/State", "Idle");
    }

    @Override
    public boolean isFinished() {
        return stableCycles >= REQUIRED_STABLE_CYCLES;
    }

    private HubCenterAimMeasurement getDirectHubCenterAimMeasurement(
        Pose2d robotPose,
        Translation2d hubCenter
    ) {
        double[] bestCenterErrorsByTag = new double[hubTagIds.length];
        double[] bestAreasByTag = new double[hubTagIds.length];
        Arrays.fill(bestCenterErrorsByTag, Double.NaN);
        Arrays.fill(bestAreasByTag, Double.NEGATIVE_INFINITY);

        for (LimelightHelpers.RawFiducial rawFiducial
                : LimelightHelpers.getRawFiducials(FRONT_LIMELIGHT)) {
            if (!Double.isFinite(rawFiducial.txnc)) {
                continue;
            }

            for (int i = 0; i < hubTagIds.length; i++) {
                if (rawFiducial.id != hubTagIds[i]) {
                    continue;
                }

                Pose2d tagPose = FieldGeometry.FIELD_LAYOUT.getTagPose(rawFiducial.id)
                    .map(tag -> tag.toPose2d())
                    .orElse(null);
                if (tagPose == null) {
                    break;
                }

                double tagHeading = Math.atan2(
                    tagPose.getY() - robotPose.getY(),
                    tagPose.getX() - robotPose.getX()
                );
                double centerHeading = Math.atan2(
                    hubCenter.getY() - robotPose.getY(),
                    hubCenter.getX() - robotPose.getX()
                );
                double tagToCenterOffsetDeg = Math.toDegrees(
                    MathUtil.angleModulus(centerHeading - tagHeading)
                );
                double estimatedCenterErrorDeg = rawFiducial.txnc + tagToCenterOffsetDeg;

                if (!Double.isFinite(bestCenterErrorsByTag[i]) || rawFiducial.ta > bestAreasByTag[i]) {
                    bestCenterErrorsByTag[i] = estimatedCenterErrorDeg;
                    bestAreasByTag[i] = rawFiducial.ta;
                }
                break;
            }
        }

        int visibleHubTagCount = 0;
        double totalCenterErrorDeg = 0.0;
        for (double centerErrorDeg : bestCenterErrorsByTag) {
            if (!Double.isFinite(centerErrorDeg)) {
                continue;
            }

            visibleHubTagCount++;
            totalCenterErrorDeg += centerErrorDeg;
        }

        if (visibleHubTagCount == 0) {
            return HubCenterAimMeasurement.EMPTY;
        }

        return new HubCenterAimMeasurement(
            totalCenterErrorDeg / visibleHubTagCount,
            visibleHubTagCount
        );
    }
}
