package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class ShooterFeedGate {

    private boolean feedLatched = false;
    private double feedStartSec = Double.NaN;

    public void reset() {
        feedLatched = false;
        feedStartSec = Double.NaN;
    }

    // Separate feed entry and exit behavior so the conveyor does not chatter
    // when shooter RPM hovers near the ready threshold.
    public boolean shouldFeed(ShooterFlywheelSubsystem shooter) {
        boolean pauseFeedWhileBoosting = shooter.shouldPauseFeedWhileBoosting();
        boolean readyToFeed = shooter.isReadyToFeed();
        boolean belowDropoutThreshold = shooter.isBelowFeedDropoutThreshold();
        double nowSec = Timer.getFPGATimestamp();

        if (feedLatched) {
            boolean minimumFeedWindowElapsed =
                Double.isFinite(feedStartSec)
                    && (nowSec - feedStartSec) >= Constants.ShooterTune.FEED_MIN_RUN_SEC_DEFAULT;
            if (minimumFeedWindowElapsed && belowDropoutThreshold) {
                reset();
            }
        } else if (readyToFeed) {
            feedLatched = true;
            feedStartSec = nowSec;
        }

        return feedLatched && !pauseFeedWhileBoosting;
    }

    public boolean isLatched() {
        return feedLatched;
    }
}
