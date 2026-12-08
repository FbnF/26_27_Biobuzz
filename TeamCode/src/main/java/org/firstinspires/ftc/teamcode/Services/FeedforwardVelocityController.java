package org.firstinspires.ftc.teamcode.Services;

import static org.firstinspires.ftc.teamcode.Config.FlywheelConfig.*;

/**
 * Feedforward + P controller. This is the one to start with.
 *
 *   volts = kS + kV * target            <- feedforward: does ~95% of the work, measured not tuned
 *         + kP * (target - velocity)    <- feedback: only corrects what feedforward missed
 *
 * Deliberately NO integral (kI). On a flywheel, kI winds up while the wheel is spinning up and
 * during every shot dip, then overshoots, so ball 2/3/4 leave faster than ball 1. Accurate
 * feedforward removes the steady-state error that kI is normally there to fix.
 */
public class FeedforwardVelocityController implements VelocityController {
    private double filteredTps = 0;
    private boolean hasReading = false;

    @Override
    public double calculate(double measuredTps, double targetTps, double dtSec, double maxVolts) {
        if (!hasReading) {
            filteredTps = measuredTps;
            hasReading = true;
        } else {
            filteredTps += VELOCITY_FILTER_ALPHA * (measuredTps - filteredTps);
        }

        if (targetTps == 0) return 0; // coast down, never brake a flywheel

        double ff = kS * Math.signum(targetTps) + kV * targetTps;
        double fb = kP * (targetTps - filteredTps);
        double limit = Math.min(maxVolts, MAX_VOLTS);
        return clip(ff + fb, -limit, limit);
    }

    @Override public double getEstimatedTps() { return filteredTps; }
    @Override public void reset() { hasReading = false; filteredTps = 0; }

    static double clip(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}
