package org.firstinspires.ftc.teamcode.Services;

import static org.firstinspires.ftc.teamcode.Config.FlywheelConfig.*;

/**
 * "State space" for a flywheel. A flywheel has one state (its speed), so the matrices are just
 * numbers and this fits on one screen.
 *
 * Model (from FlywheelCharacterization):  kA * dv/dt = volts - kS - kV * v
 * Discretized over one loop (dt):         v[k+1] = a * v[k] + b * (volts - kS)
 *     a = e^(-kV/kA * dt),  b = (1 - a) / kV
 *
 * Two parts:
 *  1. Kalman filter: blends "what the model predicts the speed is, given the volts we applied"
 *     with "what the encoder says". Smoother than a low-pass filter AND with less lag, because
 *     the model already knows the wheel is speeding up. A 28-count encoder is noisy, so this is
 *     the part that actually helps.
 *  2. LQR: picks the feedback gain for you from two plain-English numbers ("how much error do
 *     I tolerate" vs "how many volts may I spend"), instead of guessing kP.
 *
 * Honest note: the output is still feedforward + (gain * error). It is a better way to choose
 * the gain and filter, not magic. Get FeedforwardVelocityController working first.
 */
public class StateSpaceVelocityController implements VelocityController {
    private double xHat = 0;       // estimated speed, TPS
    private double pCov = 1e6;     // estimate uncertainty (TPS^2); large = "don't know yet"
    private double lastVolts = 0;  // what we actually applied last loop
    private boolean started = false;

    // Gains depend on dt and on the config tuning; cache them and recompute when either changes.
    private double cachedDt = -1, cachedKv, cachedKa, cachedTolerance, cachedEffort;
    private double a, b, lqrK;

    @Override
    public double calculate(double measuredTps, double targetTps, double dtSec, double maxVolts) {
        if (kV <= 0 || kA <= 0) {
            throw new IllegalStateException("StateSpaceVelocityController needs kV and kA from characterization");
        }
        dtSec = Math.max(dtSec, 1e-3);
        boolean changed = Math.abs(dtSec - cachedDt) > 0.002
                || kV != cachedKv || kA != cachedKa
                || LQR_TPS_TOLERANCE != cachedTolerance || LQR_VOLT_EFFORT != cachedEffort;
        if (changed) recomputeGains(dtSec);

        if (!started) {
            xHat = measuredTps;
            started = true;
        } else {
            // --- Kalman predict: push last loop's applied volts through the model ---
            double effective = lastVolts == 0 ? 0 : lastVolts - kS * Math.signum(lastVolts);
            xHat = a * xHat + b * effective;
            double q = KALMAN_MODEL_STDDEV * KALMAN_MODEL_STDDEV;
            pCov = a * a * pCov + q;
            // --- Kalman correct: pull toward the encoder reading ---
            double r = KALMAN_SENSOR_STDDEV * KALMAN_SENSOR_STDDEV;
            double gain = pCov / (pCov + r);
            xHat += gain * (measuredTps - xHat);
            pCov *= (1 - gain);
        }

        double volts;
        if (targetTps == 0) {
            volts = 0;
        } else {
            // Feedforward that holds target at steady state, plus LQR feedback on the estimate.
            double ff = kS * Math.signum(targetTps) + kV * targetTps;
            double fb = lqrK * (targetTps - xHat);
            double limit = Math.min(maxVolts, MAX_VOLTS);
            volts = FeedforwardVelocityController.clip(ff + fb, -limit, limit);
        }
        lastVolts = volts;
        return volts;
    }

    private void recomputeGains(double dt) {
        cachedDt = dt;
        cachedKv = kV;
        cachedKa = kA;
        cachedTolerance = LQR_TPS_TOLERANCE;
        cachedEffort = LQR_VOLT_EFFORT;
        a = Math.exp(-kV / kA * dt);
        b = (1 - a) / kV;
        // Bryson's rule: cost = (err/tolerance)^2 + (volts/effort)^2
        double q = 1.0 / (LQR_TPS_TOLERANCE * LQR_TPS_TOLERANCE);
        double r = 1.0 / (LQR_VOLT_EFFORT * LQR_VOLT_EFFORT);
        // Scalar discrete Riccati equation, solved by iteration (converges in a few dozen steps).
        double p = q;
        for (int i = 0; i < 500; i++) {
            double next = q + a * a * p - (a * b * p) * (a * b * p) / (r + b * b * p);
            if (Math.abs(next - p) < 1e-12 * Math.max(1, p)) { p = next; break; }
            p = next;
        }
        lqrK = a * b * p / (r + b * b * p);
    }

    /** The feedback gain LQR chose, in volts per TPS. Compare it to a hand-tuned kP. */
    public double getLqrGain() { return lqrK; }

    @Override public double getEstimatedTps() { return xHat; }
    @Override public void reset() { started = false; pCov = 1e6; lastVolts = 0; cachedDt = -1; }
}
