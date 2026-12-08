package org.firstinspires.ftc.teamcode.Services;

/** Something that turns (measured TPS, target TPS) into volts. Pure math, no hardware. */
public interface VelocityController {
    /**
     * @param measuredTps raw encoder velocity this loop
     * @param targetTps   desired wheel speed (0 = coast)
     * @param dtSec       time since the last call
     * @param maxVolts    most volts available right now (battery voltage)
     * @return volts to apply, already clipped to [-maxVolts, maxVolts]
     */
    double calculate(double measuredTps, double targetTps, double dtSec, double maxVolts);

    /** Best estimate of the true wheel speed (filtered). Use this for "ready" checks and graphs. */
    double getEstimatedTps();

    void reset();
}
