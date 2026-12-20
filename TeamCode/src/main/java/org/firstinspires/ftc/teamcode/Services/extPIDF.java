package org.firstinspires.ftc.teamcode.Services;

import com.qualcomm.robotcore.hardware.DcMotorEx;


public class extPIDF {

    private static final double FULL_SCALE = 32767.0;
    private static final double MAX_I_OUTPUT = 0.25 * FULL_SCALE;
    private static final double VELOCITY_FILTER_ALPHA = 0.3;
    private static final double NANOS_PER_SECOND = 1e9;

    // PID state
    private long previousTime = 0;
    private double prevError = 0;
    private double integral = 0;
    private boolean hasPrevious = false;

    private long lastPos = 0;
    private long lastT = 0;
    private double filteredVel = 0;
    private boolean hasVelocity = false;

    public void reset() {
        previousTime = 0;
        prevError = 0;
        integral = 0;
        hasPrevious = false;
        lastPos = 0;
        lastT = 0;
        filteredVel = 0;
        hasVelocity = false;
    }

    public double getVelocityTPS() {
        return filteredVel;
    }


    public double estimateVelocityTPS(DcMotorEx motor) {
        long pos = motor.getCurrentPosition();
        long t = System.nanoTime();
        if (!hasVelocity) {
            lastPos = pos;
            lastT = t;
            hasVelocity = true;
            return filteredVel;
        }
        long dtNanos = t - lastT;
        if (dtNanos <= 0) return filteredVel;
        double vel = (pos - lastPos) / (dtNanos / NANOS_PER_SECOND);
        lastPos = pos;
        lastT = t;
        filteredVel += VELOCITY_FILTER_ALPHA * (vel - filteredVel);
        return filteredVel;
    }

    public double loopPIDF(DcMotorEx motor, double desiredTPS, double currTPS, double kP, double kI, double kD, double kF) {
        long now = System.nanoTime();
        double error = desiredTPS - currTPS;
        if (!Double.isFinite(error)) error = 0;

        double P = kP * error;
        double I = 0;
        double D = 0;

        if (hasPrevious) {
            double dt = (now - previousTime) / 1e9;
            if (dt > 1e-6) {
                if (kI != 0) {
                    integral += error * dt;
                    I = kI * integral;
                    if (I > MAX_I_OUTPUT) {
                        I = MAX_I_OUTPUT;
                        integral = I / kI;
                    } else if (I < -MAX_I_OUTPUT) {
                        I = -MAX_I_OUTPUT;
                        integral = I / kI;
                    }
                } else {
                    integral = 0;
                }
                D = kD * (error - prevError) / dt;
            }
        } else {
            hasPrevious = true;
        }

        previousTime = now;
        prevError = error;

        double output = kF * desiredTPS + P + I + D;
        double power = output / FULL_SCALE;
        if (!Double.isFinite(power)) power = 0;
        if (power > 1.0) power = 1.0;
        else if (power < -1.0) power = -1.0;

        motor.setPower(power);
        return power;
    }
}
