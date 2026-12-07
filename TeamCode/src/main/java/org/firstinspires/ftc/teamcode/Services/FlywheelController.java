package org.firstinspires.ftc.teamcode.Services;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Config.FlywheelConfig;

// Controls the flywheel's two motors. Both motors always get the same power.
// Speed is read from the main motor's encoder.
//
// We control the flywheel speed ourselves instead of using the motor's built in PIDF.
//
// The built in PIDF uses a percent of power, so when the battery is full the
// wheel spins faster than when the battery is low. Here we work in volts and
// divide by the battery voltage, so the speed stays the same.
//
// Each loop:
//   volts = feedforward + feedback
//   power = volts / battery voltage
//
// Feedforward (kS + kV * target) gets the wheel close to the right speed.
// Feedback fixes what is left over, like the slow down after each shot.
public class FlywheelController {

    private DcMotorEx mainMotor;
    private DcMotorEx secondMotor;
    private VoltageSensor voltageSensor;

    private double targetTps = 0;
    private double measuredTps = 0;   // speed straight from the encoder
    private double velocityTps = 0;   // speed we use for control
    private double appliedVolts = 0;
    private double batteryVolts = 12;
    private double lqrGain = 0;

    // PID
    private double integral = 0;

    // Kalman filter (state space mode)
    private double kalmanError = 1000;

    private ElapsedTime loopTimer = new ElapsedTime();
    private ElapsedTime voltageTimer = new ElapsedTime();
    private ElapsedTime readyTimer = new ElapsedTime();
    private boolean closeToTarget = false;

    public FlywheelController(HardwareMap hardwareMap) {
        mainMotor = hardwareMap.get(DcMotorEx.class, FlywheelConfig.MAIN_MOTOR_NAME);
        secondMotor = hardwareMap.get(DcMotorEx.class, FlywheelConfig.SECOND_MOTOR_NAME);

        if (FlywheelConfig.MAIN_MOTOR_REVERSED) {
            mainMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            mainMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        }
        if (FlywheelConfig.SECOND_MOTOR_REVERSED) {
            secondMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            secondMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        // We do the speed control ourselves. The encoder still works in this mode.
        mainMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        secondMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        mainMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        secondMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        batteryVolts = voltageSensor.getVoltage();
    }

    // Both motors always get the same power so they never fight each other
    private void setMotorPower(double power) {
        mainMotor.setPower(power);
        secondMotor.setPower(power);
    }

    public void setTargetTps(double newTarget) {
        if (newTarget != targetTps) {
            integral = 0;
        }
        targetTps = newTarget;
    }

    // Call this once every loop
    public void update() {
        // How long since the last loop, in seconds
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt > 0.1) {
            dt = 0.1;
        }
        if (dt < 0.002) {
            dt = 0.002;
        }

        // Reading the battery is slow, so only do it every so often
        if (voltageTimer.milliseconds() > FlywheelConfig.VOLTAGE_READ_PERIOD_MS) {
            double reading = voltageSensor.getVoltage();
            if (reading > 6) {
                batteryVolts = reading;
            }
            voltageTimer.reset();
        }

        measuredTps = mainMotor.getVelocity();

        // Flywheel off
        if (targetTps <= 0) {
            appliedVolts = 0;
            integral = 0;
            velocityTps = measuredTps;
            kalmanError = 1000;
            setMotorPower(0);
            closeToTarget = false;
            return;
        }

        double feedforward = FlywheelConfig.kS + FlywheelConfig.kV * targetTps;
        double feedback;

        if (FlywheelConfig.USE_STATE_SPACE) {
            updateKalmanFilter(dt);
            lqrGain = calculateLqrGain(dt);
            feedback = lqrGain * (targetTps - velocityTps);
        } else {
            velocityTps = measuredTps;
            double error = targetTps - measuredTps;

            if (Math.abs(error) < FlywheelConfig.I_ZONE) {
                integral = integral + error * dt;
            } else {
                integral = 0;
            }

            feedback = FlywheelConfig.kP * error + FlywheelConfig.kI * integral;
        }

        appliedVolts = feedforward + feedback;

        // Don't ask for more volts than the battery has
        double maxVolts = Math.min(FlywheelConfig.MAX_VOLTS, batteryVolts);
        if (appliedVolts > maxVolts) {
            appliedVolts = maxVolts;
        }
        // Never brake the flywheel backwards, just let it coast
        if (appliedVolts < 0) {
            appliedVolts = 0;
        }

        setMotorPower(appliedVolts / batteryVolts);

        updateReady();
    }

    // ---------------- State space ----------------
    //
    // The math model of the flywheel is:
    //   newSpeed = a * oldSpeed + b * (volts - kS)
    // a and b come from kV and kA.

    private double getA(double dt) {
        return Math.exp(-FlywheelConfig.kV / FlywheelConfig.kA * dt);
    }

    private double getB(double dt) {
        return (1 - getA(dt)) / FlywheelConfig.kV;
    }

    // The Kalman filter guesses the speed with the model, then corrects the guess
    // with the encoder. This gives a smoother speed than the encoder alone.
    private void updateKalmanFilter(double dt) {
        double a = getA(dt);
        double b = getB(dt);
        double modelNoise = FlywheelConfig.MODEL_STD_DEV * FlywheelConfig.MODEL_STD_DEV;
        double sensorNoise = FlywheelConfig.MEASUREMENT_STD_DEV * FlywheelConfig.MEASUREMENT_STD_DEV;

        // Step 1: guess the new speed using the volts we sent last loop
        double drivingVolts = appliedVolts - FlywheelConfig.kS;
        if (drivingVolts < 0) {
            drivingVolts = 0;
        }
        velocityTps = a * velocityTps + b * drivingVolts;
        kalmanError = a * kalmanError * a + modelNoise;

        // Step 2: move the guess toward what the encoder says
        double trustEncoder = kalmanError / (kalmanError + sensorNoise);
        velocityTps = velocityTps + trustEncoder * (measuredTps - velocityTps);
        kalmanError = (1 - trustEncoder) * kalmanError;
    }

    // LQR picks how hard to push back on speed error, using the model.
    // We repeat the same equation until the answer stops changing.
    private double calculateLqrGain(double dt) {
        double a = getA(dt);
        double b = getB(dt);
        double q = 1 / (FlywheelConfig.QELMS * FlywheelConfig.QELMS);
        double r = 1 / (FlywheelConfig.RELMS * FlywheelConfig.RELMS);

        double p = q;
        for (int i = 0; i < 200; i++) {
            double top = a * p * b;
            p = q + a * a * p - (top * top) / (r + b * b * p);
        }

        return (a * p * b) / (r + b * b * p);
    }

    // ---------------- Ready to shoot ----------------

    private void updateReady() {
        double error = Math.abs(targetTps - velocityTps);

        if (error <= FlywheelConfig.READY_TOL_TPS) {
            if (!closeToTarget) {
                // Just got close, start counting
                closeToTarget = true;
                readyTimer.reset();
            }
        } else {
            closeToTarget = false;
        }
    }

    // True when the wheel has been close to the target for READY_TIME_MS
    public boolean isReady() {
        if (targetTps <= 0) {
            return false;
        }
        if (!closeToTarget) {
            return false;
        }
        return readyTimer.milliseconds() >= FlywheelConfig.READY_TIME_MS;
    }

    public void stop() {
        targetTps = 0;
        setMotorPower(0);
    }

    public double getTargetTps() {
        return targetTps;
    }

    public double getMeasuredTps() {
        return measuredTps;
    }

    public double getVelocityTps() {
        return velocityTps;
    }

    public double getErrorTps() {
        return targetTps - velocityTps;
    }

    public double getAppliedVolts() {
        return appliedVolts;
    }

    public double getBatteryVolts() {
        return batteryVolts;
    }

    public double getLqrGain() {
        return lqrGain;
    }
}
