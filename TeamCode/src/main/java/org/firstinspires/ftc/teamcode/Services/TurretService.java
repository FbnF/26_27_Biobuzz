package org.firstinspires.ftc.teamcode.Services;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Config.TurretConfig;

public class TurretService {

    // Only reset PID history when the target jumps by more than this threshold
    private static final double PID_RESET_THRESHOLD_RAD = Math.toRadians(15.0);

    private CRServo turretServo1;
    private CRServo turretServo2;
    private AnalogInput turretEncoder;

    private double targetAngle = 0.0;

    private double lastError = 0.0;
    private double integralSum = 0.0;
    private boolean pidInitialized = false;
    private final ElapsedTime pidTimer = new ElapsedTime();

    private boolean turretInitialized = false;

    public void initTurret(CRServo servo1, CRServo servo2, AnalogInput analogEncoder) {
        turretServo1 = servo1;
        turretServo2 = servo2;
        turretEncoder = analogEncoder;

        stopTurret();
        targetAngle = Range.clip(0.0, TurretConfig.min, TurretConfig.max);
        pidTimer.reset();
        turretInitialized = true;
    }

    public void setTargetAngle(double radians) {
        double clamped = Range.clip(radians, TurretConfig.min, TurretConfig.max);

        if (Math.abs(clamped - targetAngle) > PID_RESET_THRESHOLD_RAD) {
            resetPid();
        }

        targetAngle = clamped;
    }

    public void updateTurret() {
        if (!turretInitialized) {
            return;
        }

        double dt = pidTimer.seconds();
        pidTimer.reset();

        double currentAngle = getCurrentAngle();
        double errorDeg = Math.toDegrees(targetAngle - currentAngle);
        double absErrorDeg = Math.abs(errorDeg);

        double power;
        if (absErrorDeg <= TurretConfig.ANGLE_TOLERANCE_DEG) {
            power = 0.0;
            integralSum = 0.0;
            lastError = errorDeg;
        } else {
            if (pidInitialized && Math.copySign(1.0, errorDeg) != Math.copySign(1.0, lastError)) {
                integralSum = 0.0;
            }

            double pTerm = errorDeg * TurretConfig.Kp;

            if (absErrorDeg < TurretConfig.INTEGRAL_ACTIVE_ZONE_DEG && dt > 0.0) {
                integralSum += errorDeg * dt;
            }
            double iTerm = Range.clip(
                    integralSum * TurretConfig.Ki,
                    -TurretConfig.MAX_I_POWER,
                    TurretConfig.MAX_I_POWER
            );

            double dTerm = 0.0;
            if (pidInitialized && dt > 0.0) {
                dTerm = ((errorDeg - lastError) / dt) * TurretConfig.Kd;
            }

            power = Range.clip(pTerm + iTerm + dTerm, -TurretConfig.MAX_POWER, TurretConfig.MAX_POWER);
        }

        double servo1Power = TurretConfig.INVERT_TURRET_DIRECTION ? -power : power;
        double servo2Power = TurretConfig.INVERT_SERVO2_DIRECTION ? -servo1Power : servo1Power;

        turretServo1.setPower(servo1Power);
        turretServo2.setPower(servo2Power);

        lastError = errorDeg;
        pidInitialized = true;
    }

    private void resetPid() {
        integralSum = 0.0;
        lastError = 0.0;
        pidInitialized = false;
    }

    public void stopTurret() {
        if (turretServo1 != null) {
            turretServo1.setPower(0.0);
        }
        if (turretServo2 != null) {
            turretServo2.setPower(0.0);
        }
        resetPid();
    }

    public boolean atTarget() {
        return Math.abs(Math.toDegrees(targetAngle - getCurrentAngle())) <= TurretConfig.ANGLE_TOLERANCE_DEG;
    }

    public double getEncoderVoltage() {
        if (turretEncoder == null) {
            return 0.0;
        }
        return turretEncoder.getVoltage();
    }

    public double getCurrentAngle() {
        double fraction = Range.clip(getEncoderVoltage() / TurretConfig.MAX_ANALOG_VOLTS, 0.0, 1.0);
        double rawAngle = fraction * (2.0 * Math.PI);
        if (TurretConfig.INVERT_ENCODER_DIRECTION) {
            rawAngle = (2.0 * Math.PI) - rawAngle;
        }

        double calibrated = rawAngle - TurretConfig.ZERO_OFFSET_RAD;
        while (calibrated > Math.PI) calibrated -= 2.0 * Math.PI;
        while (calibrated < -Math.PI) calibrated += 2.0 * Math.PI;

        return calibrated;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public boolean isTurretInitialized() {
        return turretInitialized;
    }

    public double getRotationAngle(double robotX, double robotY, double robotHeading, boolean isRed) {
        double targetX = isRed ? TurretConfig.RED_HIVE_X : TurretConfig.BLUE_HIVE_X;
        double targetY = isRed ? TurretConfig.RED_HIVE_Y : TurretConfig.BLUE_HIVE_Y;

        double dx = targetX - robotX;
        double dy = targetY - robotY;

        if (dx == 0.0 && dy == 0.0) {
            return Range.clip(0.0, TurretConfig.min, TurretConfig.max);
        }

        double fieldAngleToTarget = Math.atan2(dy, dx);
        double relativeAngle = fieldAngleToTarget - robotHeading;

        while (relativeAngle > Math.PI) relativeAngle -= 2.0 * Math.PI;
        while (relativeAngle < -Math.PI) relativeAngle += 2.0 * Math.PI;

        return Range.clip(relativeAngle, TurretConfig.min, TurretConfig.max);
    }
}