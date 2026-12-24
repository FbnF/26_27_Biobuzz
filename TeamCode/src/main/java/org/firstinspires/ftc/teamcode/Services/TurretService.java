package org.firstinspires.ftc.teamcode.Services;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Config.TurretConfig;

public class TurretService {

    private CRServo turretServo1;
    private CRServo turretServo2;
    private AnalogInput turretEncoder;
    private DcMotorEx turretQuadEncoder;
    private int lastPosition = 0;

    private double targetAngle = 0.0;    // turret radians, 0 = forward, CCW positive
    private double turretAngle = 0.0;    // turret radians, tracked across encoder wraps
    private double lastEncoderRad = 0.0;
    private double filteredVelocity = 0.0; // turret deg/s

    private final ElapsedTime timer = new ElapsedTime();
    private boolean turretInitialized = false;

    /** The turret must be near straight forward when this is called (see gearRatio). */
    public void initTurret(CRServo servo1, CRServo servo2, AnalogInput analogEncoder, DcMotorEx quadEncoder) {
        turretServo1 = servo1;
        turretServo2 = servo2;
        turretEncoder = analogEncoder;
        turretQuadEncoder = quadEncoder;
        turretQuadEncoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        turretQuadEncoder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        lastPosition = 0;

        stopTurret();
        lastEncoderRad = getEncoderRad();
        turretAngle = wrap(lastEncoderRad - TurretConfig.ZERO_OFFSET_RAD) * TurretConfig.gearRatio;
        targetAngle = 0.0;
        filteredVelocity = 0.0;
        timer.reset();
        turretInitialized = true;
    }

    public void setTargetAngle(double radians) {
        double clamped = Range.clip(radians, TurretConfig.min, TurretConfig.max);

        // Hive almost directly behind: don't flip between the two end stops
        double edge = TurretConfig.max - Math.toRadians(TurretConfig.REAR_HYSTERESIS_DEG);
        if (Math.abs(clamped) > edge && Math.abs(targetAngle) > edge && clamped * targetAngle < 0) {
            return;
        }
        targetAngle = clamped;
    }

    /** Call every loop, so no encoder wrap is missed. */
    public void updateTurret() {
        if (!turretInitialized) {
            return;
        }

        double dt = timer.seconds();
        timer.reset();

        // Add up encoder movement, then convert to turret movement
        int currentPosition = turretQuadEncoder.getCurrentPosition();
        int deltaCounts = currentPosition - lastPosition;
        lastPosition = currentPosition;
        double step = (deltaCounts / 4000.0) * 2.0 * Math.PI;
        if (TurretConfig.INVERT_ENCODER_DIRECTION) {
            step = -step;
        }
        step *= TurretConfig.gearRatio;
        turretAngle += step;

        // Low-pass filtered velocity, because analog readings are noisy
        if (dt > 0.0) {
            double velocity = Math.toDegrees(step) / dt;
            filteredVelocity += TurretConfig.VELOCITY_FILTER * (velocity - filteredVelocity);
        }

        // Deliberately not wrapped: the turret must go the long way rather than cross the rear stop
        double errorDeg = Math.toDegrees(targetAngle - turretAngle);

        double power = 0.0;
        if (Math.abs(errorDeg) > TurretConfig.ANGLE_TOLERANCE_DEG) {
            power = TurretConfig.Kp * errorDeg
                    - TurretConfig.Kd * filteredVelocity
                    + TurretConfig.Ks * Math.signum(errorDeg);
            power = Range.clip(power, -TurretConfig.MAX_POWER, TurretConfig.MAX_POWER);
        }

        double servo1Power = TurretConfig.INVERT_TURRET_DIRECTION ? -power : power;
        double servo2Power = TurretConfig.INVERT_SERVO2_DIRECTION ? -servo1Power : servo1Power;

        turretServo1.setPower(servo1Power);
        turretServo2.setPower(servo2Power);
    }

    public void stopTurret() {
        if (turretServo1 != null) {
            turretServo1.setPower(0.0);
        }
        if (turretServo2 != null) {
            turretServo2.setPower(0.0);
        }
    }

    public boolean atTarget() {
        return Math.abs(Math.toDegrees(targetAngle - turretAngle)) <= TurretConfig.ANGLE_TOLERANCE_DEG;
    }

    public double getEncoderVoltage() {
        if (turretEncoder == null) {
            return 0.0;
        }
        return turretEncoder.getVoltage();
    }

    /** Raw encoder shaft angle, 0 to 2*PI. Use this to find ZERO_OFFSET_RAD. */
    public double getEncoderRad() {
        double fraction = Range.clip(getEncoderVoltage() / TurretConfig.MAX_ANALOG_VOLTS, 0.0, 1.0);
        double raw = fraction * 2.0 * Math.PI;
        return TurretConfig.INVERT_ENCODER_DIRECTION ? 2.0 * Math.PI - raw : raw;
    }

    public double getCurrentAngle() {
        return turretAngle;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public boolean isTurretInitialized() {
        return turretInitialized;
    }

    public double getRotationAngle(double robotX, double robotY, double robotHeading, boolean isRed) {
        double dx = (isRed ? TurretConfig.RED_HIVE_X : TurretConfig.BLUE_HIVE_X) - robotX;
        double dy = (isRed ? TurretConfig.RED_HIVE_Y : TurretConfig.BLUE_HIVE_Y) - robotY;

        if (dx == 0.0 && dy == 0.0) {
            return 0.0;
        }

        return Range.clip(wrap(Math.atan2(dy, dx) - robotHeading), TurretConfig.min, TurretConfig.max);
    }

    private static double wrap(double radians) {
        while (radians > Math.PI) radians -= 2.0 * Math.PI;
        while (radians < -Math.PI) radians += 2.0 * Math.PI;
        return radians;
    }
}