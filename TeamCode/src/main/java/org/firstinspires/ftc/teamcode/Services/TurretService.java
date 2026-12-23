package org.firstinspires.ftc.teamcode.Services;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Config.TurretConfig;


public class TurretService {

    //ALL THE CONFIG IS IN TurretConfig, look there for the configuration stuff.

    private CRServo TurretServo1;
    private CRServo TurretServo2;

    private DcMotorEx TurretEncoderMotor;

    private int targetTicks = 0;
    private double targetAngle = 0.0;

    private double lastError = 0.0;
    private double integralSum = 0.0;
    private boolean pidInitialized = false;
    private final ElapsedTime pidTimer = new ElapsedTime();

    private boolean turretInitialized = false;





    public void initTurret(CRServo servo1, CRServo servo2, DcMotorEx encoderMotor) {
        TurretServo1 = servo1;
        TurretServo2 = servo2;
        TurretEncoderMotor = encoderMotor;
        TurretServo2.setPower(0);
        TurretServo1.setPower(0);
        targetTicks = 0;
        targetAngle = 0.0;
        resetPid();
        pidTimer.reset();
        turretInitialized = true;
    }

    public void setTargetAngle(double radians) {
        double clamped = Math.max(TurretConfig.min, Math.min(TurretConfig.max, radians));
        if (Math.abs(clamped - targetAngle) > 1e-9) {
            resetPid();
        }
        targetAngle = clamped;
        setTargetTicks((int) Math.round(targetAngle * TurretConfig.TICKS_PER_RADIAN));
    }

    public void setTargetTicks(int ticks) {
        //the Math.round will give a long, the (int) is there to convert it. Do not remove
        int minTicks = (int) Math.round(TurretConfig.min * TurretConfig.TICKS_PER_RADIAN);
        int maxTicks = (int) Math.round(TurretConfig.max * TurretConfig.TICKS_PER_RADIAN);
        if (ticks < minTicks) {
            targetTicks = minTicks;
        } else if (ticks > maxTicks) {
            targetTicks = maxTicks;
        } else {
            targetTicks = ticks;
        }
    }


    public void updateTurret() {
        double dt = pidTimer.seconds();
        pidTimer.reset();

        double currentAngle = TurretEncoderMotor.getCurrentPosition() / TurretConfig.TICKS_PER_RADIAN;
        double error = Math.toDegrees(targetAngle - currentAngle);
        double absError = Math.abs(error);

        double power;
        if (absError <= TurretConfig.ANGLE_TOLERANCE_DEG) {
            power = 0.0;
            integralSum = 0.0;
            lastError = error;
        } else {
            if (pidInitialized && Math.copySign(1.0, error) != Math.copySign(1.0, lastError)) {
                //artifically resetting integral so that when the previous error doesn't have impact future ones,
            integralSum = 0.0;
        }


            //pid controller, use this to actually run the turret incase of like overshoot/slow turrent rotation speeds.
            double pTerm = error * TurretConfig.Kp;

            if (absError > TurretConfig.ANGLE_TOLERANCE_DEG && absError < TurretConfig.INTEGRAL_ACTIVE_ZONE_DEG  && dt > 0) {
                integralSum += error * dt;
            }
            double iTerm = Range.clip(integralSum * TurretConfig.Ki, -TurretConfig.MAX_I_POWER, TurretConfig.MAX_I_POWER);

            double dTerm = 0.0;
            if (pidInitialized && dt > 0) {
                dTerm = ((error - lastError) / dt) * TurretConfig.Kd;
            }

            power = Range.clip(pTerm + iTerm + dTerm, -TurretConfig.MAX_POWER, TurretConfig.MAX_POWER);

        }


        //The power is being inverted here because when tuning I want you to be able to change it on the fly. (also the compact if statements I really likes)
        TurretServo1.setPower(TurretConfig.INVERT_TURRET_DIRECTION ? -power : power);
        TurretServo2.setPower(TurretConfig.INVERT_TURRET_DIRECTION ? -power : power);
        lastError = error;
        pidInitialized = true;
    }





    //Does exactly what is says it does.
    private void resetPid() {
        integralSum = 0.0;
        lastError = 0.0;
        pidInitialized = false;
    }

    public void stopTurret() {
        TurretServo2.setPower(0);
        TurretServo1.setPower(0);
        resetPid();
    }




    //Might have to rethink this function.
    public boolean atTarget() {
        double currentAngle = TurretEncoderMotor.getCurrentPosition() / TurretConfig.TICKS_PER_RADIAN;
        return Math.abs(Math.toDegrees(targetAngle - currentAngle)) <= TurretConfig.ANGLE_TOLERANCE_DEG;
    }

    public int getTargetTicks() {
        return targetTicks;
    }

    public int getCurrentTicks() {
        //Probably not reading this correctly idk.

        return TurretEncoderMotor.getCurrentPosition();
    }


    //helper functions to help us later ig
    public double getTargetAngle() {
        return targetAngle;
    }

    public boolean isTurretInitialized() {
        return turretInitialized;
    }


    // This is currently setup for a robot c

    //https://www.desmos.com/calculator/zo74h63iup?lang=en
    public double GetRotationAngle(double robotX, double robotY, boolean isRed) {
        double diffX = Math.abs(isRed ? TurretConfig.RED_HIVE_X : TurretConfig.BLUE_HIVE_X - robotX);
        double diffY = Math.abs(isRed ? TurretConfig.RED_HIVE_Y : TurretConfig.BLUE_HIVE_Y - robotY);


        //Idk why this would ever happen can probably be removed but here it is just in case
        if (diffX == 0.0 && diffY == 0.0) {
            return TurretConfig.min;
        }


        double angleOfHive = Math.atan2(diffX, diffY);
        if (angleOfHive < TurretConfig.min) {
            return TurretConfig.min;
        }

        return Math.min(angleOfHive, TurretConfig.max);
    }

}
