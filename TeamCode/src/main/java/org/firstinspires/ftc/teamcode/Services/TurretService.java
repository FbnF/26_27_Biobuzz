package org.firstinspires.ftc.teamcode.Services;

import android.text.method.Touch;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Config.TurretConfig;

public class TurretService {

    private CRServo turretServo1;
    private CRServo turretServo2;
    private AnalogInput turretEncoder;

  //  private TouchSensor magneticLimitSwitch;

    private LLResult result;

    public double targetX;
    public double targetY;


    private double targetAngle = 0.0;    // turret radians, 0 = forward, CCW positive
    private double turretAngle = 0.0;    // turret radians, tracked across encoder wraps
    private double step = 0.0;
    private DcMotorEx quadEncoder;       // motor port that the A/B wires are plugged into
    private double startAngle = 0.0;     // turret angle from analog at init
    private int startCounts = 0;         // quadrature count at init (a software reset)
    private double stuckSeconds = 0.0;
    private boolean encoderFault = false;
    private double filteredVelocity = 0.0; // turret deg/s

    private final ElapsedTime timer = new ElapsedTime();
    private boolean turretInitialized = false;
    private double lastPower = 0.0;

    public boolean isRedSide;

    /** Start the turret near forward: analog only knows its place within one encoder turn. */
    public void initTurret(CRServo servo1, CRServo servo2, AnalogInput analogEncoder, DcMotorEx quad, boolean isRed) { //,TouchSensor limitSwitch
        quadEncoder = quad;
        turretServo1 = servo1;
        turretServo2 = servo2;
        turretEncoder = analogEncoder;
        //magneticLimitSwitch = limitSwitch;
      //  limelight = LL;
        stopTurret();
        startAngle = wrap(getEncoderRad() - TurretConfig.ZERO_OFFSET_RAD) * TurretConfig.gearRatio;
        startCounts = quadEncoder.getCurrentPosition();
        turretAngle = startAngle;
        stuckSeconds = 0.0;
        encoderFault = false;
        targetAngle = 0.0;
        filteredVelocity = 0.0;
        timer.reset();
        turretInitialized = true;
        isRedSide = isRed;
        if(isRed){
            //The non 2 positions are audience side
            targetX = TurretConfig.RED_HIVE_X;
            targetY = TurretConfig.RED_HIVE_Y;
        } else{
            targetX = TurretConfig.BLUE_HIVE_X_2;
            targetY = TurretConfig.BLUE_HIVE_Y_2;
        }
    }

    public void initTurretTuning(CRServo servo1, CRServo servo2, AnalogInput analogEncoder, DcMotorEx quad, boolean isRed, double red1xOS, double red1yOS, double blue2xOS,double blue2yOS) {
        quadEncoder = quad;
        turretServo1 = servo1;
        turretServo2 = servo2;
        turretEncoder = analogEncoder;
        //  limelight = LL;
        stopTurret();
        startAngle = wrap(getEncoderRad() - TurretConfig.ZERO_OFFSET_RAD) * TurretConfig.gearRatio;
        startCounts = quadEncoder.getCurrentPosition();
        turretAngle = startAngle;
        stuckSeconds = 0.0;
        encoderFault = false;
        targetAngle = 0.0;
        filteredVelocity = 0.0;
        timer.reset();
        turretInitialized = true;
        isRedSide = isRed;
        if(isRed){
            //The non 2 positions are audience side
            targetX = TurretConfig.RED_HIVE_X+red1xOS;
            targetY = TurretConfig.RED_HIVE_Y+red1yOS;
        } else{
            targetX = TurretConfig.BLUE_HIVE_X_2+blue2xOS;
            targetY = TurretConfig.BLUE_HIVE_Y_2+blue2yOS;
        }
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

    /** Call every loop. */
    public void updateTurret(double Y, boolean isPassive, boolean isShooting) {
        if (!turretInitialized) {
            return;
        }

        double dt = timer.seconds();
        timer.reset();


        //Switches after a cetrain point.
        if(Y > TurretConfig.SWITCHING_Y){
            if(isRedSide){
                targetX = TurretConfig.RED_HIVE_X_2;
                targetY = TurretConfig.RED_HIVE_Y_2;
            } else{

                targetX = TurretConfig.BLUE_HIVE_X_2;
                targetY = TurretConfig.BLUE_HIVE_Y_2;
            }
        } else{
            if(isRedSide){
                targetX = TurretConfig.RED_HIVE_X;
                targetY = TurretConfig.RED_HIVE_Y;
                //1 is audience side
            } else{
                targetX = TurretConfig.BLUE_HIVE_X;
                targetY = TurretConfig.BLUE_HIVE_Y;
            }
        }

        // Starting angle from analog, plus movement counted by quadrature
        double encoderTurns = getQuadCounts() / TurretConfig.QUAD_COUNTS_PER_REV;
        if (TurretConfig.INVERT_QUADRATURE) {
            encoderTurns = -encoderTurns;
        }
        /*
        if(!magneticLimitSwitch.isPressed()){
            double newAngle = startAngle + encoderTurns * 2.0 * Math.PI * TurretConfig.gearRatio;
            step = newAngle - turretAngle;
            turretAngle = newAngle;
        } else{
            step = 0.0 - turretAngle;
            turretAngle = 0.0;
        }*/

        double newAngle = startAngle + encoderTurns * 2.0 * Math.PI * TurretConfig.gearRatio;
        step = newAngle - turretAngle;
        turretAngle = newAngle;
        // Low-pass filtered velocity, because analog readings are noisy
        if (dt > 0.0) {
            double velocity = Math.toDegrees(step) / dt;
            filteredVelocity += TurretConfig.VELOCITY_FILTER * (velocity - filteredVelocity);
        }

        // Deliberately not wrapped: the turret must go the long way rather than cross the rear stop
        double errorDeg = Math.toDegrees(targetAngle - turretAngle);

        double power = 0.0;
        if (Math.abs(errorDeg) > TurretConfig.ANGLE_TOLERANCE_DEG) {
            double actKp;
            if(!isPassive){
                actKp = TurretConfig.Kp;
                if(!isShooting){
                    actKp = TurretConfig.KpMove;
                }
            } else{
                actKp = TurretConfig.KpPassive;
            }
            power = actKp * errorDeg
                    - TurretConfig.Kd * filteredVelocity
                    + TurretConfig.Ks * Math.signum(errorDeg);
            power = Range.clip(power, -TurretConfig.MAX_POWER, TurretConfig.MAX_POWER);
        }

        // Power the other way is allowed, so an overshoot can drive back inside hopefully.
        double pastMaxDeg = Math.toDegrees(turretAngle - TurretConfig.max);
        double pastMinDeg = Math.toDegrees(TurretConfig.min - turretAngle);
        if ((pastMaxDeg > 2.0 && power > 0) || (pastMinDeg > 2.0 && power < 0)) {
            power = 0;
        }
        // Far past a limit: force the turret to go the other way, back toward the allowed range.
        // Past max it must get negative power. Past min it must get positive power.
        if (pastMaxDeg > 15.0) {
            power = -Math.max(Math.abs(power), TurretConfig.Ks);
        } else if (pastMinDeg > 15.0) {
            power = Math.max(Math.abs(power), TurretConfig.Ks);
        }
        // Deadzone: the servos are held at 0, so no counts is not a fault.
        boolean inDeadzone = Y > 48.05 && Y < 93.14;
        if (inDeadzone) {
            power = 0.0;
        }
        // Safety: driving hard but no counts means the quadrature signal is missing or jammed
        stuckSeconds = (step == 0.0 && Math.abs(lastPower) > 0.15) ? stuckSeconds + dt : 0.0;
        if (stuckSeconds > 3) {
            encoderFault = true;
        }
        if (encoderFault) {
            power = 0.0;
        }
        lastPower = power;

        double servo1Power = TurretConfig.INVERT_TURRET_DIRECTION ? -power : power;
        double servo2Power = TurretConfig.INVERT_SERVO2_DIRECTION ? -servo1Power : servo1Power;

        //Deadzone
        if(inDeadzone){
            turretServo1.setPower(0);
            turretServo2.setPower(0);
        }else{
            turretServo1.setPower(servo1Power);
            turretServo2.setPower(servo2Power);
        }

    }








    public void updateTurretTuning(double Y,
                                   double red1xOS, double red1yOS,
                                   double red2xOS, double red2yOS,
                                   double blue1xOS,double blue1yOS,
                                   double blue2xOS,double blue2yOS) {
        if (!turretInitialized) {
            return;
        }

        double dt = timer.seconds();
        timer.reset();


        //Switches after a cetrain point.
        if(Y > TurretConfig.SWITCHING_Y){
            if(isRedSide){
                targetX = TurretConfig.RED_HIVE_X_2+red2xOS;
                targetY = TurretConfig.RED_HIVE_Y_2+red2yOS;
            } else{
                targetX = TurretConfig.BLUE_HIVE_X_2+blue2xOS;
                targetY = TurretConfig.BLUE_HIVE_Y_2+blue2yOS;
            }
        } else{
            if(isRedSide){
                targetX = TurretConfig.RED_HIVE_X+red1xOS;
                targetY = TurretConfig.RED_HIVE_Y+red1yOS;
            } else{
                targetX = TurretConfig.BLUE_HIVE_X+blue1xOS;
                targetY = TurretConfig.BLUE_HIVE_Y+blue1yOS;
            }
        }

        // Starting angle from analog, plus movement counted by quadrature
        double encoderTurns = getQuadCounts() / TurretConfig.QUAD_COUNTS_PER_REV;
        if (TurretConfig.INVERT_QUADRATURE) {
            encoderTurns = -encoderTurns;
        }
        double newAngle = startAngle + encoderTurns * 2.0 * Math.PI * TurretConfig.gearRatio;
        double step = newAngle - turretAngle;
        turretAngle = newAngle;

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

        // Powering the other way is allowed, so an overshoot can go back inside hopefully
        double pastMaxDeg = Math.toDegrees(turretAngle - TurretConfig.max);
        double pastMinDeg = Math.toDegrees(TurretConfig.min - turretAngle);
        if ((pastMaxDeg > 2.0 && power > 0) || (pastMinDeg > 2.0 && power < 0)) {
            power = 0.0;
        }
        // Far past a limit: force the turret to go the other way, back toward the allowed range.
        // Past max it must get negative power. Past min it must get positive power.
        if (pastMaxDeg > 15.0) {
            power = -Math.max(Math.abs(power), TurretConfig.Ks);
        } else if (pastMinDeg > 15.0) {
            power = Math.max(Math.abs(power), TurretConfig.Ks);
        }
        // Safety: driving hard but no counts means the quadrature signal is missing or jammed
        stuckSeconds = (step == 0.0 && Math.abs(lastPower) > 0.15) ? stuckSeconds + dt : 0.0;
        if (stuckSeconds > 3) {
            encoderFault = true;
        }
        if (encoderFault) {
            power = 0.0;
        }
        lastPower = power;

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

    /** Counts since init. */
    public int getQuadCounts() {
        return quadEncoder.getCurrentPosition() - startCounts;
    }

    public boolean hasEncoderFault() {
        return encoderFault;
    }

    public double getPower() {
        return lastPower;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public boolean isTurretInitialized() {
        return turretInitialized;
    }

    public double getRotationAngle(double robotX, double robotY, double robotHeading) {
        double dx;
        double dy = targetY - robotY;
        double blueOffset = ShooterService.getInstance().calculateInterprolateValue(robotX, TurretConfig.BLUE_ROBOT_X,TurretConfig.BLUE_HIVE_X_OFFSET, 5);
        double redOffset = ShooterService.getInstance().calculateInterprolateValue(robotX, TurretConfig.RED_ROBOT_X,TurretConfig.RED_HIVE_X_OFFSET, 5);
        if (isRedSide) dx = (targetX-redOffset) - robotX;
        else dx = (targetX-blueOffset) - robotX;

        if (dx == 0.0 && dy == 0.0) {
            return 0.0;
        }

        // wrap() gives -180..+180 deg, but the turret travels from min to max.
        // If the nearest angle is below min, add one full turn to get the reachable one.
        double angle = wrap(Math.atan2(dy, dx) - robotHeading);
        if (angle < TurretConfig.min) {
            angle += 2.0 * Math.PI;
        }
        return Range.clip(angle, TurretConfig.min, TurretConfig.max);
    }
    public double getTargetX(boolean isRedSide, double robotX){
        double dx;
        double blueOffset =ShooterService.getInstance().calculateInterprolateValue(robotX, TurretConfig.BLUE_ROBOT_X,TurretConfig.BLUE_HIVE_X_OFFSET, 5);
        double redOffset =ShooterService.getInstance().calculateInterprolateValue(robotX, TurretConfig.RED_ROBOT_X,TurretConfig.RED_HIVE_X_OFFSET, 5);
        if (isRedSide) dx = (targetX + redOffset) - robotX;
        else dx = (targetX-blueOffset) - robotX;
        return dx;
    }

    private static double wrap(double radians) {
        while (radians > Math.PI) radians -= 2.0 * Math.PI;
        while (radians < -Math.PI) radians += 2.0 * Math.PI;
        return radians;
    }
}