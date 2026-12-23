package org.firstinspires.ftc.teamcode.Config;
import com.acmerobotics.dashboard.config.Config;

import org.openftc.easyopencv.OpenCvCamera;

@Config
public final class TurretConfig {
    //tune these while in session.
    public static double Kp = 0.001;
    public static double Ki = 0.0;
    public static double Kd = 0.0;

    public static double ANGLE_TOLERANCE_DEG = 0.25;
    public static double INTEGRAL_ACTIVE_ZONE_DEG = 10.0;
    public static double MAX_POWER = 0.8;
    public static double MAX_I_POWER = 0.25;

    public static boolean INVERT_TURRET_DIRECTION = false;

    //Angle in radians outside of what we can turn to, remember that 0 for the encoder is facing forward.
    //Currently does not support angles greater than 2pi, we would have to add something else, or add a mechanical stop.
    public static double max = 5.14;
    public static double min = 0;
    //TICKS_PER_RADIAN should be tuned on the robot.
    public static double TICKS_PER_RADIAN = 500.0;
    //public static double TICKS_PER_STEP = 67;


    //Used when we calculate the difference between the robotX and the robotY
    public static double RED_HIVE_X;
    public static double BLUE_HIVE_X;
    //I forogt what these values actually are, just look at the visualizer or something.
    public static double RED_HIVE_Y;
    public static double BLUE_HIVE_Y;

    //Bang-bang turret controller tuning, don't use bang bang if what we have rn works.
    public static double BANG_BANG_DEADBAND = 20.0;
    public static double BANG_BANG_HYSTERESIS = 30.0;
    public static double BANG_BANG_POWER = 1;




    //dw too much about these. They don't matter as much as I originally thought.
    public static final double radius = 2.23607;
    public static double gearRatio = 14 / 55;
    public static double extP;

    public static double extI;
    public static double extD;
    public static double extF;
}
