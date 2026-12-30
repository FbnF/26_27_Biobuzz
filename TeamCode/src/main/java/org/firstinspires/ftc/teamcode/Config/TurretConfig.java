package org.firstinspires.ftc.teamcode.Config;

import com.acmerobotics.dashboard.config.Config;

import java.util.ArrayList;

@Config
public final class TurretConfig {
    // Starting values, tune on the robot
    public static double Kp = 0.0271;            // power per degree of error , SOTM
    public static double KpMove = 0.01; //dynamic aim
    public static double KpPassive = 0.009;     //power per degree of error static aim
    public static double Kd = 0.0003;          // power per deg/s of turret speed
    public static double Ks = 0.06;            // power needed to just start moving
    public static double VELOCITY_FILTER = 0.3; // 0..1, lower = smoother

    public static double ANGLE_TOLERANCE_DEG = 1.5;
    public static double MAX_POWER = 1.0;      // raise once it behaves

    public static boolean INVERT_TURRET_DIRECTION = true;
    public static boolean INVERT_SERVO2_DIRECTION = false;
    public static boolean INVERT_ENCODER_DIRECTION = true;

    public static double MAX_ANALOG_VOLTS = 3.3;
    // Raw encoder angle (radians) when the turret points straight forward
    public static double ZERO_OFFSET_RAD = 5.2588;
    //0.239

    public static double QUAD_COUNTS_PER_REV = 4000.0; // per encoder turn
    public static boolean INVERT_QUADRATURE = false;

    // Turret turns per encoder turn.
    // 23.0 / 87.0 if the encoder turns with the 23T gear, 1.0 if it turns with the 87T turret gear.
    public static double gearRatio = 23.0 / 87.0;

    // Turret travel limits in radians (0 = forward)
    public static double min = Math.toRadians(-10);
    public static double max = Math.toRadians(365);
    public static double REAR_HYSTERESIS_DEG = 10.0;




    /*
    public static int[] BLUE_HIVE_T1 = new int[]{
            38,39,40,41
    };
    public static int[] BLUE_HIVE_T2 = new int[]{
            42,43,44,45
    };
    public static int[] RED_HIVE_T1= new int[]{
            34,35,36,37
    };

    public static int[] RED_HIVE_T2= new int[]{
            30,31,32,33
    };*/



    public static double[] BLUE_HIVE_X_OFFSET = new  double[] {
            -4, -3, 12, 4, 3.5, 2, 0, -1,-3, -5
    };

    //Figure out where the point that it all goes wrong is then we just get rid of the ofsets there.
    public static double[] BLUE_ROBOT_X = new  double[] {
          8, 20, 35.5, 51, 63, 76, 84, 105, 120, 133.5
    };
    public static double[] RED_HIVE_X_OFFSET = new  double[] {
            2.5, 1, 0, -1, -2.5, -3.5
    };

    public static double[] RED_ROBOT_X = new  double[] {
            8, 37, 58, 79, 103, 133.5
    };



    public static double SWITCHING_Y = 70.11;


    public static double RED_HIVE_X = 58;
    public static double RED_HIVE_Y = 52;
    public static double RED_HIVE_X_2 = 58;
    public static double RED_HIVE_Y_2 = 88;
    //Was 84
    public static double BLUE_HIVE_X = 84;
    public static double BLUE_HIVE_Y = 52;
    public static double BLUE_HIVE_X_2 = 84;

    public static double BLUE_HIVE_Y_2 = 88;

    public static final double radius = 2.23607;
}