package org.firstinspires.ftc.teamcode.Config;

import com.acmerobotics.dashboard.config.Config;

@Config
public final class TurretConfig {
    // Starting values, tune on the robot
    public static double Kp = 0.008;           // power per degree of error
    public static double Kd = 0.0003;          // power per deg/s of turret speed
    public static double Ks = 0.06;            // power needed to just start moving
    public static double VELOCITY_FILTER = 0.3; // 0..1, lower = smoother

    public static double ANGLE_TOLERANCE_DEG = 1.5;
    public static double MAX_POWER = 0.4;      // raise once it behaves

    public static boolean INVERT_TURRET_DIRECTION = true;
    public static boolean INVERT_SERVO2_DIRECTION = false;
    public static boolean INVERT_ENCODER_DIRECTION = true;

    public static double MAX_ANALOG_VOLTS = 3.3;
    // Raw encoder angle (radians) when the turret points straight forward
    public static double ZERO_OFFSET_RAD = 4.5;

    public static double QUAD_COUNTS_PER_REV = 4000.0; // per encoder turn
    public static boolean INVERT_QUADRATURE = false;

    // Turret turns per encoder turn.
    // 23.0 / 87.0 if the encoder turns with the 23T gear, 1.0 if it turns with the 87T turret gear.
    public static double gearRatio = 23.0 / 87.0;

    // Turret travel limits in radians (0 = forward)
    public static double min = Math.toRadians(-180.0);
    public static double max = Math.toRadians(105.0);
    public static double REAR_HYSTERESIS_DEG = 10.0;

    public static double RED_HIVE_X = 0.0;     // still a placeholder
    public static double RED_HIVE_Y = 0.0;
    public static double BLUE_HIVE_X = 81.24;
    public static double BLUE_HIVE_Y = 72.83;

    public static final double radius = 2.23607;
}