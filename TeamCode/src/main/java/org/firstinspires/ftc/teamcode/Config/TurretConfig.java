package org.firstinspires.ftc.teamcode.Config;

import com.acmerobotics.dashboard.config.Config;

@Config
public final class TurretConfig {
    // Tune these while in session
    public static double Kp = 0.015;
    public static double Ki = 0.0;
    public static double Kd = 0.0005;

    public static double ANGLE_TOLERANCE_DEG = 0.5;
    public static double INTEGRAL_ACTIVE_ZONE_DEG = 10.0;
    public static double MAX_POWER = 0.8;
    public static double MAX_I_POWER = 0.25;

    public static boolean INVERT_TURRET_DIRECTION = false;
    public static boolean INVERT_SERVO2_DIRECTION = false;
    public static boolean INVERT_ENCODER_DIRECTION = false;

    // Eastloop analog encoder settings (0 - 3.3V for a full 2*PI turn)
    public static double MAX_ANALOG_VOLTS = 3.3;
    public static double ZERO_OFFSET_RAD = 0.0;

    // Allowed turret angle bounds in radians (0 = straight forward)
    public static double min = -Math.PI;
    public static double max = Math.PI;

    // Target coordinates (e.g., Blue Hive)
    public static double RED_HIVE_X = 0.0;
    public static double RED_HIVE_Y = 0.0;
    public static double BLUE_HIVE_X = 62.33;
    public static double BLUE_HIVE_Y = 42.9;

    // Optional reference values
    public static final double radius = 2.23607;
    public static double gearRatio = 14.0 / 55.0;
}