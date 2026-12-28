package org.firstinspires.ftc.teamcode.Config;

import com.acmerobotics.dashboard.config.Config;

@Config
public final class NEWShooterConfig {
    private NEWShooterConfig() {} // static-only

    // Existing values

    // ---------------- Controls / Limits ----------------
    public static double MIN_RANGE_IN = 10.0;    // ignore ranges under this (inches)
    public static double TPS_MIN_AUTO = 800.0;   // below this, AUTO stays off
    public static double TPS_TOL = 50.0;

    public static double TPS_MAX_MECH = 2800.0;  // absolute safety limit
    public static double TPS_MAX_AUTO = 2400.0;  // clamp used by AUT

    public static double kP = 300;
    public static double kI = 0.01;
    public static double kD = 20;
    public static double kF = 17.25;

    public static double openGate = 0.35;
    public static double CloseGate = 0.0;

    public static double blueTargetX = 84.17;
    public static double blueTargetY = 70.52;

    public static double redTargetX = 58.06;
    public static double redTargetY = 70.52;
    public static double redAUTargetX = 58.06;
    public static double redAUTargetY = 73;

    //public static long sndTiming = 40;
    //public static long trdTiming = 180; // not using currently
    public static long fourthTiming = 250;
    public static long endTiming = 4000;









/*
    // Physics model params
    public static double G = 9.81;
    public static double LAUNCH_DEG = 46.0;
    public static double TARGET_H_M = 0.984;
    public static double SHOOTER_H_M = 0.248;
    public static double WHEEL_RADIUS_M = 0.048;
    public static double EFFICIENCY = 0.30;
    public static double TICKS_PER_REV = 28.0;



    // Handoff sensor
    public static double HANDOFF_DISTANCE_MM = 107.0;


    // Auto Align Config
    public static boolean AUTO_ALIGN_ENABLED = true;
    public static double ALIGN_KP = 0.02;
    public static double ALIGN_KD = 0.00045;
    public static double ALIGN_MAX_TURN = 0.7;
    public static double ALIGN_MIN_TURN = 0.08;
    public static double ALIGN_ERR_DEADBAND_DEG = 0.25;
    public static double ALIGN_MAX_STALE_MS = 100;


 */
    // ---------------- Tag Group A Tables ----------------
    public static double[] DIST_IN_GROUP = new double[] {
        45.435, 49.077, 60.943, 63.5, 65.66, 68.067, 70, 78.072, 80.076, 100.15
    };//60.07
    public static double[] TPS_AT_DIST_GROUP = new double[] {
            910,    920,   950, 955,  970,   980, 983,    1025,   1035,   1110
    };//970
    public static double[] CNTServo = new double[] {
            0.3,    0.3,   0.3, 0.3,    0.3,   0.3, 0.3 , 0.5,    0.5,    0.6
    };//0.3
    public static double[] TransferPower = new double[] {
            0.5,   0.5,   0.5, 0.5,    0.5,   0.5,  0.5,  0.4,    0.4,    0.3
    };//0.5
    public static double[] FourthTransferPower = new double[] {
            0.7,    0.7,   0.7, 0.7,   0.7,   0.7,  0.65,  0.6,    0.6,    0.5
    };//0.7
    public static double[] IntakePower = new double[] {
            0.75,   0.75,   0.75,  0.75,  0.75,   0.75,  0.75,  0.65,    0.65,    0.50
    };
    /*
    public static double[] MIN_ANGLE_GROUP_A = new double[] {
            -0.5, 0.2, -0.5, -1.2, 0.2, -0.5, 0.2
    };
    public static double[] MAX_ANGLE_GROUP_A = new double[] {
            0.5, 1.2, 0.5, -0.2, 1.2, 0.5, 1.2
    };
    public static double[] FEED_POWER_GROUP_A = new double[] {
            -0.9, -0.9, -0.9, -0.9, -0.9, -0.9, -0.9
    };
    public static double[] SIDE_POWER_GROUP_A = new double[] {
            1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0
    };

     */

    // ---------------- Tag Group B Tables ----------------
    /*
    public static double[] DIST_IN_GROUP_B = new double[] {
            70.0, 75.0, 80.0, 85.0, 90.0, 95.0, 100.0
    };
    public static double[] TPS_AT_DIST_GROUP_B = new double[] {
            1195.0, 1165.0, 1185.0, 1190.0, 1195.0, 1205.0, 1205.0
    };*/
    /*
    public static double[] MIN_ANGLE_GROUP_B = new double[] {
            -0.5, 0.2, -1.2, 0.2, -1.2, 0.2, 0.2
    };
    public static double[] MAX_ANGLE_GROUP_B = new double[] {
            0.5, 1.2, -0.2, 1.2, -0.2, 1.2, 1.2
    };
    public static double[] FEED_POWER_GROUP_B = new double[] {
            -0.9, -0.9, -0.9, -0.9, -0.9, -0.9, -0.9
    };
    public static double[] SIDE_POWER_GROUP_B = new double[] {
            1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0
    };

     */





}
