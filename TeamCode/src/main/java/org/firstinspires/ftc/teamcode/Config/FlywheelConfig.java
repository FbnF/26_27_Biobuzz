package org.firstinspires.ftc.teamcode.Config;

import com.acmerobotics.dashboard.config.Config;

// Flywheel numbers. You can change all of these live in FTC Dashboard.
//
// Tuning steps:
//   1. Run "FlywheelCharacterization" with no balls in the robot.
//      Copy kS, kV and kA from the screen into this file.
//   2. Run "FlywheelShotTuner" and look at the graph in Dashboard.
//      With only kS and kV the speed should already be close to the target.
//   3. Turn up kP until the flywheel gets back to speed quickly after a shot.
//      If the line on the graph starts bouncing up and down, kP is too high.
//   4. After the flywheel holds its speed, change the target speed until the balls go in.
//
// Speeds are in ticks per second (what getVelocity() gives you).
// Voltages are in volts.
@Config
public class FlywheelConfig {

    // ----- Motors -----
    // The flywheel has two motors geared to each other. Only the main motor's
    // encoder is used for speed.
    public static String MAIN_MOTOR_NAME = "launchMotor";
    public static String SECOND_MOTOR_NAME = "launchMotor1";

    // Two motors geared straight to each other spin opposite ways, so one of
    // them is usually reversed compared to the other.
    // DANGER: if these are wrong, the motors fight each other and can burn out.
    // FlywheelCharacterization checks this for you before it does anything else.
    public static boolean MAIN_MOTOR_REVERSED = true;
    public static boolean SECOND_MOTOR_REVERSED = false;

    // ----- Feedforward (get these from FlywheelCharacterization) -----

    // Volts it takes to just barely start the wheel moving (friction)
    public static double kS = 0.30;

    // Volts needed for each tick per second of speed
    public static double kV = 0.0042;

    // Volts needed to speed the wheel up. Only the state space mode uses this.
    public static double kA = 0.0015;


    // ----- Which controller to use -----

    // false = feedforward + PID
    // true  = state space
    public static boolean USE_STATE_SPACE = false;


    // ----- PID (used when USE_STATE_SPACE is false) -----

    // Extra volts for each tick per second we are too slow.
    // Example: kP = 0.01 and we are 100 tps too slow, we add 1 volt.
    public static double kP = 0.01;
    public static double kI = 0.0;

    // kI only builds up when we are closer than this to the target
    public static double I_ZONE = 60.0;


    // ----- State space (used when USE_STATE_SPACE is true) -----

    // How much speed error we are OK with. Smaller number = fights harder.
    // Start at 300. If it bounces, make it bigger. If it is slow, make it smaller.
    public static double QELMS = 300.0;

    // How many volts we are OK using. Leave this at 12.
    public static double RELMS = 12.0;

    // How much we trust the math model. Bigger = trust the encoder more.
    public static double MODEL_STD_DEV = 30.0;

    // How noisy the encoder is. Bigger = smoother speed but it reacts slower.
    public static double MEASUREMENT_STD_DEV = 20.0;


    // ----- Ready to shoot -----

    // The flywheel is "ready" when it is this close to the target...
    public static double READY_TOL_TPS = 20.0;

    // ...for this many milliseconds in a row
    public static double READY_TIME_MS = 60.0;


    // ----- Limits -----

    // Most volts we will ever send to the motor
    public static double MAX_VOLTS = 12.5;

    // How often to read the battery voltage (reading it is slow)
    public static double VOLTAGE_READ_PERIOD_MS = 100.0;
}
