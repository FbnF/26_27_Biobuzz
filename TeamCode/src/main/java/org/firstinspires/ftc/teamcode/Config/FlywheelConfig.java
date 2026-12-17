package org.firstinspires.ftc.teamcode.Config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Every flywheel/shooter number, in one place. Editable live from FTC Dashboard.
 * How it all works, and the tuning steps: Config/FLYWHEEL_README.md.
 *
 * Tuning (the robot does most of it):
 *   1. Run "Flywheel Auto Tune (2 motors)" (Config/FlywheelAutoTuneDual). Copy its results
 *      into the fields below, IN THIS FILE (Dashboard edits are lost on restart):
 *        g.kS / g.kV / g.kA  -> kS / kV / kA
 *        g.lqrEffort         -> LQR_VOLT_EFFORT,  g.tolerance -> LQR_TPS_TOLERANCE
 *        g.noise             -> KALMAN_SENSOR_STDDEV and KALMAN_MODEL_STDDEV,  and USE_STATE_SPACE = true
 *        (g.encoderWorks: nothing to copy, the encoders are detected automatically)
 *   2. Run "FlywheelShotTuner" to find the speed for each distance (UNDER / IN / OVER).
 *
 * UNITS: flywheel speed is TPS (encoder ticks per second, same as launchMotor.getVelocity()
 * and the ShooterConfig tables). Output is VOLTS, not power, so a full battery and a tired
 * battery shoot the same.
 */
@Config
public class FlywheelConfig {
    // ---- Hardware (names from PIDFManualTeleop; directions from ManualTeleopTuningMasterSlave,
    //      FORWARD/FORWARD, the setup confirmed working on Dec 6) ----
    public static String FLYWHEEL_MOTOR = "launchMotor";
    public static boolean FLYWHEEL_REVERSED = false;
    /**
     * Second flywheel motor, geared to the first. Set to "" for a single motor.
     * On this robot both motors run FORWARD (same flag), matching ManualTeleopTuningMasterSlave.
     * "Flywheel Auto Tune (2 motors)" powers each motor alone first and says if they fight.
     * If both encoders read negative, flip BOTH flags.
     */
    public static String FLYWHEEL_MOTOR_2 = "launchMotor1";
    public static boolean FLYWHEEL_2_REVERSED = false;
    /**
     * Which encoder to read speed from. 0 = AUTOMATIC: works out which motors have an encoder
     * (one or both) and uses those; if neither counts, power is cut and the driver is told.
     * 1 or 2 = force that motor only. Leave it at 0.
     */
    public static int SPEED_FROM_MOTOR = 0;
    /*
     * Ball path: intakeMotor (intake AND transfer stage 1) -> contServo (stage 2, pushes the ball
     * to the shooter) -> gateServo -> flywheel. There is no transfer motor any more.
     */
    public static String INTAKE_MOTOR = "intakeMotor";
    /** Positive power must pull balls IN. */
    public static boolean INTAKE_REVERSED = false;
    /** Stage-2 feed: a continuous-rotation servo. Positive CR_SERVO_FEED_POWER must push toward the wheel. */
    public static String FEED_CR_SERVO = "contServo";
    public static boolean FEED_CR_SERVO_REVERSED = true;
    public static String GATE_SERVO = "gateServo";

    // ---- Feedforward: volts = kS + kV*tps (+ kA*tps/s). Copy from "Flywheel Auto Tune (2 motors)" ----
    /** Volts needed just to get the wheel turning (friction). */
    public static double kS = 0.0;
    /** Volts per TPS at steady speed (TPS at the MOTOR). For 6000 rpm goBILDAs (2800 TPS free) expect ~0.004. */
    public static double kV = 0.0;
    /** Volts per (TPS per second). Only the state-space controller uses it. Two motors roughly halve it. */
    public static double kA = 0.0;

    // ---- Feedback (simple controller) ----
    /** Volts per TPS of error. Tune ON THE GRAPH with no balls. Start ~0.005. */
    public static double kP = 0.0;
    /** 0..1, weight on the newest velocity reading. 1 = no filtering. */
    public static double VELOCITY_FILTER_ALPHA = 0.6;

    // ---- State-space controller (optional) ----
    public static boolean USE_STATE_SPACE = false;
    /** LQR: TPS of error we'd tolerate... */
    public static double LQR_TPS_TOLERANCE = 20;
    /** ...for this many volts of effort. Smaller tolerance or bigger volts = more aggressive. */
    public static double LQR_VOLT_EFFORT = 12;
    /** Kalman: trust in the model (TPS std dev per loop). Bigger = trust encoder more. */
    public static double KALMAN_MODEL_STDDEV = 10;
    /** Kalman: encoder noise (TPS std dev). Bigger = smoother but laggier estimate. */
    public static double KALMAN_SENSOR_STDDEV = 30;

    // ---- Shot sequencing ----
    /** Starting speed. The 24:16 belt spins the wheel 1.5x faster than before, so ~2/3 of the old ~1150. */
    public static double TARGET_TPS = 800;
    /** "Ready" = within this many TPS of target... */
    public static double READY_TOLERANCE_TPS = 20;
    /** ...continuously for this long. Stops us firing as the wheel swings through target. */
    public static double READY_SETTLE_MS = 80;
    /**
     * RAPID FIRE: between balls of a burst, feed the next one as soon as the wheel is back
     * within this many TPS of target (no settle wait). The tight READY check above is only
     * for the FIRST ball. Bigger = faster bursts, slightly more speed spread. 0 = use the tight
     * check for every ball (slowest, most even).
     */
    public static double BURST_TOLERANCE_TPS = 50;
    /**
     * A raw-encoder drop this far below the TARGET (2 readings in a row, or 1 reading 1.5x as far) = a ball went through.
     * Auto Tune sets it to about 40% of a real ball's dip, and at least 4x the raw_tps noise.
     */
    public static double SHOT_DIP_TPS = 40;

    // ---- Misfeeds (the feed runs but the ball doesn't reach the wheel) ----
    /** Push for this long; no speed dip by then = this push failed. */
    public static double FEED_ATTEMPT_MS = 600;
    /** After a failed push: back up briefly to re-seat the ball, then push again, this many times. */
    public static int FEED_RETRIES = 2;
    public static double UNJAM_MS = 150;
    /** While backing up: intake motor power (negative = out) and how hard the feed servo reverses (0..1). */
    public static double INTAKE_UNJAM_POWER = -0.6;
    public static double CR_SERVO_UNJAM_POWER = 0.6;
    /**
     * Intake motor current above this during a failed push = JAMMED (pushing against something).
     * Check it: run the intake with no balls and look at intake_amps in the trace; set this ~1 A above.
     */
    public static double INTAKE_STUCK_AMPS = 2.5;
    /**
     * OPTIONAL distance sensor looking at the last ball spot before the wheel (config name).
     * "" = no sensor. With one, the code knows "out of balls" from "ball stuck" for certain.
     */
    public static String HANDOFF_SENSOR = "";
    /** Closer than this = a ball is at the handoff. Check the value on telemetry with and without a ball. */
    public static double HANDOFF_BALL_MM = 60;

    /** Powers while pushing a ball into the wheel: intake motor (stage 1) and feed servo (stage 2). */
    public static double INTAKE_FEED_POWER = 1.0;
    public static double CR_SERVO_FEED_POWER = 1.0;
    /**
     * What they do BETWEEN balls. 0 = stop (the intake motor brakes). If balls still creep into the
     * wheel, try a small negative CR_SERVO_HOLD_POWER to pull the next ball back, or set
     * CLOSE_GATE_BETWEEN_BALLS. If the next ball doesn't come up fast enough, raise INTAKE_HOLD_POWER.
     */
    public static double INTAKE_HOLD_POWER = 0.0;
    public static double CR_SERVO_HOLD_POWER = 0.0;
    public static boolean CLOSE_GATE_BETWEEN_BALLS = false;

    public static double GATE_OPEN = 0.35;
    public static double GATE_CLOSED = 0.11;

    /** Hard voltage cap. */
    public static double MAX_VOLTS = 12.0;
    /** Safety cap, same as PIDFManualTeleop.MAX_TPS_CAP. */
    public static double MAX_TPS = 2800;

    // ---- Auto Tune / saved values ----
    /**
     * Load numbers saved on the Control Hub by the old "Shooter: Auto Tune" (removed). Off, so a
     * leftover file can't override the values typed in above.
     */
    public static boolean USE_SAVED_TUNING = false;
    /** Auto Tune's fake shot: cut power this long, then measure the recovery. */
    public static double FAKE_SHOT_MS = 60;
    /**
     * How many balls a burst fires (FlywheelShotTuner's Y button, Auto Tune's ball test). Set it to how many
     * you actually loaded: the code counts the speed dips, so it knows a ball is missing
     * (misfed) instead of guessing "out of balls".
     */
    public static int BALLS_PER_BURST = 4;

    // ---- Health checks (cut power and say why) ----
    public static boolean HEALTH_CHECKS = true;
    /** Above this many amps with the wheel not turning = stalled. goBILDA 5203 stall is ~9 A. */
    public static double STALL_AMPS = 7.0;
    /** A problem must last at least this long (or 4 time constants, if longer) before power is cut. */
    public static double HEALTH_WINDOW_MS = 500;
}
