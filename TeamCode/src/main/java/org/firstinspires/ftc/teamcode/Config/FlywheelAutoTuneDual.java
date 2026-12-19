package org.firstinspires.ftc.teamcode.Config;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.io.File;
import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Flywheel Auto Tune, TWO motors on the same wheel (Stinger). Everything is in this one file.
 * (The one-motor robot uses FlywheelAutoTune.java instead.)
 *
 * INIT, START, then it runs by itself:
 *   0. Powers each motor ALONE to check they push the same way (flips one if they fight) and that
 *      both encoders count. Then checks the wheel turns.
 *   1. Motor model: holds 2 V, 3 V, ... and fits  volts = kS + kV * speed.  Also measures encoder noise.
 *   2. Inertia: steps the voltage up 3 times and times how fast the wheel responds -> kA.
 *   2b. Real-ball calibration: feed 3 balls when the screen says so; sizes the fake shot to match them.
 *   3. Built-in PIDF (the one setVelocity() uses), same numbers on both motors: F by trial, P against fake shots.
 *   4. State space (Kalman filter + LQR) built from kS, kV, kA, its effort searched the same way.
 *   5. Results screen: the exact lines to put in your TeleOp. Press A.
 * Then shooting mode: feed balls, compare the two controllers on real shots.
 *
 * Both motors always get the same power; speed = average of the two encoders.
 * Your TeleOp uses the tuned numbers through FlywheelAutoTuneDual.Gains and FlywheelAutoTuneDual.Controller
 * (at the bottom of this file). Speeds are in encoder ticks per second (TPS), the same as setVelocity().
 */
@Config
@TeleOp(name = "Flywheel Auto Tune (2 motors)", group = "Tuning")
public class FlywheelAutoTuneDual extends LinearOpMode {

    // ===== SETTINGS: edit here, or live in FTC Dashboard > Config > this class name (before INIT) =====
    public static String MOTOR_NAME = "launchMotor";
    public static String MOTOR2_NAME = "launchMotor1";   // the 2nd motor on the SAME wheel
    public static boolean REVERSED = false;       // direction of MOTOR_NAME
    public static boolean REVERSED2 = false;      // direction of MOTOR2_NAME (the check fixes it if the motors fight)
    public static double TARGET_TPS = 800;        // test speed = the shooting speed (24:16 belt); 0 = automatic (TARGET_FRACTION of top speed)
    public static double TARGET_FRACTION = 0.7;
    public static double MAX_VOLTS = 12.0;
    public static int FAKE_SHOT_MS = 50;           // 0 V (motor shorted, BRAKE) that stands in for a ball
    public static int CALIBRATION_BALLS = 3;      // real balls fed at the start to size the fake shot (0 = skip, keep FAKE_SHOT_MS)
    public static int SCREEN_LINES = 6;           // how many result lines the Driver Station shows while tuning
    public static String RESULTS_FILE = "/sdcard/FIRST/flywheel_autotune.txt";
    public static String LOG_FILE = "/sdcard/FIRST/flywheel_log.csv";   // every speed reading, for plotting (new file each run)
    public static boolean HANDS_OFF = true;       // true: no button questions; START tunes, then the wheel spins up for shooting
    public static boolean ASK_DIRECTION = true;   // true: after the wheel turns, spin it and ask (A/B on gamepad1) if it goes the shooting way; B flips it
    public static double SHOOT_TPS = 800;         // speed for shooting balls at the end (0 = the test speed)
    // =====================================================================

    private Motors motor;          // one or two motors driving the same wheel, used as one
    private boolean sdkSkipped = false;
    private List<LynxModule> hubs;
    private VoltageSensor batterySensor;
    private double batteryVolts = 12;
    private long lastBatteryReadNs = 0;
    private boolean sdkMode = false;

    // FTC Dashboard graph: what's plotted right now (NaN = don't plot)
    private double graphTarget = Double.NaN, graphVolts = Double.NaN, graphEst = Double.NaN;
    private long lastGraphNs = 0;

    private String step = "";
    private String trial = "", event = "";       // which setting is being tested, and one-off marks (fake shot, ball...) for the CSV log
    private java.io.BufferedWriter csv;
    private long csvT0, lastFlushNs;
    private final List<String> log = new ArrayList<>();

    // results
    private double kS, kV, kA, fitR2, noise, target, tol;
    private double sdkF, sdkP, ssEffort;
    private Result sdkBest, ssBest;

    // ----------------------------------------------------------------------------------------------
    @Override
    public void runOpMode() {
        motor = new Motors();
        motor.add(MOTOR_NAME, hardwareMap.get(DcMotorEx.class, MOTOR_NAME));
        motor.add(MOTOR2_NAME, hardwareMap.get(DcMotorEx.class, MOTOR2_NAME));
        motor.setReversed(0, REVERSED);
        motor.setReversed(1, REVERSED2);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rawMode();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        for (VoltageSensor vs : hardwareMap.voltageSensor) { batterySensor = vs; break; }

        telemetry.addLine("FLYWHEEL AUTO TUNE (2 motors: " + motor.names() + ")");
        telemetry.addLine("Wheel must spin freely: no balls, hands clear.");
        telemetry.addLine("Use a charged battery. Takes about 2 minutes.");
        telemetry.addLine("Press START.");
        telemetry.update();
        openLog();
        waitForStart();
        csvT0 = System.nanoTime();

        try {
            if (opModeIsActive() && !matchMotors()) return;
            if (opModeIsActive() && !directionCheck()) return;
            if (opModeIsActive() && !measureModel()) return;
            if (opModeIsActive()) measureKa();
            if (opModeIsActive()) calibrateWithBalls();
            if (opModeIsActive()) tuneSdkPidf();
            if (opModeIsActive()) tuneStateSpace();
            if (opModeIsActive()) finish();
            if (opModeIsActive()) tryIt();
        } finally {
            rawMode();
            motor.setPower(0);
            closeLog();
        }
    }

    // ---------------------------------- Step 0: direction ----------------------------------------
    private boolean directionCheck() {
        step = "0/5 Direction check";
        while (opModeIsActive()) {
            // Ramp up slowly until the wheel turns. Big wheels, belts and gears can need more than 2-3 V
            // just to break free; below that the motor only whines.
            int startPos = motor.getCurrentPosition();
            double breakaway = -1, v = 0;
            for (double V = 1.0; V <= 6.0 + 1e-9 && opModeIsActive(); V += 0.5) {
                double end = now() + 0.4;
                while (opModeIsActive() && now() < end) {
                    setVolts(V);
                    v = speed();
                    show(String.format(Locale.US, "Finding the voltage that turns the wheel: %.1f V", V),
                            String.format(Locale.US, "speed %.0f TPS, encoder moved %d counts", v, motor.getCurrentPosition() - startPos));
                }
                if (Math.abs(v) > 30) { breakaway = V; break; }
            }
            int moved = motor.getCurrentPosition() - startPos;
            setVolts(0);
            if (breakaway < 0) return diagnoseNoMotion(v, moved);
            note(String.format(Locale.US, "Wheel starts turning at about %.1f V.", breakaway));
            if (!ASK_DIRECTION) return true;   // direction is already set by REVERSED
            // Now spin clearly enough to see which way it goes.
            double showVolts = Math.min(breakaway + 3.0, 8.0);
            boolean again = true;
            while (opModeIsActive()) {
                if (again) {
                    double end = now() + 2.0;
                    while (opModeIsActive() && now() < end) { setVolts(showVolts); show("WATCH THE WHEEL: which way is it spinning?"); }
                    setVolts(0);
                    again = false;
                }
                show("Did it spin the SHOOTING direction?", "A = yes    B = no, flip it    Y = spin again",
                        "(Not sure? Press A. It doesn't change the tuning; only balls care.)");
                if (gamepad1.y) { again = true; while (opModeIsActive() && gamepad1.y) show(); continue; }
                if (gamepad1.a) return true;
                if (gamepad1.b) {
                    motor.flipAll();
                    note("Direction flipped: in the code set " + motor.directionSettings() + " to keep it.");
                    waitRelease();
                    break; // spin again to confirm
                }
            }
        }
        return false;
    }

    /** 6 V and still no speed: find out whether it's the encoder or the wheel. */
    private boolean diagnoseNoMotion(double v, int moved) {
        note(String.format(Locale.US, "Up to 6 V: speed %.0f TPS, encoder moved %d counts.", v, moved));
        int base = motor.getCurrentPosition();
        while (opModeIsActive()) {
            int now = motor.getCurrentPosition() - base;
            show("NOT TURNING. Power is off now.",
                    "Turn the flywheel BY HAND and watch this number:",
                    "   encoder counts: " + now,
                    "A = the number changes     B = it stays at 0");
            if (gamepad1.a) return fail("The encoder works, so the motor isn't turning the wheel at 6 V. "
                    + "Check: does the wheel spin freely by hand? Is the motor plugged into the motor port of the "
                    + "SAME number as its encoder port, on the same hub as MOTOR_NAME says? Did it whine? "
                    + "Whining = powered but stuck (jam, too-tight belt, wrong gear mesh).");
            if (gamepad1.b) return fail("The encoder isn't counting. Check the encoder cable at both ends, and that "
                    + "it's in the encoder port with the SAME number as the motor's power port, on the same hub.");
        }
        return false;
    }

    // ------------------------------- Step 1: kS, kV, noise ---------------------------------------
    private boolean measureModel() {
        step = "1/5 Motor model (kS, kV)";
        List<Double> volts = new ArrayList<>(), speeds = new ArrayList<>(), noiseList = new ArrayList<>();
        double topVolts = Math.min(MAX_VOLTS, battery() - 1.0);
        for (double V = 2; V <= topVolts + 1e-9 && opModeIsActive(); V += 1) {
            final double hold = V;
            double[] r = settle(() -> setVolts(hold), 1.0, 4.0, 0.6);
            if (r[0] > 5) {               // below kS the wheel doesn't turn; skip those points
                volts.add(V); speeds.add(r[0]); noiseList.add(r[1]);
            }
            show(String.format(Locale.US, "%.0f V -> %.0f TPS", V, r[0]));
        }
        setVolts(0);
        if (volts.size() < 3) return fail("Wheel barely moved. Check the motor and that nothing is binding.");

        // least squares: V = kS + kV * v
        int n = volts.size();
        double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
        for (int i = 0; i < n; i++) {
            double x = speeds.get(i), y = volts.get(i);
            sx += x; sy += y; sxx += x * x; sxy += x * y; syy += y * y;
        }
        kV = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        kS = (sy - kV * sx) / n;
        double ssTot = syy - sy * sy / n, ssRes = 0;
        for (int i = 0; i < n; i++) { double e = volts.get(i) - (kS + kV * speeds.get(i)); ssRes += e * e; }
        fitR2 = 1 - ssRes / ssTot;

        // noise: median of the per-step estimates (robust to one bad step)
        List<Double> sorted = new ArrayList<>(noiseList);
        java.util.Collections.sort(sorted);
        noise = Math.max(sorted.get(sorted.size() / 2), 1.0);

        double top12 = (12.0 - kS) / kV;
        target = TARGET_TPS > 0 ? TARGET_TPS : Math.round(TARGET_FRACTION * top12 / 10.0) * 10.0;
        double reachable = (battery() - 1.0 - kS) / kV;
        if (target > reachable) target = Math.round(reachable * 0.95 / 10.0) * 10.0;
        tol = Math.max(Math.max(3 * noise, 0.01 * target), 5);

        note(String.format(Locale.US, "kS = %.4f V   kV = %.6f V/TPS   (fit R^2 = %.4f)", kS, kV, fitR2));
        note(String.format(Locale.US, "Encoder noise = %.1f TPS.  Top speed at 12 V ~ %.0f TPS", noise, top12));
        note(String.format(Locale.US, "Test speed = %.0f TPS, 'at speed' means within +/- %.0f TPS", target, tol));
        if (fitR2 < 0.98) note("WARNING: the speed vs volts line isn't straight (R^2 < 0.98). Something is rubbing or slipping.");
        return true;
    }

    // --------------------------------- Step 2: kA (inertia) --------------------------------------
    // ---------------------------------- Real-ball calibration ------------------------------------
    /**
     * Makes the fake shot hit like a real ball. The wheel is held at a fixed voltage (no controller,
     * so nothing fights back): feed a few real balls and measure how far each one drops the speed.
     * Then brake the motor for a few different times and measure those drops the same way.
     * The brake time whose drop matches the balls becomes the fake shot.
     */
    private void calibrateWithBalls() {
        if (CALIBRATION_BALLS <= 0) return;
        step = "2b/5 Real-ball calibration";
        double volts = clip(kS + kV * target, 0, MAX_VOLTS);
        double thr = Math.max(0.5 * tol, 2 * noise);
        List<Double> ballDips = new ArrayList<>();
        Smooth sm = new Smooth();
        graphTarget = Double.NaN;
        setBrake(false);
        // spin up and settle at a fixed voltage
        double t0 = now(), steady = 0;
        while (opModeIsActive() && now() - t0 < 2.5) { setVolts(volts); steady = sm.add(speed()); show("Spinning up for the ball test..."); }
        double waitStart = now();
        while (opModeIsActive() && ballDips.size() < CALIBRATION_BALLS) {
            setVolts(volts);
            double avg = sm.add(speed());
            if (gamepad1.b) { note("Ball test skipped (B). Fake shot stays " + FAKE_SHOT_MS + " ms."); waitRelease(); stopAfter(new Result()); return; }
            if (now() - waitStart > 60) { note("No ball seen for 60 s; moving on."); break; }
            if (steady - avg < thr) {   // no dip: keep learning the normal speed
                steady += 0.05 * (avg - steady);
                show(String.format(Locale.US, ">>> FEED BALL %d of %d NOW <<<", ballDips.size() + 1, CALIBRATION_BALLS),
                        "(B = skip this test)", String.format(Locale.US, "speed %.0f TPS", avg));
                continue;
            }
            // a ball: follow the dip to its bottom, then wait for the wheel to come back up
            double min = avg, ds = now();
            while (opModeIsActive() && now() - ds < 0.4) { setVolts(volts); min = Math.min(min, sm.add(speed())); show("Got it, measuring..."); }
            double dip = steady - min;
            ballDips.add(dip);
            note(String.format(Locale.US, "  Real ball %d: speed dropped %.0f TPS", ballDips.size(), dip));
            double rs = now();
            while (opModeIsActive() && now() - rs < 2.0) { setVolts(volts); sm.add(speed()); show("Wait... wheel getting back to speed"); }
            waitStart = now();
        }
        if (ballDips.isEmpty()) { stopAfter(new Result()); return; }
        double ballDip = 0; for (double d : ballDips) ballDip += d; ballDip /= ballDips.size();

        // brake pulses of different lengths, measured the same way
        int[] lens = {25, 50, 100, 150};
        double[] dips = new double[lens.length];
        for (int k = 0; k < lens.length && opModeIsActive(); k++) {
            double ws = now();
            while (opModeIsActive() && now() - ws < 1.5) { setVolts(volts); steady = sm.add(speed()); show("Hands clear: matching the fake shot to the balls"); }
            double cs = now(), min = steady;
            event = "fake shot";
            setBrake(true);
            while (opModeIsActive() && now() - cs < lens[k] / 1000.0) { setVolts(0); min = Math.min(min, sm.add(speed())); }
            setBrake(false);
            while (opModeIsActive() && now() - cs < lens[k] / 1000.0 + 0.4) { setVolts(volts); min = Math.min(min, sm.add(speed())); }
            dips[k] = steady - min;
            note(String.format(Locale.US, "  Brake %d ms: speed dropped %.0f TPS", lens[k], dips[k]));
        }
        stopAfter(new Result());
        // pick the brake time whose drop matches the balls (straight line between the two nearest)
        int ms;
        if (ballDip <= dips[0]) ms = (int) Math.round(lens[0] * ballDip / Math.max(dips[0], 1));
        else if (ballDip >= dips[lens.length - 1]) ms = lens[lens.length - 1];
        else {
            int k = 0; while (dips[k + 1] < ballDip) k++;
            ms = (int) Math.round(lens[k] + (lens[k + 1] - lens[k]) * (ballDip - dips[k]) / Math.max(dips[k + 1] - dips[k], 1));
        }
        ms = Math.max(10, Math.min(150, ms));
        note(String.format(Locale.US, "Real balls drop the speed %.0f TPS on average -> fake shot = %d ms brake (was %d ms)",
                ballDip, ms, FAKE_SHOT_MS));
        FAKE_SHOT_MS = ms;
    }

    private void measureKa() {
        step = "2/5 Inertia (kA)";
        double vLo = kS + kV * 0.4 * target, vHi = kS + kV * target;
        List<Double> taus = new ArrayList<>();
        for (int rep = 0; rep < 3 && opModeIsActive(); rep++) {
            double[] low = settle(() -> setVolts(vLo), 1.0, 4.0, 0.4);
            // step up and record
            List<double[]> trace = new ArrayList<>();
            double t0 = now();
            double expectTau = 1.0;
            while (opModeIsActive() && now() - t0 < 6.0) {
                setVolts(vHi);
                trace.add(new double[]{now() - t0, speed()});
                if (now() - t0 > 1.0 && settledTrace(trace)) break;
                show("Step test " + (rep + 1) + " of 3");
            }
            double vEnd = tailMean(trace, 0.3);
            double level = low[0] + 0.632 * (vEnd - low[0]);
            double tau = crossTime(trace, level);
            if (tau > 0) taus.add(tau);
        }
        setVolts(0);
        if (taus.isEmpty()) {
            kA = kV * 0.5;
            note("WARNING: couldn't time the step test; guessed kA. State space will be rough.");
            return;
        }
        double tau = 0; for (double t : taus) tau += t; tau /= taus.size();
        kA = kV * tau;
        note(String.format(Locale.US, "Time constant tau = %.3f s  ->  kA = kV * tau = %.6f V/(TPS/s)", tau, kA));
    }

    // ------------------------------- Step 3: built-in PIDF ---------------------------------------
    private void tuneSdkPidf() {
        step = "3/5 Built-in PIDF";
        if (!motor.allEncodersWork()) {
            // Each motor's built-in PIDF uses its OWN encoder. Without one, that motor would run flat out.
            sdkSkipped = true;
            sdkBest = new Result(); sdkBest.failed = true; sdkBest.why = "skipped: an encoder isn't working";
            note("Built-in PIDF SKIPPED: every motor needs a working encoder for it. State space only needs one.");
            return;
        }
        // F by trial: with P = I = D = 0, setVelocity(target) gives speed = (something) * F. Correct F until it hits.
        double F = 32767.0 * kV / battery();      // what the motor model predicts
        double predictedF = F;
        sdkMode(0, F);
        graphTarget = target;
        for (int i = 0; i < 6 && opModeIsActive(); i++) {
            motor.setVelocityPIDFCoefficients(0, 0, 0, F);
            motor.setVelocity(target);
            double v = settle(() -> { }, 1.0, 4.0, 0.5)[0];
            show(String.format(Locale.US, "F = %.3f -> %.0f TPS (want %.0f)", F, v, target));
            if (v < 5) { F *= 4; continue; }
            if (Math.abs(v - target) < 0.005 * target) break;
            F *= target / v;
        }
        sdkF = F;
        note(String.format(Locale.US, "F = %.3f (motor model predicted %.3f)", sdkF, predictedF));

        // P search against a fake shot
        double[] mult = {0.25, 0.5, 1, 2, 4, 8, 16, 32};
        int badInARow = 0;
        List<Double> tried = new ArrayList<>(); List<Result> results = new ArrayList<>();
        for (double m : mult) {
            if (!opModeIsActive()) break;
            final double P = sdkF * m;
            Result r = fakeShotTest(new SdkSpinner(P, sdkF), 2, String.format(Locale.US, "P = %.3f", P));
            r.label = String.format(Locale.US, "P = %.3f", P);
            note("  " + r.label + ": " + r);
            tried.add(P); results.add(r);
            if (sdkBest == null || r.score() < sdkBest.score()) { sdkBest = r; sdkP = P; }
            badInARow = r.score() == Double.MAX_VALUE ? badInARow + 1 : 0;
            if (badInARow >= 2 && sdkBest != null && sdkBest.score() < Double.MAX_VALUE) break;
        }
        // Safety margin: if the next P up already failed, the best one is right at the edge of shaking.
        // Real balls hit harder than the fake shot, so step back one.
        int bi = tried.indexOf(sdkP);
        if (bi > 0 && bi + 1 < results.size() && results.get(bi + 1).failed) {
            note(String.format(Locale.US, "P = %.3f was best but the next one up failed; using P = %.3f for a safety margin.", sdkP, tried.get(bi - 1)));
            sdkP = tried.get(bi - 1); sdkBest = results.get(bi - 1);
        }
        rawMode();
        motor.setPower(0);
        note(String.format(Locale.US, "BEST built-in PIDF:  P = %.3f  I = 0  D = 0  F = %.3f", sdkP, sdkF));
    }

    // ------------------------------- Step 4: state space -----------------------------------------
    private void tuneStateSpace() {
        step = "4/5 State space (Kalman + LQR)";
        trimFeedforward();
        double[] efforts = {12, 6, 3, 1.5, 0.75};
        for (double eff : efforts) {
            if (!opModeIsActive()) break;
            StateSpace ss = new StateSpace(eff);
            Result r = fakeShotTest(new SsSpinner(ss), 2, String.format(Locale.US, "effort = %.2f V", eff));
            r.label = String.format(Locale.US, "effort %.2f V (K = %.4f V/TPS)", eff, ss.gainFor(0.012));
            note("  " + r.label + ": " + r);
            if (ssBest == null || r.score() < ssBest.score()) { ssBest = r; ssEffort = eff; }
        }
        setVolts(0);
        note(String.format(Locale.US, "BEST state space: LQR effort = %.2f V, tolerance = %.0f TPS", ssEffort, tol));
    }

    /**
     * The straight line from step 1 is a best fit over 2-12 V; friction isn't perfectly straight, so the line
     * can be a little off at the test speed. Hold the model's volts with no feedback, see what speed we
     * really get, and shift kS so the model is exact at the test speed (the same idea as finding F by trial).
     */
    private void trimFeedforward() {
        double kSfit = kS;
        graphTarget = target;
        for (int i = 0; i < 4 && opModeIsActive(); i++) {
            final double V = kS + kV * target;
            double v = settle(() -> setVolts(V), 1.0, 4.0, 0.5)[0];
            show(String.format(Locale.US, "Feedforward check: %.2f V -> %.0f TPS (want %.0f)", V, v, target));
            double miss = target - v;
            if (Math.abs(miss) < tol / 4) break;
            kS += kV * miss;
        }
        setVolts(0);
        note(String.format(Locale.US, "Feedforward trimmed at %.0f TPS: kS %.3f -> %.3f V (%+.2f V)", target, kSfit, kS, kS - kSfit));
    }

    // ---------------------------------- Step 5: results ------------------------------------------
    private void finish() {
        step = "5/5 Results";
        String pidf = String.format(Locale.US, "setVelocityPIDFCoefficients(%.2f, 0, 0, %.2f)", sdkP, sdkF);
        note("==== SIDE BY SIDE (fake shot, " + FAKE_SHOT_MS + " ms power cut) ====");
        note("Built-in PIDF: " + sdkBest);
        note("State space:   " + ssBest);
        note("==== WHAT TO PUT IN YOUR CODE ====");
        note("In your TeleOp, in init():");
        note("    FlywheelAutoTuneDual.Gains g = new FlywheelAutoTuneDual.Gains();");
        for (String l : codeLines()) note("    " + l);
        note("    flywheel = new FlywheelAutoTuneDual.Controller(hardwareMap, g, " + motor.quotedNames() + ");");
        note("Then every loop:  flywheel.setTarget(speed);  flywheel.update();   and  flywheel.ready()  before feeding a ball.");
        note("Pick the controller with  FlywheelAutoTuneDual.Controller.USE_STATE_SPACE = true (state space) or false (built-in PIDF).");
        if (!sdkSkipped) note("Built-in PIDF without the Controller: on " + motor.names() + ": " + pidf + ";  then setVelocity(speed);");
        save();
        // Results screen: the exact values to type into the code. Stays until A, so nobody misses it.
        while (opModeIsActive() && !gamepad1.a) {
            telemetry.addLine("DONE. Put these in your TeleOp (Gains g):");
            for (String l : codeLines()) telemetry.addLine("  " + l);
            if (!sdkSkipped) telemetry.addLine("Built-in PIDF only: " + pidf);
            telemetry.addLine(String.format(Locale.US, "Fake shot: PIDF %s, state space back in %.0f ms",
                    sdkSkipped ? "skipped" : String.format(Locale.US, "back in %.0f ms", sdkBest.recoveryMs), ssBest.recoveryMs));
            telemetry.addLine("Full example saved in " + RESULTS_FILE);
            telemetry.addLine("Write them down, then press A to start shooting.");
            telemetry.update();
        }
        waitRelease();
    }

    // ---------------------------------------- Try it ---------------------------------------------
    /** Feed balls by hand and compare the two controllers on real shots. */
    private void tryIt() {
        step = "TRY IT";
        boolean spinning = HANDS_OFF, useSs = HANDS_OFF, lastA = false, lastX = false, lastB = false, lastUp = false, lastDown = false, lastRb = false;
        double tgt = SHOOT_TPS > 0 ? SHOOT_TPS : target;
        StateSpace ss = new StateSpace(ssEffort);
        // A shot = the 5-reading average drops further below target than it normally wobbles.
        // Averaging cancels most encoder noise; the wobble is measured live (it depends on the
        // controller), so the threshold adapts.
        double wobble2 = noise * noise / 5;
        boolean inDip = false, ready = false; int outCount = 0; double readySince = -1, lockoutUntil = 0, dipStart = 0, dipMax = 0, inTolSince = -1, cutUntil = 0;
        int[] shots = new int[2]; double[] sumDip = new double[2], sumRec = new double[2];
        double lastDip = 0, lastRec = 0, lastT = now(), steady = 0, shotSpeed = 0, lastShotSpeed = 0;
        Smooth sm = new Smooth();
        List<String> shotLog = new ArrayList<>();

        while (opModeIsActive()) {
            double t = now(), dt = Math.max(t - lastT, 1e-3); lastT = t;
            if (gamepad1.a && !lastA) { spinning = !spinning; ss.reset(); if (spinning && !useSs) sdkMode(sdkP, sdkF); }
            if (gamepad1.x && !lastX && !sdkSkipped) { useSs = false; ss.reset(); if (spinning) sdkMode(sdkP, sdkF); }
            if (gamepad1.b && !lastB) { useSs = true; ss.reset(); rawMode(); }
            if (gamepad1.dpad_up && !lastUp) tgt += 20;
            if (gamepad1.dpad_down && !lastDown) tgt = Math.max(0, tgt - 20);
            if (gamepad1.right_bumper && !lastRb && spinning) { cutUntil = t + FAKE_SHOT_MS / 1000.0; event = "fake shot"; }
            if ((gamepad1.a && !lastA) || (gamepad1.x && !lastX) || (gamepad1.b && !lastB) || (gamepad1.dpad_up && !lastUp) || (gamepad1.dpad_down && !lastDown)) {
                ready = false; inDip = false; readySince = -1;   // spinning up or changing speed isn't a shot
            }
            lastA = gamepad1.a; lastX = gamepad1.x; lastB = gamepad1.b; lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down; lastRb = gamepad1.right_bumper;

            trial = useSs ? "state space" : "PIDF";
            graphTarget = spinning ? tgt : 0;
            graphEst = useSs && spinning ? ss.xHat : Double.NaN;
            double v = speed();
            boolean cutting = t < cutUntil;
            setBrake(cutting);
            if (!spinning) { if (sdkMode) rawMode(); motor.setPower(0); }
            else if (useSs) { ss.target = tgt; double volts = ss.update(v, dt, cutting); setVolts(volts); }
            else if (cutting) { if (sdkMode) rawMode(); motor.setPower(0); }
            else { if (!sdkMode) sdkMode(sdkP, sdkF); motor.setVelocity(tgt); }

            // shot detection: a dip bigger than noise, then time until back within tolerance
            int c = useSs ? 1 : 0;
            double avg = sm.add(v), err = tgt - v, avgErr = tgt - avg;
            // "ready" = held within tolerance for 0.3 s, so spin-up itself never counts as a shot
            if (spinning && !ready) {
                if (Math.abs(avgErr) < tol) { if (readySince < 0) readySince = t; if (t - readySince > 0.3) { ready = true; lockoutUntil = t + 0.5; } }   // 0.5 s to learn the normal wobble
                else readySince = -1;
            }
            if (spinning && ready) {
                double dipThreshold = Math.max(0.5 * tol, 4 * Math.sqrt(wobble2));
                if (!inDip && t > lockoutUntil) wobble2 = 0.99 * wobble2 + 0.01 * Math.min(avgErr * avgErr, dipThreshold * dipThreshold);
                if (!inDip && Math.abs(avgErr) < tol) steady = avg;   // the speed just before a ball arrives
                if (!inDip && avgErr > dipThreshold && t > lockoutUntil) { shotSpeed = steady; inDip = true; event = "dip"; dipStart = t; dipMax = err; inTolSince = -1; outCount = 0; }
                if (inDip) {
                    dipMax = Math.max(dipMax, err);
                    if (avgErr > dipThreshold) outCount++;
                    if (Math.abs(avgErr) < tol) { if (inTolSince < 0) inTolSince = t; } else inTolSince = -1;
                    if (inTolSince > 0 && t - inTolSince > 0.06) {
                        inDip = false;
                        double rec = (inTolSince - dipStart) * 1000;
                        if (outCount >= 3) {   // the average stayed low for 3+ readings: a ball, not a wobble
                            lastDip = dipMax; lastRec = rec; lastShotSpeed = shotSpeed;
                            event = String.format(Locale.US, "shot %d at %.0f", shotLog.size() + 1, shotSpeed);
                            shots[c]++; sumDip[c] += lastDip; sumRec[c] += lastRec;
                            shotLog.add(String.format(Locale.US, "shot %d  %s  target %.0f TPS  speed at shot %.0f TPS  dip %.0f TPS  back in %.0f ms",
                                    shotLog.size() + 1, useSs ? "state space" : "PIDF", tgt, lastShotSpeed, lastDip, lastRec));
                            lockoutUntil = t + 0.6;   // ignore the wheel ringing after a shot (balls < ~0.7 s apart count as one)
                        }
                    } else if (t - dipStart > 3) inDip = false;   // never recovered; don't count
                }
            }

            telemetry.addLine("TRY IT   A spin   X PIDF   B state space   Dpad speed   RB fake shot");
            boolean okToShoot = spinning && ready && !inDip && t > lockoutUntil && Math.abs(avgErr) < tol;
            telemetry.addLine(okToShoot ? ">>> READY - SHOOT NOW <<<" : "... wait ...");
            telemetry.addData("Controller", useSs ? "STATE SPACE" : "BUILT-IN PIDF");
            telemetry.addData("Tuned", String.format(Locale.US, "PIDF P %.2f F %.2f | SS effort %.2f V (see results screen)", sdkP, sdkF, ssEffort));
            telemetry.addData("Target / speed", String.format(Locale.US, "%.0f / %.0f TPS", tgt, v));
            if (useSs) telemetry.addData("Kalman estimate", String.format(Locale.US, "%.0f TPS", ss.xHat));
            telemetry.addData("Counts as a shot", String.format(Locale.US, "average dips > %.0f TPS", Math.max(0.5 * tol, 4 * Math.sqrt(wobble2))));
            telemetry.addData("Last shot", String.format(Locale.US, "at %.0f TPS, dip %.0f, back in %.0f ms", lastShotSpeed, lastDip, lastRec));
            for (int i = 0; i < 2; i++) {
                telemetry.addData(i == 0 ? "PIDF avg" : "SS avg", shots[i] == 0 ? "no shots yet" : String.format(Locale.US,
                        "%d shots, dip %.0f TPS, back in %.0f ms", shots[i], sumDip[i] / shots[i], sumRec[i] / shots[i]));
            }
            telemetry.update();
        }

        // OpMode stopped: add the real-ball results to the same file.
        if (!shotLog.isEmpty()) {
            List<String> out = new ArrayList<>();
            out.add("---- TRY IT (real balls) ----");
            out.addAll(shotLog);
            for (int i = 0; i < 2; i++) if (shots[i] > 0) out.add(String.format(Locale.US, "%s average: %d shots, dip %.0f TPS, back in %.0f ms",
                    i == 0 ? "PIDF" : "State space", shots[i], sumDip[i] / shots[i], sumRec[i] / shots[i]));
            appendToFile(out, null);
        }
    }

    // ===================================== the controllers ========================================

    /** Kalman filter + LQR for one state (wheel speed). Same math as the "State Space, Derived" page. */
    private class StateSpace {
        final double effort;
        double target = FlywheelAutoTuneDual.this.target;
        double xHat, pCov, lastVolts, cachedDt = -1, a, b, K;
        boolean started;

        StateSpace(double effort) { this.effort = effort; reset(); }

        void reset() { started = false; pCov = 1e6; lastVolts = 0; }

        double gainFor(double dt) { recompute(dt); return K; }

        private void recompute(double dt) {
            cachedDt = dt;
            a = Math.exp(-kV / kA * dt);
            b = (1 - a) / kV;
            double q = 1 / (tol * tol), r = 1 / (effort * effort);   // Bryson's rule
            double p = q;
            for (int i = 0; i < 500; i++) {                          // discrete Riccati, by iteration
                double next = q + a * a * p - (a * b * p) * (a * b * p) / (r + b * b * p);
                if (Math.abs(next - p) < 1e-12 * Math.max(1, p)) { p = next; break; }
                p = next;
            }
            K = a * b * p / (r + b * b * p);
        }

        /** One loop: Kalman predict + correct, then volts = feedforward + K * (target - estimate). */
        double update(double measured, double dt, boolean cut) {
            if (Math.abs(dt - cachedDt) > 0.002) recompute(dt);
            if (!started) { xHat = measured; started = true; }
            else {
                double u = lastVolts == 0 ? 0 : lastVolts - kS * Math.signum(lastVolts);
                xHat = a * xHat + b * u;
                pCov = a * a * pCov + noise * noise;                 // Q: model trusted about as much as one reading
                double g = pCov / (pCov + noise * noise);            // R: measured encoder noise
                xHat += g * (measured - xHat);
                pCov *= (1 - g);
            }
            double volts = cut ? 0 : clip(kS + kV * target + K * (target - xHat), -MAX_VOLTS, MAX_VOLTS);
            lastVolts = volts;
            return volts;
        }
    }

    private interface Spinner { void start(); void step(double measured, double dt, boolean cut); }

    private class SdkSpinner implements Spinner {
        final double p, f; boolean wasCut;
        SdkSpinner(double p, double f) { this.p = p; this.f = f; }
        public void start() { sdkMode(p, f); motor.setVelocity(target); wasCut = false; graphTarget = target; graphEst = Double.NaN; }
        public void step(double measured, double dt, boolean cut) {
            if (cut && !wasCut) { rawMode(); motor.setPower(0); }
            if (!cut && wasCut) { sdkMode(p, f); motor.setVelocity(target); }
            wasCut = cut;
        }
    }

    private class SsSpinner implements Spinner {
        final StateSpace ss;
        SsSpinner(StateSpace ss) { this.ss = ss; }
        public void start() { rawMode(); ss.reset(); ss.target = target; graphTarget = target; }
        public void step(double measured, double dt, boolean cut) { setVolts(ss.update(measured, dt, cut)); graphEst = ss.xHat; }
    }

    // ===================================== the fake-shot test =====================================

    private static class Result {
        String label = "";
        double spinUpMs, dip, recoveryMs, overshoot, jitter, offset; boolean failed; String why = "";
        double tol;
        double score() {
            if (failed) return Double.MAX_VALUE;
            double s = recoveryMs + spinUpMs * 0.1;
            if (overshoot > tol) s += 200 * (overshoot / tol - 1);
            if (jitter > tol) s += 200 * (jitter / tol - 1);
            if (Math.abs(offset) > tol / 2) s += 200 * (Math.abs(offset) / (tol / 2) - 1);   // sits off target
            return s;
        }
        @Override public String toString() {
            if (failed) return "FAILED (" + why + ")";
            return String.format(Locale.US, "back in %.0f ms, dip %.0f, overshoot %.0f, holds %+.0f, wobble +/-%.1f TPS, spin-up %.0f ms",
                    recoveryMs, dip, overshoot, offset, jitter, spinUpMs);
        }
    }

    /** Spin up, hold, cut power for FAKE_SHOT_MS, and time the recovery. Averaged over reps. */
    private Result fakeShotTest(Spinner s, int reps, String what) {
        trial = what;
        Result res = new Result();
        res.tol = tol;
        s.start();
        double t0 = now(), last = t0, inTolSince = -1;
        Smooth sm = new Smooth();
        // spin up
        while (opModeIsActive()) {
            double t = now(), v = speed(); s.step(v, Math.max(t - last, 1e-3), false); last = t;
            double avg = sm.add(v);
            if (Math.abs(target - avg) < tol) { if (inTolSince < 0) inTolSince = t; } else inTolSince = -1;
            if (inTolSince > 0 && t - inTolSince > 0.3) break;
            if (t - t0 > 5) { res.failed = true; res.why = "never settled at target"; return stopAfter(res); }
            show(what, "spinning up");
        }
        res.spinUpMs = (inTolSince - t0) * 1000;

        for (int rep = 0; rep < reps && opModeIsActive(); rep++) {
            // hold steady 0.6 s: measure wobble
            double hs = now(); double sum = 0, sum2 = 0; int n = 0;
            while (opModeIsActive() && now() - hs < 0.6) {
                double t = now(), v = speed(); s.step(v, Math.max(t - last, 1e-3), false); last = t;
                sm.add(v);
                sum += v - target; sum2 += (v - target) * (v - target); n++;
                show(what, "holding steady, test " + (rep + 1) + " of " + reps);
            }
            double jitter = n > 1 ? Math.sqrt(Math.max(sum2 / n - (sum / n) * (sum / n), 0)) : 0;
            // fake shot: really 0 V (BRAKE shorts the motor), which is what the model means by "0 volts".
            // With FLOAT the motor is just disconnected and coasts much more gently than the model predicts.
            double cs = now();
            event = "fake shot";
            setBrake(true);
            while (opModeIsActive() && now() - cs < FAKE_SHOT_MS / 1000.0) {
                double t = now(), v = speed(); s.step(v, Math.max(t - last, 1e-3), true); last = t;
                sm.add(v);
            }
            setBrake(false);
            // recovery
            double ce = now(), minV = Double.MAX_VALUE, maxAfterMin = -Double.MAX_VALUE, lastOut = ce;
            boolean pastMin = false;
            while (opModeIsActive() && now() - ce < 1.5) {
                double t = now(), v = speed(); s.step(v, Math.max(t - last, 1e-3), false); last = t;
                double avg = sm.add(v);
                if (v < minV) { minV = v; maxAfterMin = avg; }
                if (avg > minV + tol) pastMin = true;
                if (pastMin) maxAfterMin = Math.max(maxAfterMin, avg);
                if (Math.abs(target - avg) >= tol) lastOut = t;
                show(what, "fake shot " + (rep + 1) + " of " + reps);
            }
            if (now() - lastOut < 0.1) { res.failed = true; res.why = "didn't get back to speed in 1.5 s, or oscillates"; return stopAfter(res); }
            res.dip += (target - minV) / reps;
            res.recoveryMs += (lastOut - cs) * 1000 / reps;
            res.overshoot += Math.max(0, maxAfterMin - target - Math.max(0, n > 0 ? sum / n : 0)) / reps;
            res.jitter += jitter / reps;
            res.offset += (n > 0 ? sum / n : 0) / reps;   // average (speed - target) while holding
        }
        return stopAfter(res);
    }

    private Result stopAfter(Result r) {
        trial = "";
        graphTarget = Double.NaN; graphEst = Double.NaN;
        rawMode();
        motor.setPower(0);
        double t0 = now();
        while (opModeIsActive() && now() - t0 < 0.3) speed();   // brief pause between tests
        return r;
    }

    // ======================================== helpers =============================================

    /** Average of the last 5 readings, so one noisy reading doesn't count as "out of tolerance". */
    // ------------------------------ Two motors on one wheel --------------------------------------
    /**
     * Powers each motor ALONE, slowly, and watches both encoders. That tells us:
     *   - whether both motors really turn the same wheel,
     *   - whether they push the same way (if not, one is flipped so they stop fighting),
     *   - which encoders work.
     */
    private boolean matchMotors() {
        step = "0/5 Matching the 2 motors";
        int n = motor.count();
        double[][] seen = new double[n][n];   // seen[motor driving][encoder]
        for (int i = 0; i < n && opModeIsActive(); i++) {
            double[] v = new double[n];
            for (double V = 1.0; V <= 8.0 + 1e-9 && opModeIsActive(); V += 0.5) {
                double end = now() + 0.35;
                while (opModeIsActive() && now() < end) {
                    motor.powerOne(i, V / battery());
                    speed();
                    for (int k = 0; k < n; k++) v[k] = motor.velocityOf(k);
                    show(String.format(Locale.US, "%s ALONE at %.1f V", motor.name(i), V), "encoders: " + motor.speedsText(v));
                }
                if (maxAbs(v) > 60) break;
            }
            seen[i] = v.clone();
            motor.setPower(0);
            double cs = now();
            while (opModeIsActive() && now() - cs < 4 && Math.abs(speed()) > 20 && maxAbs(v) > 20) show("Letting the wheel stop...");
            note(String.format(Locale.US, "  %s alone: encoders %s", motor.name(i), motor.speedsText(seen[i])));
        }
        if (!opModeIsActive()) return false;
        // Nothing moved with either motor alone: one motor may just not be strong enough to turn the wheel
        // (and back-drive the other). Try both together, the way the TeleOp runs them.
        double anyMove = 0; for (double[] row : seen) anyMove = Math.max(anyMove, maxAbs(row));
        if (anyMove <= 60) return bothTogether();
        // which encoders count?
        int ref = -1;
        for (int k = 0; k < n; k++) {
            double most = 0; for (int i = 0; i < n; i++) most = Math.max(most, Math.abs(seen[i][k]));
            motor.encOk[k] = most > 60;
            if (motor.encOk[k] && ref < 0) ref = k;
            if (!motor.encOk[k]) note("WARNING: the encoder of " + motor.name(k) + " isn't counting. Using the other one.");
        }
        if (ref < 0) return fail("Neither encoder counts. Check both encoder cables (same port number as the motor's power port).");
        // did each motor turn the wheel the reference encoder is on?
        for (int i = 0; i < n; i++) {
            if (Math.abs(seen[i][ref]) < 60)
                return fail(motor.name(i) + " alone didn't turn the wheel that " + motor.name(ref) + "'s encoder is on (up to 8 V). "
                        + "Either it isn't connected to the same wheel, or its power cable/port is wrong. "
                        + "If the two motors drive two separate wheels, tell your coach: they need tuning one at a time.");
        }
        // push the same way?
        double s0 = Math.signum(seen[0][ref]);
        boolean[] flipped = new boolean[n];
        for (int i = 1; i < n; i++) {
            if (Math.signum(seen[i][ref]) != s0) {
                motor.setReversed(i, !motor.rev[i]);
                flipped[i] = true;
                note("The motors were FIGHTING: flipped " + motor.name(i) + ". Keep it: " + motor.directionSettings());
            }
        }
        // an encoder that counts the opposite way to the reference can't be used
        for (int k = 0; k < n; k++) {
            if (k == ref || !motor.encOk[k]) continue;
            double sk = Math.signum(seen[0][k]) * (flipped[k] ? -1 : 1);
            if (sk != s0) {
                motor.encOk[k] = false;
                note("WARNING: " + motor.name(k) + "'s encoder counts backwards compared to the other one. Using only the other.");
            }
        }
        note("Both motors push the same way" + (motor.allEncodersWork() ? " and both encoders work." : "."));
        return true;
    }

    /**
     * Neither motor alone turned the wheel. Ramp BOTH together (directions from REVERSED / REVERSED2,
     * same as your TeleOp). If that turns it, keep those directions and use whichever encoders count.
     */
    private boolean bothTogether() {
        int n = motor.count();
        note("Neither motor ALONE turned the wheel up to 8 V. Trying both together.");
        int startPos = motor.getCurrentPosition();
        double[] v = new double[n];
        for (double V = 1.0; V <= 8.0 + 1e-9 && opModeIsActive(); V += 0.5) {
            double end = now() + 0.4;
            while (opModeIsActive() && now() < end) {
                setVolts(V);
                speed();
                for (int k = 0; k < n; k++) v[k] = motor.velocityOf(k);
                show(String.format(Locale.US, "BOTH motors at %.1f V", V), "encoders: " + motor.speedsText(v));
            }
            if (maxAbs(v) > 60) break;
        }
        int moved = motor.getCurrentPosition() - startPos;
        setVolts(0);
        if (!opModeIsActive()) return false;
        note("  Both together: encoders " + motor.speedsText(v));
        if (maxAbs(v) <= 60) {
            note("Both together didn't turn it either. If the motors whined, they may be FIGHTING: "
                    + "try flipping REVERSED2 in FTC Dashboard and run again.");
            return diagnoseNoMotion(maxAbs(v), moved);
        }
        int ref = -1;
        for (int k = 0; k < n; k++) {
            motor.encOk[k] = Math.abs(v[k]) > 60;
            if (motor.encOk[k] && ref < 0) ref = k;
            if (!motor.encOk[k]) note("WARNING: the encoder of " + motor.name(k) + " isn't counting. Using the other one.");
        }
        for (int k = 0; k < n; k++) {
            if (k != ref && motor.encOk[k] && Math.signum(v[k]) != Math.signum(v[ref])) {
                motor.encOk[k] = false;
                note("WARNING: " + motor.name(k) + "'s encoder counts backwards compared to the other one. Using only the other.");
            }
        }
        note("Couldn't check each motor on its own; using the directions as set (" + motor.directionSettings() + ").");
        return true;
    }

    private static double maxAbs(double[] a) { double m = 0; for (double x : a) m = Math.max(m, Math.abs(x)); return m; }

    /** The two motors, used as one: same power to both, speed = average of the working encoders. */
    private class Motors {
        final List<DcMotorEx> list = new ArrayList<>();
        final List<String> nameList = new ArrayList<>();
        boolean[] rev = new boolean[0], encOk = new boolean[0];

        void add(String name, DcMotorEx m) {
            list.add(m); nameList.add(name);
            rev = java.util.Arrays.copyOf(rev, list.size());
            encOk = java.util.Arrays.copyOf(encOk, list.size()); encOk[list.size() - 1] = true;
        }
        int count() { return list.size(); }
        String name(int i) { return nameList.get(i); }
        String names() { return String.join(", ", nameList); }
        String quotedNames() { StringBuilder b = new StringBuilder(); for (String n : nameList) b.append(b.length() == 0 ? "" : ", ").append('"').append(n).append('"'); return b.toString(); }
        String encoderList() { StringBuilder b = new StringBuilder(); for (boolean ok : encOk) b.append(b.length() == 0 ? "" : ", ").append(ok); return b.toString(); }
        String reversedList() { StringBuilder b = new StringBuilder(); for (boolean r : rev) b.append(b.length() == 0 ? "" : ", ").append(r); return b.toString(); }
        String speedsText(double[] v) { StringBuilder b = new StringBuilder(); for (int i = 0; i < v.length; i++) b.append(i == 0 ? "" : ", ").append(String.format(Locale.US, "%s %.0f", nameList.get(i), v[i])); return b.toString(); }
        String directionSettings() {
            return "REVERSED = " + rev[0] + ", REVERSED2 = " + rev[1];
        }
        void setReversed(int i, boolean r) {
            rev[i] = r;
            list.get(i).setDirection(r ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            if (i == 0) REVERSED = r; else REVERSED2 = r;
        }
        void flipAll() { for (int i = 0; i < count(); i++) setReversed(i, !rev[i]); }
        boolean allEncodersWork() { for (boolean ok : encOk) if (!ok) return false; return true; }
        void setPower(double p) { for (DcMotorEx m : list) m.setPower(p); }
        void powerOne(int i, double p) { for (int k = 0; k < count(); k++) list.get(k).setPower(k == i ? p : 0); }
        void setVelocity(double t) { for (DcMotorEx m : list) m.setVelocity(t); }
        void setVelocityPIDFCoefficients(double p, double i, double d, double f) { for (DcMotorEx m : list) m.setVelocityPIDFCoefficients(p, i, d, f); }
        void setMode(DcMotor.RunMode mode) { for (DcMotorEx m : list) m.setMode(mode); }
        void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior b) { for (DcMotorEx m : list) m.setZeroPowerBehavior(b); }
        double velocityOf(int i) { return list.get(i).getVelocity(); }
        double getVelocity() {
            double sum = 0; int n = 0;
            for (int i = 0; i < count(); i++) if (encOk[i]) { sum += list.get(i).getVelocity(); n++; }
            return n == 0 ? list.get(0).getVelocity() : sum / n;
        }
        int getCurrentPosition() {
            double sum = 0; int n = 0;
            for (int i = 0; i < count(); i++) if (encOk[i]) { sum += list.get(i).getCurrentPosition(); n++; }
            return n == 0 ? list.get(0).getCurrentPosition() : (int) Math.round(sum / n);
        }
    }

    // ================================ FOR YOUR TELEOP ==============================================
    /** The tuned numbers. The tuner's results screen prints these lines filled in. */
    public static class Gains {
        public boolean[] reversed = {false, false};   // launchMotor, launchMotor1
        public boolean[] encoderWorks = {true, true};  // false = that motor's encoder is unplugged/dead: its reading is ignored
        public double pidfP, pidfF;                    // built-in PIDF
        public double kS, kV, kA;                      // motor model
        public double lqrEffort = 12, tolerance = 30, noise = 10;   // state space
    }

    /**
     * Runs the flywheel (2 motors on one wheel) with tuned numbers. In your TeleOp:
     *
     *     // init()
     *     FlywheelAutoTuneDual.Gains g = new FlywheelAutoTuneDual.Gains();
     *     g.reversed = ...;  g.pidfP = ...;   (the lines from the tuner's results screen)
     *     flywheel = new FlywheelAutoTuneDual.Controller(hardwareMap, g, "launchMotor", "launchMotor1");
     *
     *     // loop()
     *     flywheel.setTarget(1550);   // ticks per second; 0 = off
     *     flywheel.update();          // once every loop
     *     if (flywheel.ready()) { ... feed the ball ... }
     *
     * If your OpMode uses bulk caching in MANUAL mode, clear the cache before update() as usual.
     */
    public static class Controller {
        public static boolean USE_STATE_SPACE = true;   // false = the hub's built-in PIDF (setVelocity)
        public static double MAX_VOLTS = 12.0;

        private final DcMotorEx[] motors;
        private final Gains g;
        private VoltageSensor battery;
        private double batteryVolts = 12, target = 0, velocity = 0, volts = 0;
        private long lastBatteryNs = 0, lastNs = 0;
        private boolean hubMode = false, started = false;
        private double xHat, pCov = 1e6, lastVolts = 0, a, b, K, cachedDt = -1;
        private final double[] errBuf = new double[5];
        private int errN = 0, errI = 0;

        public Controller(com.qualcomm.robotcore.hardware.HardwareMap hardwareMap, Gains gains, String... motorNames) {
            g = gains;
            motors = new DcMotorEx[motorNames.length];
            for (int i = 0; i < motors.length; i++) {
                motors[i] = hardwareMap.get(DcMotorEx.class, motorNames[i]);
                boolean r = i < g.reversed.length && g.reversed[i];
                motors[i].setDirection(r ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
            for (VoltageSensor vs : hardwareMap.voltageSensor) { battery = vs; break; }
            if (USE_STATE_SPACE || !allEncodersOk()) rawMode(); else hubMode();
        }

        /** Wheel speed to hold, in ticks per second. 0 turns the wheel off. */
        public void setTarget(double tps) { target = tps; }

        /** Call once every loop. */
        public void update() {
            long now = System.nanoTime();
            double dt = lastNs == 0 ? 0.02 : Math.min(Math.max((now - lastNs) / 1e9, 1e-3), 0.1);
            lastNs = now;
            // Average only the encoders that work. A dead one reads 0 and would halve the speed,
            // so the controller would think the wheel is slow and drive it far too fast.
            double sum = 0; int n = 0;
            for (int i = 0; i < motors.length; i++) if (encoderOk(i)) { sum += motors[i].getVelocity(); n++; }
            velocity = n == 0 ? motors[0].getVelocity() : sum / n;
            errBuf[errI] = target - velocity; errI = (errI + 1) % errBuf.length; errN = Math.min(errN + 1, errBuf.length);

            if (target <= 0) {   // off: let it coast
                if (hubMode) rawMode();
                setPower(0);
                volts = 0; started = false; lastVolts = 0;
                return;
            }
            if (!USE_STATE_SPACE && allEncodersOk()) {   // the hub's PIDF needs each motor's own encoder; else use state space
                if (!hubMode) hubMode();
                for (DcMotorEx m : motors) m.setVelocity(target);
                return;
            }
            if (hubMode) rawMode();
            if (Math.abs(dt - cachedDt) > 0.002) recompute(dt);
            if (!started) { xHat = velocity; pCov = 1e6; started = true; }
            else {
                double u = lastVolts == 0 ? 0 : lastVolts - g.kS * Math.signum(lastVolts);
                xHat = a * xHat + b * u;                          // Kalman: predict with the motor model...
                pCov = a * a * pCov + g.noise * g.noise;
                double k = pCov / (pCov + g.noise * g.noise);
                xHat += k * (velocity - xHat);                    // ...then correct with the encoders
                pCov *= (1 - k);
            }
            volts = clip(g.kS + g.kV * target + K * (target - xHat), -MAX_VOLTS, MAX_VOLTS);   // feedforward + LQR
            lastVolts = volts;
            setPower(clip(volts / batteryVolts(), -1, 1));
        }

        /** True when the wheel is at speed (average error within the tuned tolerance). */
        public boolean ready() {
            if (target <= 0 || errN == 0) return false;
            double s = 0; for (int i = 0; i < errN; i++) s += errBuf[i];
            return Math.abs(s / errN) < g.tolerance;
        }

        public double getVelocity() { return velocity; }
        public double getTarget() { return target; }
        public double getEstimate() { return hubMode ? velocity : xHat; }
        public void stop() { target = 0; update(); }

        private void setPower(double p) { for (DcMotorEx m : motors) m.setPower(p); }

        private boolean encoderOk(int i) { return g.encoderWorks == null || i >= g.encoderWorks.length || g.encoderWorks[i]; }

        private boolean allEncodersOk() { for (int i = 0; i < motors.length; i++) if (!encoderOk(i)) return false; return true; }

        private void recompute(double dt) {
            cachedDt = dt;
            a = Math.exp(-g.kV / g.kA * dt);
            b = (1 - a) / g.kV;
            double q = 1 / (g.tolerance * g.tolerance), r = 1 / (g.lqrEffort * g.lqrEffort);   // Bryson's rule
            double p = q;
            for (int i = 0; i < 500; i++) {                      // discrete Riccati equation
                double next = q + a * a * p - (a * b * p) * (a * b * p) / (r + b * b * p);
                if (Math.abs(next - p) < 1e-12 * Math.max(1, p)) { p = next; break; }
                p = next;
            }
            K = a * b * p / (r + b * b * p);
        }

        private double batteryVolts() {
            long t = System.nanoTime();
            if (battery != null && t - lastBatteryNs > 100_000_000L) {
                double v = battery.getVoltage();
                if (v > 5) batteryVolts = v;
                lastBatteryNs = t;
            }
            return batteryVolts;
        }

        private void rawMode() { for (DcMotorEx m : motors) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); hubMode = false; }

        private void hubMode() {
            for (DcMotorEx m : motors) {
                m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                m.setVelocityPIDFCoefficients(g.pidfP, 0, 0, g.pidfF);
            }
            hubMode = true;
        }
    }

    private static class Smooth {
        final double[] buf = new double[5]; int n = 0, i = 0;
        double add(double v) { buf[i] = v; i = (i + 1) % buf.length; n = Math.min(n + 1, buf.length);
            double s = 0; for (int k = 0; k < n; k++) s += buf[k]; return s / n; }
    }

    private double now() { return System.nanoTime() / 1e9; }

    private double speed() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double v = motor.getVelocity();   // average of the working encoders
        graph(v);
        logRow(v);
        return v;
    }

    /** Send speed, target, volts and the Kalman estimate to FTC Dashboard (Graph view), 50 times a second. */
    private void graph(double v) {
        long t = System.nanoTime();
        if (t - lastGraphNs < 20_000_000L) return;
        lastGraphNs = t;
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("speed (TPS)", v);
        packet.addLine(step);
        if (!Double.isNaN(graphTarget)) packet.put("target (TPS)", graphTarget);
        if (!Double.isNaN(graphEst)) packet.put("Kalman estimate (TPS)", graphEst);
        if (!Double.isNaN(graphVolts)) packet.put("volts x100", graphVolts * 100);   // x100 so it fits on the same graph as speed
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    private double battery() {
        long t = System.nanoTime();
        if (batterySensor != null && t - lastBatteryReadNs > 100_000_000L) {   // reading is slow; 10 times a second is plenty
            double v = batterySensor.getVoltage();
            if (v > 5) batteryVolts = v;
            lastBatteryReadNs = t;
        }
        return batteryVolts;
    }

    /** Ask for volts; divide by the battery so a tired battery gives the same push. */
    private void setVolts(double volts) {
        if (sdkMode) rawMode();
        graphVolts = clip(volts, -MAX_VOLTS, MAX_VOLTS);
        motor.setPower(clip(graphVolts / battery(), -1, 1));
    }

    private boolean braking = false;

    private void setBrake(boolean on) {
        if (on == braking) return;
        motor.setZeroPowerBehavior(on ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        braking = on;
    }

    private void rawMode() {
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        sdkMode = false;
    }

    private void sdkMode(double p, double f) {
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocityPIDFCoefficients(p, 0, 0, f);
        sdkMode = true;
        graphVolts = Double.NaN;   // the hub picks the power itself; we can't see it
    }

    /** Run `hold` every loop until the speed stops changing; returns {mean speed, noise std}. */
    private double[] settle(Runnable hold, double minS, double maxS, double avgS) {
        List<double[]> trace = new ArrayList<>();
        double t0 = now();
        while (opModeIsActive()) {
            hold.run();
            double t = now() - t0;
            trace.add(new double[]{t, speed()});
            if (t > maxS || (t > minS && settledTrace(trace))) break;
            show("settling... " + fmt(trace.get(trace.size() - 1)[1]) + " TPS");
        }
        // average the last avgS seconds
        double t1 = now();
        List<Double> vals = new ArrayList<>();
        while (opModeIsActive() && now() - t1 < avgS) { hold.run(); vals.add(speed()); }
        if (vals.isEmpty()) return new double[]{0, 0};
        double mean = 0; for (double v : vals) mean += v; mean /= vals.size();
        // noise from differences of neighbouring readings (ignores slow drift); identical repeats are the same reading
        List<Double> d = new ArrayList<>();
        for (int i = 1; i < vals.size(); i++) if (vals.get(i).doubleValue() != vals.get(i - 1).doubleValue()) d.add(vals.get(i) - vals.get(i - 1));
        double s2 = 0; for (double x : d) s2 += x * x;
        double sd = d.isEmpty() ? 0 : Math.sqrt(s2 / d.size() / 2);
        return new double[]{mean, sd};
    }

    /** Settled = mean of the last 0.25 s within 0.5% (or 3 TPS) of the 0.25 s before it. */
    private boolean settledTrace(List<double[]> tr) {
        double tEnd = tr.get(tr.size() - 1)[0];
        double a = 0, b = 0; int na = 0, nb = 0;
        for (int i = tr.size() - 1; i >= 0; i--) {
            double age = tEnd - tr.get(i)[0];
            if (age < 0.25) { a += tr.get(i)[1]; na++; }
            else if (age < 0.5) { b += tr.get(i)[1]; nb++; }
            else break;
        }
        if (na < 3 || nb < 3) return false;
        a /= na; b /= nb;
        return Math.abs(a - b) < Math.max(3, 0.005 * Math.abs(a));
    }

    private double tailMean(List<double[]> tr, double s) {
        double tEnd = tr.get(tr.size() - 1)[0], sum = 0; int n = 0;
        for (double[] p : tr) if (tEnd - p[0] < s) { sum += p[1]; n++; }
        return n == 0 ? 0 : sum / n;
    }

    /** First time the trace crosses `level`, interpolated between samples. */
    private double crossTime(List<double[]> tr, double level) {
        for (int i = 1; i < tr.size(); i++) {
            double v0 = tr.get(i - 1)[1], v1 = tr.get(i)[1];
            if (v0 < level && v1 >= level) {
                double f = (level - v0) / (v1 - v0);
                return tr.get(i - 1)[0] + f * (tr.get(i)[0] - tr.get(i - 1)[0]);
            }
        }
        return -1;
    }

    private void show(String... lines) {
        telemetry.addLine("FLYWHEEL AUTO TUNE  -  " + step);
        for (String l : lines) telemetry.addLine(l);
        // Only the newest few results fit on the Driver Station; everything is in the saved file.
        if (!log.isEmpty()) telemetry.addLine("----");
        for (int i = Math.max(0, log.size() - SCREEN_LINES); i < log.size(); i++) telemetry.addLine(log.get(i));
        telemetry.update();
    }

    private void note(String s) { log.add(s); show(); }

    private boolean fail(String why) {
        rawMode();
        motor.setPower(0);
        note("STOPPED: " + why);
        while (opModeIsActive()) show();
        return false;
    }

    private void waitRelease() { while (opModeIsActive() && (gamepad1.a || gamepad1.b)) show(); }

    private void save() {
        appendToFile(log, "==== " + new java.util.Date() + String.format(Locale.US, "  battery %.2f V ====", battery()));
    }

    // ---- CSV log: one row per speed reading. Plot it with plot_flywheel.py on a computer. ----
    private void openLog() {
        try {
            File f = new File(LOG_FILE);
            if (f.getParentFile() != null) f.getParentFile().mkdirs();
            csv = new java.io.BufferedWriter(new FileWriter(f, false));
            csv.write("time_s,step,trial,target,speed,kalman,volts,event\n");
            csv.flush();
        } catch (Exception e) { csv = null; }
    }
    private void logRow(double v) {
        if (csv == null || csvT0 == 0) return;
        try {
            long n = System.nanoTime();
            csv.write(String.format(Locale.US, "%.4f,%s,%s,%s,%.1f,%s,%s,%s\n", (n - csvT0) / 1e9, clean(step), clean(trial),
                    num(graphTarget), v, num(graphEst), num(graphVolts), clean(event)));
            event = "";
            if (n - lastFlushNs > 100_000_000L) { csv.flush(); lastFlushNs = n; }   // 10x a second, so a live plot keeps up
        } catch (Exception e) { csv = null; }
    }
    private static String clean(String x) { return x.replace(',', ';'); }
    private static String num(double x) { return Double.isNaN(x) ? "" : String.format(Locale.US, "%.2f", x); }
    private void closeLog() {
        try { if (csv != null) csv.close(); } catch (Exception ignored) { }
        csv = null;
    }

    /** The lines to type into the TeleOp, exactly as they should read. */
    private String[] codeLines() {
        return new String[] {
                "g.reversed = new boolean[] {" + motor.reversedList() + "};",
                "g.encoderWorks = new boolean[] {" + motor.encoderList() + "};",
                String.format(Locale.US, "g.pidfP = %.2f;  g.pidfF = %.2f;", sdkP, sdkF),
                String.format(Locale.US, "g.kS = %.4f;  g.kV = %.7f;  g.kA = %.7f;", kS, kV, kA),
                String.format(Locale.US, "g.lqrEffort = %.2f;  g.tolerance = %.1f;  g.noise = %.1f;", ssEffort, tol, noise),
        };
    }

    private void appendToFile(List<String> lines, String header) {
        try {
            File f = new File(RESULTS_FILE);
            File dir = f.getParentFile();
            if (dir != null) dir.mkdirs();
            try (FileWriter w = new FileWriter(f, true)) {
                if (header != null) w.write(header + "\n");
                for (String l : lines) w.write(l + "\n");
                w.write("\n");
            }
        } catch (Exception e) {
            note("Couldn't save: " + e.getMessage());
        }
    }

    private static double clip(double x, double lo, double hi) { return Math.max(lo, Math.min(hi, x)); }

    private static String fmt(double x) { return String.format(Locale.US, "%.0f", x); }
}
