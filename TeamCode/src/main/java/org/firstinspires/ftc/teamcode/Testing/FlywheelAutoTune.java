package org.firstinspires.ftc.teamcode.Testing;

import org.firstinspires.ftc.teamcode.Config.TunedValues;
import org.firstinspires.ftc.teamcode.Services.FlywheelController;
import org.firstinspires.ftc.teamcode.Services.ShooterController;
import org.firstinspires.ftc.teamcode.Services.ShooterTrace;
import org.firstinspires.ftc.teamcode.Services.ShotRecord;

import static org.firstinspires.ftc.teamcode.Config.FlywheelConfig.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.File;
import java.io.FileWriter;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * The robot tunes its own shooter. Press START and keep hands clear.
 *
 * PART 1, no balls, about 90 seconds, fully automatic:
 *   0. Runs the transfer for 1.5 s with no balls -> its free current -> TRANSFER_STUCK_AMPS
 *      (a push that draws much more than this but shoots nothing = jammed).
 *   1. Direction check at 2 V (two motors must not fight).
 *   2. Motor model: 21 voltage steps (1 to 11 V) -> least-squares fit of kS and kV, with R^2.
 *      Then 4 step tests (3 up, 1 down) -> 4 time constants -> median -> kA, with spread.
 *   3. Noise: holds the target on feedforward alone, measures encoder noise and how close
 *      feedforward lands. Sets READY_TOLERANCE_TPS and KALMAN_SENSOR_STDDEV from it.
 *   4. kP search: for 10 kP values, cuts power for FAKE_SHOT_MS (a fake shot), then measures
 *      how fast the wheel is ready again, overshoot, and voltage jitter. Picks the fastest
 *      kP that doesn't overshoot past the ready band or chatter. Re-checks the winner 3 times.
 *   5. Runs the same fake shot with the state-space controller, for comparison.
 *   -> saves everything. Values load automatically next time (TunedValues).
 *
 * PART 2, with balls, optional (the only part that needs a person):
 *   Load balls, press A to fire a burst. Measures the real dip of each ball and sets
 *   SHOT_DIP_TPS to 40% of the typical dip. Also reports feed reliability: how many balls needed
 *   a second push, and any the feed gave up on. Press B when done -> saves again.
 *
 * Everything is also written to /sdcard/FIRST/shooter_logs/ (autotune_*.txt and a
 * characterization CSV you can drop into the simulator page).
 */
@TeleOp(name = "Shooter: Auto Tune", group = "Shooter")
public class FlywheelAutoTune extends LinearOpMode {
    private static final double[] KP_CANDIDATES = {0.002, 0.004, 0.006, 0.009, 0.013, 0.018, 0.025, 0.035, 0.05, 0.07};

    private ShooterController shooter;
    private FlywheelController fw;
    private final List<String> report = new ArrayList<>();
    private final Map<String, Double> results = new LinkedHashMap<>();
    private final StringBuilder charCsv = new StringBuilder("tps,volts\n");
    private String stage = "starting";
    private long lastTelemetry = 0;
    private ShooterTrace trace;
    private int reportLinesTraced = 0;
    private double target, rawStd = 20, freeSpeed;

    /** Thrown to stop cleanly: stop pressed, or a health fault. */
    private static class Abort extends RuntimeException { Abort(String m) { super(m); } }

    private static class Trial { double kp, recoveryMs = Double.POSITIVE_INFINITY, dip, overshoot, voltStd; boolean recovered; }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        shooter = new ShooterController(hardwareMap);
        fw = shooter.flywheel;
        telemetry.addLine("SHOOTER AUTO TUNE");
        telemetry.addLine("Part 1 (about 90 s, NO BALLS): measures the motors, encoder noise, and picks kP.");
        telemetry.addLine("Part 2 (optional): fire real balls to set shot detection.");
        telemetry.addLine("The flywheel will spin up to ~11 V. Keep hands clear. Press START.");
        telemetry.addData("Saved tuning", TunedValues.getStatus());
        telemetry.update();
        waitForStart();
        trace = new ShooterTrace("autotune");
        trace.mark("START");

        try {
            measureFeedAmps();
            directionCheck();
            characterize();
            measureNoise();
            tuneKp();
            compareStateSpace();
            save("Part 1");
            ballTest();
        } catch (Abort a) {
            report.add("STOPPED: " + a.getMessage());
        } catch (RuntimeException e) {
            // A bug, not a robot problem: keep the details so it can be fixed from the log.
            report.add("CRASHED: " + e);
            StackTraceElement[] st = e.getStackTrace();
            for (int i = 0; i < Math.min(6, st.length); i++) report.add("    at " + st[i]);
            throw e;
        } finally {
            fw.setTargetTps(0);
            fw.setManualVolts(0.0);
            fw.update();
            traceStep();
            report.add(trace.getError() != null ? trace.getError()
                    : "Loop log: " + trace.getPath() + " (" + trace.getRows() + " rows)");
            trace.close();
            writeReport();
        }
        while (opModeIsActive()) {
            fw.update();
            telemetry.addLine("AUTO TUNE FINISHED");
            for (String line : report) telemetry.addLine(line);
            telemetry.addData("Saved", TunedValues.getStatus());
            telemetry.update();
        }
    }

    // ------------------------------------------------------------------ Part 1

    private void measureFeedAmps() {
        stage = "0/5 transfer current, no balls (1.5 s)";
        long t0 = System.nanoTime();
        List<Double> amps = new ArrayList<>();
        while (sec(t0) < 1.5) {
            double a = shooter.runFeedAndReadAmps();
            if (sec(t0) > 0.5) amps.add(a); // skip the start-up surge
            step();
        }
        shooter.stopFeedForTest();
        double free = mean(amps);
        TRANSFER_STUCK_AMPS = Math.round(Math.max(2 * free, free + 1.0) * 10) / 10.0;
        results.put("TRANSFER_STUCK_AMPS", TRANSFER_STUCK_AMPS);
        report.add(f("Transfer free current %.2f A -> TRANSFER_STUCK_AMPS %.1f A.", free, TRANSFER_STUCK_AMPS));
    }

    private void directionCheck() {
        stage = "1/5 direction check (2 V)";
        fw.setModelChecks(false); // the model isn't measured yet
        holdVolts(2.0, 1.0, 0.3);
        boolean stalled = Math.abs(fw.getMotor1Tps()) + Math.abs(fw.getMotor2Tps()) < 100;
        String pair = fw.checkMotorPair();
        double amps = Math.max(fw.getMotor1Amps(), fw.getMotor2Amps());
        if (stalled && amps > 0.8) throw new Abort(f("Encoders read ~0 at 2 V with %.1f A: the wheel is NOT turning. Motors FIGHTING (flip FLYWHEEL_2_REVERSED) or a jam.", amps));
        if (stalled) throw new Abort(f("Encoders read ~0 at 2 V but current is low (%.1f A), so the motors are probably turning: NO ENCODER SIGNAL. Check encoder cables and SPEED_FROM_MOTOR.", amps));
        if (pair != null) throw new Abort(pair);
        report.add("Direction check passed.");
    }

    private void characterize() {
        stage = "2/5 motor model: voltage steps";
        List<double[]> pts = new ArrayList<>();
        for (double v = 1.0; v <= 11.0 + 1e-9; v += 0.5) {
            double tps = holdVolts(v, 1.2, 0.4);
            charCsv.append(String.format(Locale.US, "%.1f,%.2f\n", tps, v));
            if (tps > 50) pts.add(new double[]{tps, v}); // below breakaway: not on the line
        }
        if (pts.size() < 5) throw new Abort("Wheel barely moved during the voltage steps. Check for a jam or encoder.");
        double n = pts.size(), sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double[] p : pts) { sx += p[0]; sy += p[1]; sxx += p[0] * p[0]; sxy += p[0] * p[1]; }
        double newKv = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        double newKs = (sy - newKv * sx) / n;
        double ssRes = 0, ssTot = 0, worst = 0;
        for (double[] p : pts) {
            double r = p[1] - (newKs + newKv * p[0]);
            ssRes += r * r;
            ssTot += (p[1] - sy / n) * (p[1] - sy / n);
            worst = Math.max(worst, Math.abs(r));
        }
        double r2 = 1 - ssRes / ssTot;
        kS = newKs;
        kV = newKv;
        freeSpeed = (12 - kS) / kV;
        report.add(f("kS %.3f V, kV %.5f V/TPS (fit of %d points, R^2 %.4f, worst miss %.2f V)", kS, kV, pts.size(), r2, worst));
        if (r2 < 0.98) report.add("  WARNING: R^2 under 0.98. Something rubs or slips; fix it and rerun.");

        stage = "2/5 motor model: step tests";
        List<Double> taus = new ArrayList<>();
        for (double v : new double[]{4, 7, 10}) {
            coastToStop();
            double vss = (v - kS) / kV, goal = 0.632 * vss;
            long t0 = System.nanoTime();
            fw.setManualVolts(v);
            while (fw.getRawTps() < goal) { step(); if (sec(t0) > 3) throw new Abort("Step test never reached 63%."); }
            taus.add(sec(t0));
            holdVolts(v, Math.max(0.8, 5 * taus.get(taus.size() - 1)), 0.2);
        }
        double hi = fw.getRawTps(), lo = (4 - kS) / kV, goal = hi - 0.632 * (hi - lo); // now at 10 V: step DOWN to 4 V
        long t0 = System.nanoTime();
        fw.setManualVolts(4.0);
        while (fw.getRawTps() > goal) { step(); if (sec(t0) > 3) throw new Abort("Down-step never reached 63%."); }
        taus.add(sec(t0));
        List<Double> sorted = new ArrayList<>(taus);
        Collections.sort(sorted);
        double tau = 0.5 * (sorted.get(1) + sorted.get(2)); // median of 4
        double spread = (sorted.get(3) - sorted.get(0)) / tau * 100;
        kA = kV * tau;
        report.add(f("kA %.5f (time constant %.0f ms, 4 tests within %.0f%%)", kA, tau * 1000, spread));
        if (spread > 25) report.add("  WARNING: step tests disagree by more than 25%. Belt slip or a loose wheel?");
        report.add(f("Free speed at 12 V about %.0f TPS.", freeSpeed));
        results.put("kS", kS);
        results.put("kV", kV);
        results.put("kA", kA);
        fw.setManualVolts(null);
        fw.setModelChecks(true);
    }

    private void measureNoise() {
        stage = "3/5 encoder noise";
        target = TARGET_TPS < 0.8 * freeSpeed ? TARGET_TPS : 0.6 * freeSpeed;
        USE_STATE_SPACE = false;
        double savedKp = kP;
        kP = 0; // feedforward only
        fw.setTargetTps(target);
        waitSec(1.5);
        List<Double> raw = new ArrayList<>(), est = new ArrayList<>(), loop = new ArrayList<>();
        long t0 = System.nanoTime();
        while (sec(t0) < 2.0) { step(); raw.add(fw.getRawTps()); est.add(fw.getTps()); loop.add(fw.getLoopMs()); }
        kP = savedKp;
        rawStd = Math.max(1, std(raw));
        double estStd = std(est), ffErr = (mean(est) - target) / target * 100;
        READY_TOLERANCE_TPS = Math.round(Math.max(10, Math.min(60, 3 * estStd + 5)));
        KALMAN_SENSOR_STDDEV = Math.max(5, Math.round(rawStd));
        results.put("READY_TOLERANCE_TPS", READY_TOLERANCE_TPS);
        results.put("KALMAN_SENSOR_STDDEV", KALMAN_SENSOR_STDDEV);
        report.add(f("Test speed %.0f TPS. Feedforward alone lands %.1f%% from target.", target, ffErr));
        if (Math.abs(ffErr) > 5) report.add("  WARNING: feedforward is off by more than 5%. The model doesn't fit well.");
        report.add(f("Encoder noise %.1f TPS raw, %.1f filtered -> ready tolerance %.0f TPS. Loop %.1f ms.", rawStd, estStd, READY_TOLERANCE_TPS, mean(loop)));
    }

    private void tuneKp() {
        stage = "4/5 kP search (fake shots)";
        USE_STATE_SPACE = false;
        List<Trial> trials = new ArrayList<>();
        Trial best = null;
        int worseInARow = 0;
        for (double c : KP_CANDIDATES) {
            kP = c;
            Trial t = fakeShot();
            trials.add(t);
            boolean ok = t.recovered && t.overshoot <= READY_TOLERANCE_TPS && t.voltStd <= 1.0;
            report.add(f("  kP %.3f: ready again %s, overshoot %.0f, volts jitter %.2f %s", c,
                    t.recovered ? f("%.0f ms", t.recoveryMs) : "never", t.overshoot, t.voltStd, ok ? "" : "(rejected)"));
            if (ok && (best == null || t.recoveryMs < 0.95 * best.recoveryMs)) { best = t; worseInARow = 0; }
            else if (best != null && ++worseInARow >= 2) break; // past the sweet spot
        }
        if (best == null) {
            kP = KP_CANDIDATES[0];
            report.add("No kP passed. Using the smallest. Check the fake-shot graph on Dashboard.");
        } else {
            kP = best.kp;
            double sum = 0;
            for (int i = 0; i < 3; i++) sum += fakeShot().recoveryMs;
            report.add(f("kP %.3f chosen: ready again in %.0f ms on average (3 re-checks).", kP, sum / 3));
        }
        results.put("kP", kP);
    }

    private void compareStateSpace() {
        stage = "5/5 state-space comparison";
        USE_STATE_SPACE = true;
        double sum = 0;
        int ok = 0;
        for (int i = 0; i < 3; i++) { Trial t = fakeShot(); if (t.recovered) { sum += t.recoveryMs; ok++; } }
        USE_STATE_SPACE = false;
        report.add(ok > 0 ? f("State space: ready again in %.0f ms on average. (Switch with USE_STATE_SPACE.)", sum / ok)
                : "State space never recovered within 1.5 s with these settings.");
    }

    /** Cut power for FAKE_SHOT_MS, then measure the recovery with the current controller. */
    private Trial fakeShot() {
        Trial t = new Trial();
        t.kp = kP;
        fw.setTargetTps(target);
        long w = System.nanoTime();
        while (!fw.isReady() && sec(w) < 2) step();
        waitSec(0.4);
        double before = fw.getTps();
        fw.setManualVolts(0.0);
        long cut = System.nanoTime();
        while (sec(cut) * 1000 < FAKE_SHOT_MS) step();
        fw.setTargetTps(target); // controller back on
        long t0 = System.nanoTime();
        double min = fw.getTps();
        List<Double> volts = new ArrayList<>();
        long rec = -1;
        while (sec(t0) < 1.5) {
            step();
            min = Math.min(min, fw.getTps());
            if (rec < 0 && fw.isReady()) { rec = System.nanoTime(); t.recovered = true; t.recoveryMs = (rec - t0) / 1e6; }
            if (rec > 0) {
                t.overshoot = Math.max(t.overshoot, fw.getTps() - target);
                volts.add(fw.getAppliedVolts());
                if (sec(rec) > 0.6) break;
            }
        }
        t.dip = before - min;
        t.voltStd = volts.isEmpty() ? 0 : std(volts);
        return t;
    }

    // ------------------------------------------------------------------ Part 2

    private void ballTest() {
        stage = "Part 2: ball test";
        SHOT_DIP_TPS = Math.max(30, Math.round(5 * rawStd));
        shooter.spinUp(target);
        List<Double> dips = new ArrayList<>(), spreads = new ArrayList<>();
        while (true) {
            int choice = waitForAorB("Load " + BALLS_PER_BURST + " balls. A = fire a test burst, B = " + (dips.isEmpty() ? "skip" : "finish and save"));
            if (choice == 1) break;
            int before = shooter.getShots().size(), failsBefore = shooter.getFeedFailures().size();
            int retriesBefore = shooter.getTotalRetries();
            shooter.fire(BALLS_PER_BURST);
            while (shooter.isBusy()) step();
            List<ShotRecord> burst = shooter.getShots().subList(before, shooter.getShots().size());
            List<ShotRecord> failed = shooter.getFeedFailures().subList(failsBefore, shooter.getFeedFailures().size());
            int retries = shooter.getTotalRetries() - retriesBefore;
            double lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
            for (ShotRecord s : burst) {
                dips.add(s.targetTps - s.minTps);
                lo = Math.min(lo, s.tpsAtFeed);
                hi = Math.max(hi, s.tpsAtFeed);
            }
            if (burst.size() > 1) spreads.add(hi - lo);
            report.add(f("Burst: %d of %d balls detected, %d re-pushes%s", burst.size(), BALLS_PER_BURST, retries,
                    burst.isEmpty() ? "" : f(", speed at feed varied by %.0f TPS", hi - lo)));
            if (shooter.getLastFeedProblem() != null) report.add("  " + shooter.getLastFeedProblem());
            // A ball that "didn't feed" but still slowed the wheel clearly WAS shot: threshold too high.
            boolean thresholdTooHigh = false;
            for (ShotRecord s : failed) if (s.targetTps - s.minTps > 3 * rawStd + READY_TOLERANCE_TPS) thresholdTooHigh = true;
            if (thresholdTooHigh) {
                SHOT_DIP_TPS = Math.max(Math.round(4 * rawStd), Math.round(SHOT_DIP_TPS * 0.6));
                report.add(f("  The wheel DID dip but less than the threshold: lowered to %.0f TPS. Fire again.", SHOT_DIP_TPS));
            } else if (!failed.isEmpty()) {
                report.add("  No dip at all on the last ball: a real misfeed or out of balls (not a threshold problem).");
            }
        }
        if (dips.isEmpty()) { report.add("Ball test skipped."); return; }
        List<Double> sorted = new ArrayList<>(dips);
        Collections.sort(sorted);
        double median = sorted.get(sorted.size() / 2);
        SHOT_DIP_TPS = Math.round(Math.max(4 * rawStd, 0.4 * median));
        results.put("SHOT_DIP_TPS", SHOT_DIP_TPS);
        report.add(f("Typical ball dip %.0f TPS -> SHOT_DIP_TPS %.0f.", median, SHOT_DIP_TPS));
        if (!spreads.isEmpty()) report.add(f("Speed at feed varied by %.0f TPS per burst on average.", mean(spreads)));
        double firstTry = shooter.getFirstTryRate();
        if (!Double.isNaN(firstTry)) {
            report.add(f("Feed: %.0f%% of balls went in on the first push, %d re-pushes, %d given up.",
                    100 * firstTry, shooter.getTotalRetries(), shooter.getFeedFailures().size()));
            if (firstTry < 0.9) report.add("  Under 90%: the transfer slips on the ball. More compression/grip, or a higher feed power, fixes it at the source.");
        }
        save("Part 2");
    }

    // ------------------------------------------------------------------ helpers

    private void step() {
        if (!opModeIsActive()) throw new Abort("stop pressed");
        shooter.update(); // updates the flywheel too
        traceStep();
        if (fw.getFault() != null) throw new Abort(fw.getFault());
        long now = System.nanoTime();
        if (now - lastTelemetry > 100_000_000L) {
            lastTelemetry = now;
            telemetry.addData("Stage", stage);
            telemetry.addData("tps", fw.getTps());
            telemetry.addData("raw_tps", fw.getRawTps());
            telemetry.addData("target_tps", fw.getTargetTps());
            telemetry.addData("volts", fw.getAppliedVolts());
            if (fw.getPendingProblem() != null) telemetry.addLine("!! " + fw.getPendingProblem());
            for (int i = Math.max(0, report.size() - 8); i < report.size(); i++) telemetry.addLine(report.get(i));
            telemetry.update();
        }
    }

    /** One trace row; every new report line also goes in the trace as an event. */
    private void traceStep() {
        while (reportLinesTraced < report.size()) trace.mark(report.get(reportLinesTraced++));
        trace.log(stage, shooter);
    }

    private double holdVolts(double volts, double seconds, double avgLast) {
        fw.setManualVolts(volts);
        long t0 = System.nanoTime();
        double sum = 0;
        int n = 0;
        while (sec(t0) < seconds) {
            step();
            if (sec(t0) > seconds - avgLast) { sum += fw.getRawTps(); n++; }
        }
        return n == 0 ? 0 : sum / n;
    }

    private void coastToStop() {
        fw.setManualVolts(0.0);
        long t0 = System.nanoTime();
        while (Math.abs(fw.getRawTps()) > 30 && sec(t0) < 8) step();
        waitSec(0.3);
    }

    private void waitSec(double s) { long t0 = System.nanoTime(); while (sec(t0) < s) step(); }

    /** 0 = A, 1 = B. Keeps the wheel running meanwhile. */
    private int waitForAorB(String prompt) {
        String old = stage;
        stage = prompt;
        while (gamepad1.a || gamepad1.b) step();
        while (true) {
            step();
            if (gamepad1.a) { trace.mark("A pressed"); stage = old; return 0; }
            if (gamepad1.b) { trace.mark("B pressed"); stage = old; return 1; }
        }
    }

    private void save(String which) {
        String s = TunedValues.save(results);
        report.add(which + ": " + s);
    }

    private void writeReport() {
        try {
            File dir = new File(TunedValues.DIR);
            dir.mkdirs();
            long t = System.currentTimeMillis();
            try (FileWriter w = new FileWriter(new File(dir, "autotune_" + t + ".txt"))) {
                for (String line : report) w.write(line + "\n");
                for (Map.Entry<String, Double> e : results.entrySet()) w.write(e.getKey() + " = " + e.getValue() + "\n");
            }
            try (FileWriter w = new FileWriter(new File(dir, "characterization_" + t + ".csv"))) { w.write(charCsv.toString()); }
        } catch (Exception e) {
            report.add("Could not write report: " + e.getMessage());
        }
    }

    private static double sec(long t0) { return (System.nanoTime() - t0) / 1e9; }
    private static double mean(List<Double> xs) { double s = 0; for (double x : xs) s += x; return xs.isEmpty() ? 0 : s / xs.size(); }
    private static double std(List<Double> xs) {
        double m = mean(xs), s = 0;
        for (double x : xs) s += (x - m) * (x - m);
        return xs.size() < 2 ? 0 : Math.sqrt(s / (xs.size() - 1));
    }
    private static String f(String fmt, Object... a) { return String.format(Locale.US, fmt, a); }
}
