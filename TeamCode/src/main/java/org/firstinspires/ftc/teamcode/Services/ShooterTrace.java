package org.firstinspires.ftc.teamcode.Services;

import org.firstinspires.ftc.teamcode.Config.TunedValues;

import static org.firstinspires.ftc.teamcode.Config.FlywheelConfig.*;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * One CSV row per loop: everything the flywheel and feed were doing, for debugging off the robot.
 *
 * Saved to /sdcard/FIRST/shooter_logs/trace_<opmode>_<date-time>.csv. Written to disk every
 * half second, so a crash or power cut loses at most the last half second.
 *
 * mark("text") puts a note in the "event" column of the next row (button presses, test stages,
 * results), so the graph can be lined up with what people saw (and with videos: the first
 * column is seconds since START, and "wall_clock" is the phone's clock).
 *
 * Logging can never crash an OpMode: if writing fails, it turns itself off and getError() says why.
 */
public class ShooterTrace {
    private static final String HEADER =
            "t_s,wall_clock,stage,event,target_tps,raw_tps,motor1_tps,motor2_tps,est_tps," +
            "applied_v,battery_v,motor1_amps,motor2_amps,loop_ms,ready,shooter_state," +
            "intake_amps,feed_problem,pending_problem,fault,kS,kV,kA,kP,state_space,encoders";

    private BufferedWriter out;
    private final String path;
    private final long startNanos = System.nanoTime();
    private long lastFlushNanos = startNanos;
    private String pendingEvent = "";
    private String error = null;
    private int rows = 0;

    public ShooterTrace(String opModeName) {
        String stamp = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(new Date());
        path = TunedValues.DIR + "/trace_" + opModeName + "_" + stamp + ".csv";
        try {
            new File(TunedValues.DIR).mkdirs();
            out = new BufferedWriter(new FileWriter(path));
            out.write(HEADER + "\n");
            out.flush();
        } catch (Exception e) {
            fail(e);
        }
    }

    /** Note for the next row's "event" column. Several notes in one loop are joined with " | ". */
    public void mark(String event) {
        if (event == null || event.isEmpty()) return;
        pendingEvent = pendingEvent.isEmpty() ? event : pendingEvent + " | " + event;
    }

    /** Call once per loop, AFTER shooter.update(). */
    public void log(String stage, ShooterController shooter) {
        if (out == null) return;
        try {
            FlywheelController fw = shooter.flywheel;
            long now = System.nanoTime();
            StringBuilder r = new StringBuilder(256);
            r.append(String.format(Locale.US, "%.4f", (now - startNanos) / 1e9)).append(',')
             .append(String.format(Locale.US, "%tT.%<tL", System.currentTimeMillis())).append(',')
             .append(csv(stage)).append(',')
             .append(csv(pendingEvent)).append(',')
             .append(num(fw.getTargetTps())).append(',')
             .append(num(fw.getRawTps())).append(',')
             .append(num(fw.getMotor1Tps())).append(',')
             .append(num(fw.getMotor2Tps())).append(',')
             .append(num(fw.getTps())).append(',')
             .append(String.format(Locale.US, "%.3f", fw.getAppliedVolts())).append(',')
             .append(String.format(Locale.US, "%.3f", fw.getBatteryVolts())).append(',')
             .append(String.format(Locale.US, "%.2f", fw.getMotor1Amps())).append(',')
             .append(String.format(Locale.US, "%.2f", fw.getMotor2Amps())).append(',')
             .append(String.format(Locale.US, "%.2f", fw.getLoopMs())).append(',')
             .append(fw.isReady() ? 1 : 0).append(',')
             .append(shooter.getState()).append(',')
             .append(String.format(Locale.US, "%.2f", shooter.getIntakeAmps())).append(',')
             .append(csv(shooter.getLastFeedProblem())).append(',')
             .append(csv(fw.getPendingProblem())).append(',')
             .append(csv(fw.getFault())).append(',')
             .append(String.format(Locale.US, "%.4f,%.6f,%.6f,%.5f", kS, kV, kA, kP)).append(',')
             .append(fw.getController() instanceof StateSpaceVelocityController ? 1 : 0).append(',')
             .append(csv(fw.getEncoderStatus()))
             .append('\n');
            out.write(r.toString());
            pendingEvent = "";
            rows++;
            if (now - lastFlushNanos > 500_000_000L) {
                out.flush();
                lastFlushNanos = now;
            }
        } catch (Exception e) {
            fail(e);
        }
    }

    public void close() {
        if (out == null) return;
        try { out.flush(); out.close(); } catch (Exception ignored) { }
        out = null;
    }

    public String getPath() { return path; }
    public int getRows() { return rows; }
    /** null = logging fine. */
    public String getError() { return error; }

    private void fail(Exception e) {
        error = "trace logging off: " + e.getMessage();
        try { if (out != null) out.close(); } catch (Exception ignored) { }
        out = null;
    }

    private static String num(double v) { return String.format(Locale.US, "%.1f", v); }

    /** Quote text so commas inside messages don't break the columns. */
    private static String csv(String s) {
        if (s == null || s.isEmpty()) return "";
        return '"' + s.replace("\"", "'").replace('\n', ' ') + '"';
    }
}
