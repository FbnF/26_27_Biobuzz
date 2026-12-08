package org.firstinspires.ftc.teamcode.Services;

/** One ball. The point: every miss can be checked against what the wheel was actually doing. */
public class ShotRecord {
    public int index;            // 1..n within the burst
    public int burst;
    public double targetTps;
    public double tpsAtFeed;     // wheel speed when we started pushing this ball
    public double minTps;        // lowest speed during the shot (how hard the ball loaded the wheel)
    public double waitedMs;      // how long we waited for "ready" before feeding
    public double recoveryMs;    // time from shot detected until ready again
    public double batteryVolts;
    public int feedAttempts;     // pushes it took (1 = first try; more = it misfed and was retried)
    public double feedMs;        // from "this ball's turn" until it left (or we gave up), retries included
    public String result = "?";  // "made" / "miss" marked by a person; "not fed" = feed gave up

    public static String csvHeader() {
        return "burst,ball,target_tps,tps_at_feed,min_tps,dip_tps,waited_ms,recovery_ms,battery_v,feed_attempts,feed_ms,result";
    }

    public String toCsv() {
        return String.format(java.util.Locale.US, "%d,%d,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.2f,%d,%.0f,%s",
                burst, index, targetTps, tpsAtFeed, minTps, targetTps - minTps, waitedMs, recoveryMs,
                batteryVolts, feedAttempts, feedMs, result);
    }
}
