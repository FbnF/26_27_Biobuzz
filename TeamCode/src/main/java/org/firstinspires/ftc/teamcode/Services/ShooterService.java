package org.firstinspires.ftc.teamcode.Services;

import org.firstinspires.ftc.teamcode.Config.ShooterConfig;
//import org.firstinspires.ftc.teamcode.utils.Calculations;
import org.firstinspires.ftc.teamcode.Services.LLService;
import org.firstinspires.ftc.teamcode.Config.LimelightShooterConfig;

// Ballistics math
public class ShooterService {

    private static ShooterService instance = null;
    private boolean isBlue = false;
    private double lastTargetTPS = 0.0;
    private static final double MAX_ALLOWED_TPS = 1690.0;

    // Telemetry fields
    private double physicsTPS = 0.0;
    private double tableTPS = 0.0;
    private double baseTPS = 0.0;
    private double finalTPS = 0.0;

    public static ShooterService getInstance() {
        if (instance == null) instance = new ShooterService();
        return instance;
    }

    public void setIsBlue(boolean blue) { this.isBlue = blue; }

    public double calculateVelocity(double distanceInches, boolean targetVisible, boolean currentlySeeing) {
        if (!targetVisible || distanceInches < ShooterConfig.MIN_RANGE_IN) {
            physicsTPS = tableTPS = baseTPS = finalTPS = 0.0;
            return lastTargetTPS * 0.8;
        }

        // HOLD logic: If we have vision buffer but aren't TRULY seeing the tag right now,
        // hold the last calculated speed to prevent varying/hunting.
        if (!currentlySeeing) {
            return lastTargetTPS;
        }

        // Physics TPS
       /* physicsTPS = Calculations.computeTPSFromRangeInches(
                ShooterConfig.G,
                distanceInches,
                ShooterConfig.LAUNCH_DEG,
                ShooterConfig.SHOOTER_H_M,
                ShooterConfig.TARGET_H_M,
                ShooterConfig.WHEEL_RADIUS_M,
                ShooterConfig.EFFICIENCY,
                ShooterConfig.TICKS_PER_REV
        );*/
        if (!Double.isFinite(physicsTPS)) physicsTPS = 0.0;

        // Table TPS (Look up by Tag Group A vs Group B)
    /*    int tagId = VisionService.getInstance().getCurrentTagId();
        boolean isGroupB = ShooterConfig.isGroupB(tagId);
        double[] distTable = isGroupB ? ShooterConfig.DIST_IN_GROUP_B : ShooterConfig.DIST_IN_GROUP_A;
        double[] tpsTable = isGroupB ? ShooterConfig.TPS_AT_DIST_GROUP_B : ShooterConfig.TPS_AT_DIST_GROUP_A;
        tableTPS = interpolate(distanceInches, distTable, tpsTable);
*/
        // Select and scale
        double[] distTable = ShooterConfig.DIST_IN_GROUP_A;
        double[] tpsTable = ShooterConfig.TPS_AT_DIST_GROUP_A;
        tableTPS = interpolate(distanceInches, distTable, tpsTable);
        double scaled = ShooterConfig.USE_TABLE ? tableTPS : (tableTPS * ShooterConfig.TPS_SCALE + ShooterConfig.TPS_OFFSET);

        finalTPS = Math.min(scaled, MAX_ALLOWED_TPS);
        finalTPS = Math.min(finalTPS, ShooterConfig.TPS_MAX_AUTO);

        lastTargetTPS = finalTPS;
        return finalTPS;
    }

  /*  public double getFeedPower(double distanceInches) {
        int tagId = VisionService.getInstance().getCurrentTagId();
        boolean isGroupB = ShooterConfig.isGroupB(tagId);
        double[] distTable = isGroupB ? ShooterConfig.DIST_IN_GROUP_B : ShooterConfig.DIST_IN_GROUP_A;
        double[] pwrTable = isGroupB ? ShooterConfig.FEED_POWER_GROUP_B : ShooterConfig.FEED_POWER_GROUP_A;
        return interpolate(distanceInches, distTable, pwrTable);
    }

    public double getSidePower(double distanceInches) {
        int tagId = VisionService.getInstance().getCurrentTagId();
        boolean isGroupB = ShooterConfig.isGroupB(tagId);
        double[] distTable = isGroupB ? ShooterConfig.DIST_IN_GROUP_B : ShooterConfig.DIST_IN_GROUP_A;
        double[] pwrTable = isGroupB ? ShooterConfig.SIDE_POWER_GROUP_B : ShooterConfig.SIDE_POWER_GROUP_A;
        return interpolate(distanceInches, distTable, pwrTable);
    }*/

    private double interpolate(double x, double[] xTable, double[] yTable) {
        if (xTable == null || yTable == null || xTable.length < 2) return 0.0;
        if (x <= xTable[0]) return yTable[0];
        int last = xTable.length - 1;
        if (x >= xTable[last]) return yTable[last];

        int i = 0;
        while (i < last - 1 && x > xTable[i + 1]) i++;

        double x0 = xTable[i];
        double x1 = xTable[i + 1];
        double y0 = yTable[i];
        double y1 = yTable[i + 1];

        return y0 + (x - x0) * (y1 - y0) / (x1 - x0);
    }

    public void reset() { lastTargetTPS = 0.0; }

    public double getPhysicsTPS() { return physicsTPS; }
    public double getTableTPS() { return tableTPS; }
    public double getBaseTPS() { return baseTPS; }
    public double getFinalTPS() { return finalTPS; }
}
