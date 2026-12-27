package org.firstinspires.ftc.teamcode.Services;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.Config.NEWShooterConfig;

@Config
public class SOTM {
    public static double LATENCY_S = 0.12;

    private static final double IN_TO_M = 0.0254;

    private final TurretService turretService;

    public SOTM(TurretService turretService) {
        this.turretService = turretService;
    }

    public double update(double robotX, double robotY, Velocity robotVel) {
        double x = robotX + robotVel.vx * LATENCY_S;
        double y = robotY + robotVel.vy * LATENCY_S;

        double dx = turretService.targetX - x;
        double dy = turretService.targetY - y;
        double dist = Math.hypot(dx, dy);

        if (dist < 1e-6) {
            return 0.0;
        }

        double baseTPS = ShooterService.getInstance().calculateInterprolateValue(
                dist,
                NEWShooterConfig.DIST_IN_GROUP,
                NEWShooterConfig.TPS_AT_DIST_GROUP,
                NEWShooterConfig.TPS_MAX_MECH);

        double aimX = dx / dist;
        double aimY = dy / dist;
        double uToward = (robotVel.vx * aimX + robotVel.vy * aimY) * IN_TO_M;

        double distM = dist * IN_TO_M;
        double w0 = exitSpeedFor(distM, 0.0);
        double w = exitSpeedFor(distM, uToward);
        if (w0 <= 0.0 || w <= 0.0) {
            return baseTPS;
        }

        double targetTPS = baseTPS * (w / w0);
        return Math.min(targetTPS, NEWShooterConfig.TPS_MAX_MECH);
    }

    /**
     * Ball exit speed (m/s) that passes the target height at horizontal distance R (m)
     * with the fixed hood angle, when the robot moves toward the target at uToward (m/s).
     * Returns -1 when there is no solution.
     */
    private static double exitSpeedFor(double R, double uToward) {
        double theta = Math.toRadians(NEWShooterConfig.LAUNCH_DEG);
        double cos = Math.cos(theta);
        double sin = Math.sin(theta);
        double h = NEWShooterConfig.TARGET_H_M - NEWShooterConfig.SHOOTER_H_M;
        double g = NEWShooterConfig.G;

        // h = (w sin) t - g t^2 / 2,  t = R / (w cos + u)
        double a = h * cos * cos - R * sin * cos;
        double b = uToward * (2.0 * h * cos - R * sin);
        double c = h * uToward * uToward + 0.5 * g * R * R;

        if (a >= 0.0) {
            return -1.0;
        }
        double disc = b * b - 4.0 * a * c;
        if (disc < 0.0) {
            return -1.0;
        }
        // One positive root (c > 0, a < 0).
        return 2.0 * c / (Math.sqrt(disc) - b);
    }
}
