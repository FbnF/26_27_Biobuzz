package org.firstinspires.ftc.teamcode.Services;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.Config.NEWShooterConfig;

@Config
public class SOTM {
    public static double LATENCY_S = 0.85;

    private static final double IN_TO_M = 0.0254;
    public static double CORRECTION_CONSTANT = 1.0;

    private final TurretService turretService;

    public SOTM(TurretService turretService) {
        this.turretService = turretService;
    }

    public double update(double robotX, double robotY, Velocity robotVel, double heading) {
        double x = robotX + robotVel.vx * LATENCY_S;
        double y = robotY + robotVel.vy * LATENCY_S;

        double dx = Math.abs(turretService.targetX - x);
        double dy = Math.abs(turretService.targetY - y);
        double dist = Math.hypot(dx, dy);

        if (dist < 1e-6) {
            return 0.0;
        }



        double desired = turretService.getRotationAngle(false, x, y, heading);
        turretService.setTargetAngle(desired);
        turretService.updateTurret(y);
        double baseTPS = ShooterService.getInstance().calculateInterprolateValue(
                dist,
                NEWShooterConfig.DIST_IN_GROUP,
                NEWShooterConfig.TPS_AT_DIST_GROUP,
                NEWShooterConfig.TPS_MAX_MECH);
/*
        double aimX = dx / dist;
        double aimY = dy / dist;
        double uToward = (robotVel.vx * aimX + robotVel.vy * aimY) * IN_TO_M;

        double distM = dist * IN_TO_M;
        double w0 = exitSpeedFor(distM, 0.0);
        double w = exitSpeedFor(distM, uToward);
        if (w0 <= 0.0 || w <= 0.0) {
            return baseTPS;
        }*/

        double targetTPS = baseTPS;
        return Math.min(targetTPS*CORRECTION_CONSTANT, NEWShooterConfig.TPS_MAX_MECH);
    }
}
