package org.firstinspires.ftc.teamcode.Services;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.Config.NEWShooterConfig;

@Config
public class SOTM {
    public static double LATENCY_S = 0.0993;

    private static final double IN_TO_M = 0.0254;
    public static double Kf = 1.0;
    public static double Ks = 5;
    public static double FILTER_VALUE = 1;

    private final TurretService turretService;
    private double x = 0;
    private double y = 0;
    private boolean isPassive;
    private double compHeading = 0;


    public SOTM(TurretService turretService) {
        this.turretService = turretService;
    }

    public double update(double robotX, double robotY, Velocity robotVel, double heading, boolean isShooting) {
        if(Math.abs(robotVel.vx) >= FILTER_VALUE){
            x = robotX + robotVel.vx * LATENCY_S;
            isPassive = false;
        } else{
            x = robotX;
            isPassive = true;
        }
        if(Math.abs(robotVel.vy) >= FILTER_VALUE){
            y = robotY + robotVel.vy * LATENCY_S;
        } else{
            y = robotY;
        }
        if(Math.abs(robotVel.omega) >= FILTER_VALUE){
            compHeading = heading + robotVel.omega * LATENCY_S;
        } else{
            compHeading = heading;
        }


        double dx = Math.abs(turretService.targetX - x);
        double dy = Math.abs(turretService.targetY - y);
        double dist = Math.hypot(dx, dy);




        double desired = turretService.getRotationAngle(x, y, compHeading);
        turretService.setTargetAngle(desired);
        turretService.updateTurret(y, isPassive, isShooting);

        if (dist < 1e-6) {
            return 0.0;
        }


        //TPS deadzone
        if(robotY > 48.05 && robotY < 93.14) {
            return 920;
        }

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


        return Math.min(baseTPS*Kf + Ks, NEWShooterConfig.TPS_MAX_MECH);
    }
}
