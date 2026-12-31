package org.firstinspires.ftc.teamcode.Config;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

@Config
public class Storage {
    //Just a test pose incase auto never sets it/
    public static Pose autoPose = new Pose(132.8 ,9.3,Math.toRadians(90));
    public static boolean fourBalls = false;
}
