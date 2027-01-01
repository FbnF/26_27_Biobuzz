package org.firstinspires.ftc.teamcode.Auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Services.AutoCommands;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Config
@Autonomous(name = "Tip1P1", group = "Autonomous")
public class Tip1P1 extends OpMode {

    private Follower follower;
    private AutoCommands auto;

    private final PoseFactory p = PoseFactory.degrees();

    public static double START_X = 86.1581;
    public static double START_Y = 132.5993;
    public static double START_ROT = 270.0;
    public static double POINT1_CONTROL1_X = 123.5528;
    public static double POINT1_CONTROL1_Y = 110.5125;

    public static double POINT1_X = 126.8894;
    public static double POINT1_Y = 50.069;
    public static double POINT1_ROT = 270;
    private Path path1;

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        setPaths();
        auto = new AutoCommands(hardwareMap, follower,
                new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry()));
    }

    @Override
    public void init_loop() {
        follower.update();
        auto.aimTurret();
        telemetry.addLine("Tip2P1 Auto Ready");
        telemetry.update();
    }

    @Override
    public void start() {
        auto.start();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        auto.update();
        Scheduler.execute();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        auto.stop();
    }

    private Command autoRoutine() {
        return sequential(
                auto.shootAfter(500, 2.0), // shoot preloaded
                parallel(
                        follow(follower, path1), // park
                        auto.park()
                )
        );
    }

    private void setPaths() {
        Pose start = p.of(START_X, START_Y, START_ROT);
        Pose point1Control1 = p.of(POINT1_CONTROL1_X, POINT1_CONTROL1_Y, 0);
        Pose point1 = p.of(POINT1_X, POINT1_Y, POINT1_ROT);
        follower.setPose(start);
        path1 = curve(start, point1Control1, point1).linear(start, point1);
    }
}