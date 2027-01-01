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
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Config
@Autonomous(name = "Tip1FlowerP1", group = "Autonomous")
public class Tip1FlowerP1 extends OpMode {

    private Follower follower;
    private AutoCommands auto;

    private final PoseFactory p = PoseFactory.degrees();

    public static double START_X = 86.1581;
    public static double START_Y = 132.5993;
    public static double START_ROT = 270.0;

    public static double PATH1_X = 122.1562;
    public static double PATH1_Y = 94.5251;
    public static double PATH1_ROT = 0.0;

    public static double POINT2_X = 127.8972;
    public static double POINT2_Y = 94.4795;
    public static double POINT2_ROT = 0.0;
    public static double POINT3_CONTROL1_X = 92.8654;
    public static double POINT3_CONTROL1_Y = 82.3687;

    public static double POINT3_X = 130.7795;
    public static double POINT3_Y = 45.3146;
    public static double POINT3_ROT = 270;

    public static double SHOOT_TRANSFER_POWER = 0.75;
    public static double PATH1_TRANSFER_POWER = 0.8;

    public static double COLLECT_DRIVE_TIMEOUT_MS = 1500;
    public static double COLLECT_WAIT_MS = 1500;
    public static double COLLECT_DRIVE_TIMEOUT_MS_2 = 800;
    public static double COLLECT_WAIT_MS_2 = 800;

    private Path path1, path2, path3;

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
                        follow(follower, path1), // head to first collection
                        auto.startCollecting(PATH1_TRANSFER_POWER)
                ),
                follow(follower, path2).raceWith(waitMs(COLLECT_DRIVE_TIMEOUT_MS)), // push in
                waitMs(COLLECT_WAIT_MS),
                parallel(
                        follow(follower, path3), // park
                        auto.park()
                )
        );
    }

    private void setPaths() {
        Pose start = p.of(START_X, START_Y, START_ROT);
        Pose path1Pose = p.of(PATH1_X, PATH1_Y, PATH1_ROT);
        Pose point2 = p.of(POINT2_X, POINT2_Y, POINT2_ROT);
        Pose point3Control1 = p.of(POINT3_CONTROL1_X, POINT3_CONTROL1_Y, 0);
        Pose point3 = p.of(POINT3_X, POINT3_Y, POINT3_ROT);

        follower.setPose(start);

        path1 = line(start, path1Pose).linear(start, path1Pose);
        path2 = line(path1Pose, point2).constant(point2);
        path3 = curve(point2, point3Control1, point3).linear(point2, point3);
    }
}