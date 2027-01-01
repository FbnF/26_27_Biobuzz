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
@Autonomous(name = "Tip2P1", group = "Autonomous")
public class Tip2P1 extends OpMode {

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

    public static double POINT3_CONTROL1_X = 102.458;
    public static double POINT3_CONTROL1_Y = 12.6362;

    public static double POINT3_X = 85;
    public static double POINT3_Y = 14.5;
    public static double POINT3_ROT = 0;

    public static double POINT4_CONTROL1_X = 94.5481;
    public static double POINT4_CONTROL1_Y = 26.4247;

    public static double POINT4_X = 94.8642;
    public static double POINT4_Y = 14;
    public static double POINT4_ROT = 270.0;

    public static double POINT5_CONTROL1_X = 114.5279;
    public static double POINT5_CONTROL1_Y = 75.3964;

    public static double POINT5_X = 128.8263;
    public static double POINT5_Y = 45.9167;
    public static double POINT5_ROT = 0.0;

    public static double SHOOT_TRANSFER_POWER = 0.75;
    public static double PATH1_TRANSFER_POWER = 0.8;

    public static double COLLECT_DRIVE_TIMEOUT_MS = 1500;
    public static double COLLECT_WAIT_MS = 1500;
    public static double COLLECT_DRIVE_TIMEOUT_MS_2 = 800;
    public static double COLLECT_WAIT_MS_2 = 800;

    public static double FIRST_DELAY = 3000;
    public static double FIRST_SHOOT_TIME = 2.5;
    public static double SECOND_DELAY = 2000;
    public static double SECOND_SHOOT_TIME = 1.5;
    public static double THIRD_DELAY = 2000;
    public static double THIRD_SHOOT_TIME = 1.5;

    private Path path1, path2, path3, path4, path5;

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
                //auto.feed(0.75, 0.6, 0.0),
                auto.shootAfter(FIRST_DELAY, FIRST_SHOOT_TIME), // shoot preloaded

                parallel(
                        follow(follower, path1), // head to first collection
                        auto.startCollecting(PATH1_TRANSFER_POWER)
                ),
                follow(follower, path2).raceWith(waitMs(COLLECT_DRIVE_TIMEOUT_MS)), // push in
                waitMs(COLLECT_WAIT_MS),

                parallel(
                        follow(follower, path3), // head to shoot collected
                        auto.feed(1.0, 1.0, 0.5)
                ),
                auto.shootWhenReady(SECOND_DELAY, SECOND_SHOOT_TIME),

                parallel(
                        follow(follower, path4).raceWith(waitMs(COLLECT_DRIVE_TIMEOUT_MS_2)), // second collection
                        auto.startCollecting(SHOOT_TRANSFER_POWER)
                ),
                auto.flickFlower(),
                waitMs(COLLECT_WAIT_MS_2),
                auto.feed(1.0, 1.0, 0.5),
                auto.shootAfter(THIRD_DELAY, THIRD_SHOOT_TIME), // shoot collected

                parallel(
                        follow(follower, path5), // park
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
        Pose point4Control1 = p.of(POINT4_CONTROL1_X, POINT4_CONTROL1_Y, 0);
        Pose point4 = p.of(POINT4_X, POINT4_Y, POINT4_ROT);
        Pose point5Control1 = p.of(POINT5_CONTROL1_X, POINT5_CONTROL1_Y, 0);
        Pose point5 = p.of(POINT5_X, POINT5_Y, POINT5_ROT);

        follower.setPose(start);

        path1 = line(start, path1Pose).linear(start, path1Pose);
        path2 = line(path1Pose, point2).constant(point2);
        path3 = curve(point2, point3Control1, point3).linear(point2, point3);
        path4 = curve(point3, point4Control1, point4).constant(point4);
        path5 = curve(point4, point5Control1, point5).linear(point4, point5);
    }
}