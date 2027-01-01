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
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Config.NEWShooterConfig;
import org.firstinspires.ftc.teamcode.Config.Storage;
import org.firstinspires.ftc.teamcode.Config.TurretConfig;
import org.firstinspires.ftc.teamcode.Services.ShooterService;
import org.firstinspires.ftc.teamcode.Services.TurretService;
import org.firstinspires.ftc.teamcode.Services.extPIDF;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.Config.NEWShooterConfig.endTiming;
import static org.firstinspires.ftc.teamcode.Config.NEWShooterConfig.openGate;
import static org.firstinspires.ftc.teamcode.Config.NEWShooterConfig.CloseGate;
import static org.firstinspires.ftc.teamcode.Teleop.TeleOpBlueTesting.flowerServo1ActivePos;
import static org.firstinspires.ftc.teamcode.Teleop.TeleOpBlueTesting.fourthTiming;

@Config
@Autonomous(name = "Tip2P1 Commands", group = "Autonomous")
public class Tip2P1 extends OpMode {

    private Follower follower;
    private Telemetry dashTelemetry;

    private DcMotorEx launchMotor;
    private DcMotorEx launchMotor1;

    private DcMotorEx intakeMotor;
    private DcMotorEx transferMotor;
    private Servo gateServo;
    private CRServo contServo;
    private Servo flowerServo1;
    private CRServo sideServo1;
    private CRServo sideServo2;

    private final extPIDF pidfext = new extPIDF();
    private final PoseFactory p = PoseFactory.degrees();
    private final TurretService turretService = new TurretService();
    private final ShooterService shooterService = new ShooterService();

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

    public static double POINT3_X = 82;
    public static double POINT3_Y = 15.6;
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

    public static double SHOOTER_OFFSET = -10;
    public static double SHOOTER_VEL_2 = 920;

    public static double KP = 300;
    public static double KI = 0.01;
    public static double KD = 0.2;
    public static double KF = 17.4;

    public static double GATE_CLOSED_POS = 0.1;
    public static double GATE_OPEN_POS = 0.5;
    public static double FLOWER_ACTIVE_POS = 0.97;
    public static double FLOWER_PASSIVE_POS = 0.5;

    public static double SHOOT_TRANSFER_POWER = 0.75;
    public static double PATH1_TRANSFER_POWER = 0.8;
    public static double INTAKE_POWER = 0.9;
    public static double CONT_SERVO_POWER = 0.75;

    public static double COLLECT_DRIVE_TIMEOUT_MS_2 = 800;
    public static double COLLECT_WAIT_MS_2 = 800;
    public static double COLLECT_DRIVE_TIMEOUT_MS = 1500;
    public static double COLLECT_WAIT_MS = 1500;

    public static double PRELOAD_SHOOT_SEC = 2.0;
    public static double SHOOT_SEC = 1.0;

    public static double TPS_TOL = 100;
    public static double SPIN_UP_TIMEOUT_MS = 2000;

    private Path path1, path2, path3, path4, path5;

    // The main loop holds the flywheel at this speed. Commands only change the number.
    private double flywheelTarget = 0.0;

    // ---------------- OpMode stages ----------------

    // Runs once when INIT is pressed.
    @Override
    public void init() {
        dashTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        setPaths();
        runINIT();


        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }

    // Repeats between INIT and START, so the turret keeps getting new power values.
    @Override
    public void init_loop() {
        follower.update();
        runTurret();

        dashTelemetry.addLine("Tip2P1 Auto Ready");
        dashTelemetry.update();
    }

    // Runs once when START is pressed.
    @Override
    public void start() {
        pidfext.reset();
        schedule(autoRoutine());
    }
    public double distance(double X, double Y){
        return Math.sqrt(Math.pow((NEWShooterConfig.blueTargetX-X), 2)+ Math.pow((NEWShooterConfig.blueTargetY-Y), 2));
        // return Math.hypot(targetX-X, targetY-Y);
    }
    double targetTPS;
    boolean isOver = false;
    @Override
    public void loop() {
        follower.update();
        Storage.autoPose = follower.pose();
         targetTPS = ShooterService.getInstance().calculateInterprolateValue(
                distance(follower.pose().x(),follower.pose().y()),
                NEWShooterConfig.DIST_IN_GROUP,
                NEWShooterConfig.TPS_AT_DIST_GROUP,
                2800) - 45;
         if (!isOver){
             runTurret();
         }else runTurretManual(0.0);
        updateFlywheel(dashTelemetry, targetTPS);
        Scheduler.execute();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        launchMotor.setPower(0.0);
        launchMotor1.setPower(0.0);
        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);
        contServo.setPower(0.0);
        flowerServo1.setPosition(FLOWER_PASSIVE_POS);
        runTurretManual(0);
    }

    // ---------------- Routine ----------------

    private Command autoRoutine() {
        return sequential(
                setFlywheel(targetTPS),
                waitMs(500),
                combinedShootLogic(targetTPS, PRELOAD_SHOOT_SEC), // shoot preloaded

                parallel(
                        follow(follower, path1), // head to first collection
                        startCollecting(PATH1_TRANSFER_POWER)
                ),
                follow(follower, path2).raceWith(waitMs(COLLECT_DRIVE_TIMEOUT_MS)), // push in
                waitMs(COLLECT_WAIT_MS),


                parallel(
                        follow(follower, path3), // head to shoot collected
                        setFlywheel(880),
                        instant(() ->intakeMotor.setPower(1.0)),
                        instant(() -> transferMotor.setPower(1.0)),
                        instant(() ->contServo.setPower(0.5))
                ),
                sequential(
                        waitUntil(() -> Math.abs(launchMotor.getVelocity() - targetTPS +10) < TPS_TOL)
                                .raceWith(waitMs(500)),
                        fireManual(1.0,-10)
                ),
                // shoot collected

                parallel(
                        follow(follower, path4).raceWith(waitMs(COLLECT_DRIVE_TIMEOUT_MS_2)), // second collection
                        startCollecting(SHOOT_TRANSFER_POWER)
                ),
                instant(() -> flowerServo1.setPosition(0.92)),
                waitMs(50),
                instant(() -> flowerServo1.setPosition(FLOWER_ACTIVE_POS)),
                waitMs(COLLECT_WAIT_MS_2),
                instant(() ->intakeMotor.setPower(1.0)),
                instant(() ->transferMotor.setPower(1.0)),
                instant(() ->contServo.setPower(0.5)),
                combinedShootLogicManual(targetTPS, 1.5,SHOOTER_OFFSET), // shoot collected

                parallel(
                        follow(follower, path5), // park
                        setFlywheel(0.0),
                        instant(()-> isOver = true)
                )



        );
    }

    // ---------------- Shooter ----------------

    // Wait for the flywheel (or give up after the timeout), then run the new robot's shooter logic.
    private Command combinedShootLogic(double targetVel, double durationSec) {
        return sequential(
                waitUntil(() -> Math.abs(launchMotor.getVelocity() - targetVel) < TPS_TOL)
                        .raceWith(waitMs(SPIN_UP_TIMEOUT_MS)),
                fire(durationSec)
        );

    }
    private Command combinedShootLogicManual(double targetVel, double durationSec, double offset) {
        return sequential(
                waitUntil(() -> Math.abs(launchMotor.getVelocity() - targetVel - offset) < TPS_TOL)
                        .raceWith(waitMs(SPIN_UP_TIMEOUT_MS)),
                fireManual(durationSec,offset)
        );

    }


    // Calls the shooter logic every loop until the shot time is up.
    // commandTimer is private to this command, so the shooter logic cannot reset it.
    private Command fire(double durationSec) {
        setFlywheel(targetTPS);
        ElapsedTime commandTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    commandTimer.reset();
                })
                .setExecute(() -> runShooterLogic())
                .setDone(() -> commandTimer.seconds() >= durationSec)
                .setEnd(endCondition -> {
                    transferMotor.setPower(0.0);
                    intakeMotor.setPower(0.0);
                    contServo.setPower(0.0);
                    gateServo.setPosition(GATE_CLOSED_POS);
                });
    }
    private Command fireManual(double durationSec, double offset) {
        setFlywheel(targetTPS - offset);
        ElapsedTime commandTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    commandTimer.reset();
                })
                .setExecute(() -> runShooterLogic())
                .setDone(() -> commandTimer.seconds() >= durationSec)
                .setEnd(endCondition -> {
                    transferMotor.setPower(0.0);
                    intakeMotor.setPower(0.0);
                    contServo.setPower(0.0);
                    gateServo.setPosition(GATE_CLOSED_POS);
                });
    }
    private void runShooterLogic(){
        ElapsedTime shootTimer = new ElapsedTime();
        shootTimer.reset();
        gateServo.setPosition(openGate);
            intakeMotor.setPower(
                    ShooterService.getInstance().calculateInterprolateValue(
                            distance(follower.pose().x(),follower.pose().y()),
                            NEWShooterConfig.DIST_IN_GROUP,
                            NEWShooterConfig.IntakePower,
                            1.0)
            );
            contServo.setPower(ShooterService.getInstance().calculateInterprolateValue(
                    distance(follower.pose().x(),follower.pose().y()),
                    NEWShooterConfig.DIST_IN_GROUP,
                    NEWShooterConfig.CNTServo,
                    1.0));
            if(shootTimer.milliseconds() >= endTiming) {
                transferMotor.setPower(0.8);
                contServo.setPower(0.0);
                gateServo.setPosition(CloseGate);
            } else if(shootTimer.milliseconds() >= fourthTiming){
                transferMotor.setPower( ShooterService.getInstance().calculateInterprolateValue(
                        distance(follower.pose().x(),follower.pose().y()),
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.FourthTransferPower,
                        1.0));
            } else{
                transferMotor.setPower( ShooterService.getInstance().calculateInterprolateValue(
                        distance(follower.pose().x(),follower.pose().y()),
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.TransferPower,
                        1.0));
            }


    }

    // ---------------- Mechanism commands ----------------

    private Command setFlywheel(double targetTPS) {
        return instant(() -> flywheelTarget = targetTPS);
    }

    private Command startCollecting(double transferPower) {
        return instant(() -> {
            flowerServo1.setPosition(FLOWER_ACTIVE_POS);
            intakeMotor.setPower(INTAKE_POWER);
            sideServo1.setPower(INTAKE_POWER);
            sideServo2.setPower(INTAKE_POWER);
            transferMotor.setPower(transferPower);
        });
    }

    private Command stopCollecting() {
        return instant(() -> {
            flowerServo1.setPosition(FLOWER_PASSIVE_POS);
            intakeMotor.setPower(0.0);
            sideServo1.setPower(0.0);
            sideServo2.setPower(0.0);
            transferMotor.setPower(0.0);
        });
    }

    // ---------------- Helpers ----------------

    private void runTurret() {
        double desired = turretService.getRotationAngle(follower.pose().x(), follower.pose().y(), follower.pose().heading());
        turretService.setTargetAngle(desired);
        turretService.updateTurret(follower.pose().y(), true, true);
    }
    private void runTurretManual(double targetAngle) {

        turretService.setTargetAngle(targetAngle);
        turretService.updateTurret(follower.pose().y(), true, true);
    }

    private void updateFlywheel(Telemetry dashTelemetry, double targetTPS) {
        double measuredTPS = launchMotor.getVelocity();
        double appliedPower = (targetTPS > 0) ? pidfext.loopPIDF(launchMotor, targetTPS, measuredTPS, KP, KI, KD, KF) : 0.0;
        launchMotor.setPower(appliedPower);
        launchMotor1.setPower(appliedPower);

        dashTelemetry.addLine("Tip2P1 Auto Running");
        dashTelemetry.addData("Target TPS", "%.0f", targetTPS);
        dashTelemetry.addData("Actual TPS", "%.0f", measuredTPS);
        dashTelemetry.addData("Applied Power", "%.3f", appliedPower);
        dashTelemetry.addData("Robot X", "%.2f", follower.pose().x());
        dashTelemetry.addData("Robot Y", "%.2f", follower.pose().y());
        dashTelemetry.addData("Heading", "%.1f deg", Math.toDegrees(follower.pose().heading()));
        dashTelemetry.update();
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

    //should be moved into another config once we have a proper hardwareMap
    private void runINIT() {
        launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        launchMotor1 = hardwareMap.get(DcMotorEx.class, "launchMotor1");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        contServo = hardwareMap.get(CRServo.class, "contServo");
        flowerServo1 = hardwareMap.get(Servo.class, "flowerServo1");
        turretService.initTurret(
                hardwareMap.get(CRServo.class, "turretServo1"),
                hardwareMap.get(CRServo.class, "turretServo2"),
                hardwareMap.get(AnalogInput.class, "turretEncoder"),
                // Name of the motor port holding the A/B wires
                hardwareMap.get(DcMotorEx.class, "leftFront"),
                false
        );

        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        launchMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        launchMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        launchMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        sideServo1 = hardwareMap.get(CRServo.class, "sideServo1");
        sideServo2 = hardwareMap.get(CRServo.class, "sideServo2");
        sideServo2.setDirection(CRServo.Direction.REVERSE);

        contServo.setDirection(CRServo.Direction.FORWARD);
        contServo.setPower(0.0);

        gateServo.setPosition(GATE_CLOSED_POS);

        flowerServo1.setPosition(FLOWER_PASSIVE_POS);
    }
}