package org.firstinspires.ftc.teamcode.Auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Config.Storage;
import org.firstinspires.ftc.teamcode.Services.extPIDF;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.line;

@Config
@Autonomous(name = "Tip1FlowerP1", group = "Autonomous")
public class Tip1FlowerP1 extends LinearOpMode {

    private Follower follower;

    private DcMotorEx launchMotor;
    private DcMotorEx launchMotor1;

    private DcMotorEx intakeMotor;
    private DcMotorEx transferMotor;
    private Servo gateServo;
    private CRServo contServo;
    private Servo flowerServo1;
    private Servo flowerServo2;

    private final extPIDF pidfext = new extPIDF();
    private final PoseFactory p = PoseFactory.degrees();

    public static double START_X = 54.8604;
    public static double START_Y = 8.6331;
    public static double START_ROT = 90.0;

    public static double PATH1_X = 14.0;
    public static double PATH1_Y = 44.5;
    public static double PATH1_ROT = 156.0;

    public static double POINT2_X = 16.0;
    public static double POINT2_Y = 100.0;
    public static double POINT2_ROT = 290.0;

    public static double SHOOTER_TPS = 1145.0;
    public static double KP = 300;
    public static double KI = 0.01;
    public static double KD = 0.2;
    public static double KF = 17.4;

    public static double GATE_CLOSED_POS = 0.16;
    public static double GATE_OPEN_POS = 0.35;
    public static double FLOWER_ACTIVE_POS = 0.0;
    public static double FLOWER_PASSIVE_POS = 1.0;

    public static double SHOOT_TRANSFER_POWER = 0.75;
    public static double INTAKE_POWER = 0.9;
    public static double CONT_SERVO_POWER = 0.75;

    private Path path1, path2;

    @Override
    public void runOpMode() {
        Telemetry dashTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);

        Pose startPose = p.of(START_X, START_Y, START_ROT);
        Pose path1Pose = p.of(PATH1_X, PATH1_Y, PATH1_ROT);
        Pose point2Pose = p.of(POINT2_X, POINT2_Y, POINT2_ROT);

        follower.setPose(startPose);
        path1 = line(startPose, path1Pose).linear(startPose, path1Pose);
        path2 = line(path1Pose, point2Pose).linear(path1Pose, point2Pose);

        launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        launchMotor1 = hardwareMap.get(DcMotorEx.class, "launchMotor1");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        contServo = hardwareMap.get(CRServo.class, "contServo");
        flowerServo1 = hardwareMap.get(Servo.class, "flowerServo1");
        flowerServo2 = hardwareMap.get(Servo.class, "flowerServo2");

        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        launchMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        launchMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        launchMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        contServo.setDirection(CRServo.Direction.REVERSE);
        contServo.setPower(0.0);

        gateServo.setPosition(GATE_CLOSED_POS);

        flowerServo1.setPosition(FLOWER_PASSIVE_POS);
        flowerServo2.setPosition(FLOWER_PASSIVE_POS);

        pidfext.reset();

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        dashTelemetry.addLine("Tip1FlowerP1 Auto Ready");
        dashTelemetry.update();

        waitForStart();

        if (isStopRequested()) {
            Storage.autoPose = follower.pose();
            return;
        }

        gateServo.setPosition(GATE_OPEN_POS);
        contServo.setPower(CONT_SERVO_POWER);
        transferMotor.setPower(SHOOT_TRANSFER_POWER);
        intakeMotor.setPower(INTAKE_POWER);

        ElapsedTime timer = new ElapsedTime();
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 3.5) {
            follower.update();
            updateFlywheel(dashTelemetry, false);
        }

        gateServo.setPosition(GATE_CLOSED_POS);
        contServo.setPower(0.0);

        flowerServo1.setPosition(FLOWER_ACTIVE_POS);
        flowerServo2.setPosition(FLOWER_ACTIVE_POS);
        intakeMotor.setPower(INTAKE_POWER);
        transferMotor.setPower(SHOOT_TRANSFER_POWER);

        follower.follow(path1);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, false);
        }

        timer.reset();
        while (opModeIsActive() && timer.seconds() < 2.0) {
            follower.update();
            updateFlywheel(dashTelemetry, false);
        }

        flowerServo1.setPosition(FLOWER_PASSIVE_POS);
        flowerServo2.setPosition(FLOWER_PASSIVE_POS);
        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);

        follower.follow(path2);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, false);
        }

        Storage.autoPose = follower.pose();

        try {
            while (opModeIsActive()) {
                follower.update();
                updateFlywheel(dashTelemetry, false);
                if (isStopRequested()) {
                    Storage.autoPose = follower.pose();
                    return;
                }
            }
        } finally {
            Storage.autoPose = follower.pose();
            launchMotor.setPower(0.0);
            launchMotor1.setPower(0.0);
            intakeMotor.setPower(0.0);
            transferMotor.setPower(0.0);
            contServo.setPower(0.0);
            gateServo.setPosition(GATE_CLOSED_POS);
            flowerServo1.setPosition(FLOWER_PASSIVE_POS);
            flowerServo2.setPosition(FLOWER_PASSIVE_POS);
        }
    }

    private void updateFlywheel(Telemetry dashTelemetry, boolean isSendingToDash) {
        double measuredTPS = launchMotor.getVelocity();
        double appliedPower = pidfext.loopPIDF(launchMotor, SHOOTER_TPS, measuredTPS, KP, KI, KD, KF);
        launchMotor1.setPower(appliedPower);

        if(isSendingToDash){
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Target TPS", SHOOTER_TPS);
            packet.put("Actual TPS", measuredTPS);
            packet.put("Flywheel Power", appliedPower);
            packet.put("Robot X", follower.pose().x());
            packet.put("Robot Y", follower.pose().y());
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }

        dashTelemetry.addLine("Tip1FlowerP1 Auto Running");
        dashTelemetry.addData("Target TPS", "%.0f", SHOOTER_TPS);
        dashTelemetry.addData("Actual TPS", "%.0f", measuredTPS);
        dashTelemetry.addData("Applied Power", "%.3f", appliedPower);
        dashTelemetry.addData("Robot X", "%.2f", follower.pose().x());
        dashTelemetry.addData("Robot Y", "%.2f", follower.pose().y());
        dashTelemetry.addData("Heading", "%.1f deg", Math.toDegrees(follower.pose().heading()));
        dashTelemetry.update();
    }
}
