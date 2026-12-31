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

import static com.pedropathing.api.Paths.curve;




@Config
@Autonomous(name = "Tip1P1", group = "Autonomous")
public class Tip1P1 extends LinearOpMode {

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

    public static double START_POSE_X = 56.0;
    public static double START_POSE_Y = 9.7335;
    public static double START_POSE_ROT = 90.0;

    public static double CONTROL1_X = 25.6424;
    public static double CONTROL1_Y = 51.3308;
    public static double CONTROL1_ROT = 0.0;

    public static double PARK_POSE_X = 20.1286;
    public static double PARK_POSE_Y = 105.7749;
    public static double PARK_POSE_ROT = 290.0;

    public static double SHOOTER_TPS = 1145.0;
    public static double KP = 300;
    public static double KI = 0.01;
    public static double KD = 0.2;
    public static double KF = 17.4;

    public static long SND_TIMING = 125;
    public static long TRD_TIMING = 200;
    public static long FOURTH_TIMING = 400;

    public static double DEF_TRANSFER_POWER = 0.6;
    public static double SND_TRANSFER_POWER = 0.7;
    public static double TRD_TRANSFER_POWER = 0.6;
    public static double FOURTH_TRANSFER_POWER = 0.7;

    public static double DEF_CNT_POWER = 0.75;
    public static double SND_CNT_POWER = 0.6;
    public static double TRD_CNT_POWER = 0.5;
    public static double FOURTH_CNT_POWER = 0.6;

    public static double SND_LAUNCH_VELOCITY = 0.0;
    public static double TRD_LAUNCH_VELOCITY = 0.0;
    public static double FOURTH_LAUNCH_VELOCITY = 0.0;

    public static double GATE_CLOSED_POS = 0.16;
    public static double GATE_OPEN_POS = 0.35;
    public static double FLOWER_PASSIVE_POS = 1.0;
    public static double INTAKE_POWER = 0.9;

    private Path driveToPark;

    @Override
    public void runOpMode() {
        Telemetry dashTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);

        Pose startPose = p.of(START_POSE_X, START_POSE_Y, START_POSE_ROT);
        Pose path1Control1 = p.of(CONTROL1_X, CONTROL1_Y, CONTROL1_ROT);
        Pose parkPose = p.of(PARK_POSE_X, PARK_POSE_Y, PARK_POSE_ROT);

        follower.setPose(startPose);
        driveToPark = curve(startPose, path1Control1, parkPose).linear(startPose, parkPose);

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

        dashTelemetry.addLine("Tip1P1 Auto Ready");
        dashTelemetry.update();

        waitForStart();

        if (isStopRequested()) {
            Storage.autoPose = follower.pose();
            return;
        }

        executeShot(SHOOTER_TPS, 4.0, dashTelemetry);

        follower.follow(driveToPark);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, 0.0, false);
        }

        Storage.autoPose = follower.pose();

        try {
            while (opModeIsActive()) {
                follower.update();
                updateFlywheel(dashTelemetry, 0.0, false);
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
        }
    }

    private void executeShot(double baseTPS, double durationSec, Telemetry dashTelemetry) {
        gateServo.setPosition(GATE_OPEN_POS);
        intakeMotor.setPower(INTAKE_POWER);

        ElapsedTime shootTimer = new ElapsedTime();
        shootTimer.reset();

        while (opModeIsActive() && shootTimer.seconds() < durationSec) {
            follower.update();

            long elapsedMs = (long) shootTimer.milliseconds();
            double currentTransferPwr;
            double currentCNTPwr;
            double activeTPS;

            if (elapsedMs >= FOURTH_TIMING) {
                currentTransferPwr = FOURTH_TRANSFER_POWER;
                currentCNTPwr = FOURTH_CNT_POWER;
                activeTPS = baseTPS + FOURTH_LAUNCH_VELOCITY;
            } else if (elapsedMs >= TRD_TIMING) {
                currentTransferPwr = TRD_TRANSFER_POWER;
                currentCNTPwr = TRD_CNT_POWER;
                activeTPS = baseTPS + TRD_LAUNCH_VELOCITY;
            } else if (elapsedMs >= SND_TIMING) {
                currentTransferPwr = SND_TRANSFER_POWER;
                currentCNTPwr = SND_CNT_POWER;
                activeTPS = baseTPS + SND_LAUNCH_VELOCITY;
            } else {
                currentTransferPwr = DEF_TRANSFER_POWER;
                currentCNTPwr = DEF_CNT_POWER;
                activeTPS = baseTPS;
            }

            transferMotor.setPower(currentTransferPwr);
            contServo.setPower(currentCNTPwr);

            updateFlywheel(dashTelemetry, activeTPS, false);
        }

        gateServo.setPosition(GATE_CLOSED_POS);
        contServo.setPower(0.0);
        transferMotor.setPower(0.0);
        intakeMotor.setPower(0.0);
    }

    private void updateFlywheel(Telemetry dashTelemetry, double targetTPS, boolean isSendingToDash) {
        double measuredTPS = launchMotor.getVelocity();
        double appliedPower = (targetTPS > 0) ? pidfext.loopPIDF(launchMotor, targetTPS, measuredTPS, KP, KI, KD, KF) : 0.0;
        launchMotor.setPower(appliedPower);
        launchMotor1.setPower(appliedPower);

        if(isSendingToDash){
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Target TPS", targetTPS);
            packet.put("Actual TPS", measuredTPS);
            packet.put("Flywheel Power", appliedPower);
            packet.put("Robot X", follower.pose().x());
            packet.put("Robot Y", follower.pose().y());
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }

        dashTelemetry.addLine("Tip1P1 Auto Running");
        dashTelemetry.addData("Target TPS", "%.0f", targetTPS);
        dashTelemetry.addData("Actual TPS", "%.0f", measuredTPS);
        dashTelemetry.addData("Applied Power", "%.3f", appliedPower);
        dashTelemetry.addData("Robot X", "%.2f", follower.pose().x());
        dashTelemetry.addData("Robot Y", "%.2f", follower.pose().y());
        dashTelemetry.addData("Heading", "%.1f deg", Math.toDegrees(follower.pose().heading()));
        dashTelemetry.update();
    }
}
