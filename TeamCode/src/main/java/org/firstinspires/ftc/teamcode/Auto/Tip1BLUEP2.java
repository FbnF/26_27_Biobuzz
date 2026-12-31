package org.firstinspires.ftc.teamcode.Auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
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
@Autonomous(name = "Tip1BLUEP2", group = "Autonomous")
public class Tip1BLUEP2 extends LinearOpMode {

    private Follower follower;
    private Limelight3A limelight;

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

    public static double START_POSE_X = 62.2006;
    public static double START_POSE_Y = 133.218;
    public static double START_POSE_ROT = 270.0;

    public static double PATH1_X = 58.9873;
    public static double PATH1_Y = 106.9488;
    public static double PATH1_ROT = 89.0;

    public static double POINT2_X = 44.5065;
    public static double POINT2_Y = 120.0519;
    public static double POINT2_ROT = 73.0;

    public static double POINT3_X = 41.4;
    public static double POINT3_Y = 125.0;
    public static double POINT3_ROT = 73.0;

    public static double POINT4_X = 33.5318;
    public static double POINT4_Y = 125.346;
    public static double POINT4_ROT = 304.0;

    public static double PARK_POSE_X = 16.884;
    public static double PARK_POSE_Y = 119.9909;
    public static double PARK_POSE_ROT = 270.0;

    public static double EM_PATH1_X = 62.9827;
    public static double EM_PATH1_Y = 35.0;
    public static double EM_PATH1_ROT = 270.0;

    public static double EM_PATH2_X = 48.2768;
    public static double EM_PATH2_Y = 35.1998;
    public static double EM_PATH2_ROT = 270.0;

    public static double EM_PATH3_X = 57.0;
    public static double EM_PATH3_Y = 10.0;
    public static double EM_PATH3_ROT = 90.0;

    public static double EM_PATH4_X = 30.9509;
    public static double EM_PATH4_Y = 34.9163;
    public static double EM_PATH4_ROT = 90.0;

    public static double EM_PATH5_X = 32.0063;
    public static double EM_PATH5_Y = 121.5004;
    public static double EM_PATH5_ROT = 90.0;

    public static double EM_PARK_X = 14.6747;
    public static double EM_PARK_Y = 119.1721;
    public static double EM_PARK_ROT = 90.0;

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
    public static double FLOWER_ACTIVE_POS = 0.0;
    public static double FLOWER_PASSIVE_POS = 1.0;

    public static double SHOOT_TRANSFER_POWER = 0.75;
    public static double INTAKE_POWER = 0.9;
    public static double CONT_SERVO_POWER = 0.75;

    private Path path1, path2, path3, path4, path5;
    private Path emPath1, emPath2, emPath3, emPath4, emPath5, emPark;

    @Override
    public void runOpMode() {
        Telemetry dashTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);

        Pose startPose = p.of(START_POSE_X, START_POSE_Y, START_POSE_ROT);
        Pose path1Pose = p.of(PATH1_X, PATH1_Y, PATH1_ROT);
        Pose point2Pose = p.of(POINT2_X, POINT2_Y, POINT2_ROT);
        Pose point3Pose = p.of(POINT3_X, POINT3_Y, POINT3_ROT);
        Pose point4Pose = p.of(POINT4_X, POINT4_Y, POINT4_ROT);
        Pose parkPose = p.of(PARK_POSE_X, PARK_POSE_Y, PARK_POSE_ROT);

        Pose emP1 = p.of(EM_PATH1_X, EM_PATH1_Y, EM_PATH1_ROT);
        Pose emP2 = p.of(EM_PATH2_X, EM_PATH2_Y, EM_PATH2_ROT);
        Pose emP3 = p.of(EM_PATH3_X, EM_PATH3_Y, EM_PATH3_ROT);
        Pose emP4 = p.of(EM_PATH4_X, EM_PATH4_Y, EM_PATH4_ROT);
        Pose emP5 = p.of(EM_PATH5_X, EM_PATH5_Y, EM_PATH5_ROT);
        Pose emP6 = p.of(EM_PARK_X, EM_PARK_Y, EM_PARK_ROT);

        follower.setPose(startPose);

        path1 = line(startPose, path1Pose).linear(startPose, path1Pose);
        path2 = line(path1Pose, point2Pose).linear(path1Pose, point2Pose);
        path3 = line(point2Pose, point3Pose).linear(point2Pose, point3Pose);
        path4 = line(point3Pose, point4Pose).linear(point3Pose, point4Pose);
        path5 = line(point4Pose, parkPose).linear(point4Pose, parkPose);

        emPath1 = line(startPose, emP1).linear(startPose, emP1);
        emPath2 = line(emP1, emP2).linear(emP1, emP2);
        emPath3 = line(emP2, emP3).linear(emP2, emP3);
        emPath4 = line(emP3, emP4).linear(emP3, emP4);
        emPath5 = line(emP4, emP5).linear(emP4, emP5);
        emPark = line(emP5, emP6).linear(emP5, emP6);

        launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        launchMotor1 = hardwareMap.get(DcMotorEx.class, "launchMotor1");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        contServo = hardwareMap.get(CRServo.class, "contServo");
        flowerServo1 = hardwareMap.get(Servo.class, "flowerServo1");
        flowerServo2 = hardwareMap.get(Servo.class, "flowerServo2");

        try {
            limelight = hardwareMap.get(Limelight3A.class, "Limelight");
            limelight.setPollRateHz(100);
            limelight.start();
            limelight.pipelineSwitch(3);
        } catch (Exception ignored) {
            limelight = null;
        }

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

        dashTelemetry.addLine("Tip1BLUEP2 Auto Ready");
        dashTelemetry.update();

        waitForStart();

        if (isStopRequested()) {
            Storage.autoPose = follower.pose();
            return;
        }

        boolean targetTagSeen = false;
        int targetTagId = -1;
        ElapsedTime waitTimer = new ElapsedTime();
        waitTimer.reset();

        while (opModeIsActive() && waitTimer.seconds() < 3.0) {
            follower.update();
            updateFlywheel(dashTelemetry, SHOOTER_TPS, false);

            if (limelight != null) {
                try {
                    LLResult result = limelight.getLatestResult();
                    if (result != null && result.isValid()) {
                        int fid = (int) result.getFiducialResults().get(0).getFiducialId();
                        if (fid >= 38 && fid <= 41) {
                            targetTagSeen = true;
                            targetTagId = fid;
                            break;
                        }
                    }
                } catch (Exception ignored) {}
            }
        }

        try {
            if (targetTagSeen) {
                executeMainAuto(dashTelemetry, targetTagId);
            } else {
                executeEmergencyAuto(dashTelemetry);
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

    private void executeMainAuto(Telemetry dashTelemetry, int tagId) {
        executeShot(SHOOTER_TPS, 4.0, dashTelemetry);

        follower.follow(path1);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, SHOOTER_TPS, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }

        flowerServo1.setPosition(FLOWER_ACTIVE_POS);
        flowerServo2.setPosition(FLOWER_ACTIVE_POS);
        intakeMotor.setPower(INTAKE_POWER);
        transferMotor.setPower(SHOOT_TRANSFER_POWER);

        follower.follow(path2);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, SHOOTER_TPS, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }

        follower.follow(path3);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, SHOOTER_TPS, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }

        flowerServo1.setPosition(FLOWER_PASSIVE_POS);
        flowerServo2.setPosition(FLOWER_PASSIVE_POS);

        follower.follow(path4);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, SHOOTER_TPS, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }

        executeShot(SHOOTER_TPS, 4.0, dashTelemetry);

        follower.follow(path5);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, 0.0, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }
        Storage.autoPose = follower.pose();
    }

    private void executeEmergencyAuto(Telemetry dashTelemetry) {
        follower.follow(emPath1);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, 0.0, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }

        follower.follow(emPath2);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, 0.0, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }

        follower.follow(emPath3);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, SHOOTER_TPS, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }

        executeShot(SHOOTER_TPS, 4.0, dashTelemetry);

        follower.follow(emPath4);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, 0.0, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }

        follower.follow(emPath5);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, 0.0, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }

        follower.follow(emPark);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            updateFlywheel(dashTelemetry, 0.0, false);
            if (isStopRequested()) {
                Storage.autoPose = follower.pose();
                return;
            }
        }
        Storage.autoPose = follower.pose();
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

        dashTelemetry.addLine("Tip1BLUEP2 Auto Running");
        dashTelemetry.addData("Target TPS", "%.0f", targetTPS);
        dashTelemetry.addData("Actual TPS", "%.0f", measuredTPS);
        dashTelemetry.addData("Applied Power", "%.3f", appliedPower);
        dashTelemetry.addData("Robot X", "%.2f", follower.pose().x());
        dashTelemetry.addData("Robot Y", "%.2f", follower.pose().y());
        dashTelemetry.addData("Heading", "%.1f deg", Math.toDegrees(follower.pose().heading()));
        dashTelemetry.update();
    }
}
