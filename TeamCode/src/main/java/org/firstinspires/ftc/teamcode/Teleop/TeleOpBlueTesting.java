package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcontroller.external.samples.SensorGoBildaPinpoint;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Config.NEWShooterConfig;
import org.firstinspires.ftc.teamcode.Services.LedService;
import org.firstinspires.ftc.teamcode.Services.LoggingService;
import org.firstinspires.ftc.teamcode.Services.ShooterService;
import org.firstinspires.ftc.teamcode.Services.TurretService;
import org.firstinspires.ftc.teamcode.Services.extPIDF;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;


@Config
@TeleOp(name = "TeleOpTesting Blue")
public class TeleOpBlueTesting extends OpMode {

    private Follower follower;

    private Limelight3A limelight;

    private DcMotorEx launchMotor;
    private DcMotorEx launchMotor1;

    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;

    //These are axon servos.
    private CRServo turretServo1;
    private CRServo turretServo2;

    private Servo gateServo;
    private Servo flowerServo1;

    private Servo puckLight1;
    private Servo puckLight2;
    private Servo puckLight3;
    private CRServo contServo;

    private TouchSensor touchSensor;


    private GoBildaPinpointDriver pinpoint;

    //We can try the auto tune thing first.
    //If that doesn't work we can also tune it manually.
    // public static double kF = 11.7;
    public double shooterTPS = 840;
    public  double kP = 300;
    public static double kI = 0;
    public static double kD = 0;
    public double kF = 17.25;

    public static long sndTiming = 40;
    public static long trdTiming = 180;
    public static long fourthTiming = 250;
    public static long endTiming = 4000;
    public static double defTransferPower;

    public static double sndTransferPower;
    public static double trdTransferPower;
    public static double fourthTransferPower;
    public static double defCNTPower;
    public static double sndCNTPower;
    public static double trdCNTPower;
    public static double fourthCNTPower;

    public static double MAX_TPS = 2800;

    public static double flowerServo1ActivePos = 0.9;
    public static double flowerServo2ActivePos = 0;

    public static double flowerServo1PassPos = 0;
    public static double flowerServo2PassPos = 1;
    private double intakePower;
    private double transferPower;
    private double contServoPower;

    private boolean isShooting;
    private double activeTPS;

    private final double targetX = 58.06;
    private final double targetY = 70.52; // real target pose is (84.17,70.52)

    private final ElapsedTime shootTimer = new ElapsedTime();
    private final ElapsedTime logTimer = new ElapsedTime();
    private final ElapsedTime ballTimer = new ElapsedTime();


    private final LoggingService logger = new LoggingService();
    private final extPIDF pidfext = new extPIDF();

    LedService ledService = LedService.getInstance();

    private final TurretService turretService = new TurretService();

    // Power actually applied to the launch motors (last loop).
    private double appliedPower = 0;

    // Loop timing for telemetry.
    private long lastLoopNanos = 0;
    private double loopMs = 0;
    private double ballNum = 0;

    boolean fourPollen;
    boolean atSpeed;

    @Override
    public void init() {



        //pinpoint.resetPosAndIMU();
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        follower = Constants.create(hardwareMap);

        turretService.initTurret(
                hardwareMap.get(CRServo.class, "turretServo1"),
                hardwareMap.get(CRServo.class, "turretServo2"),
                hardwareMap.get(AnalogInput.class, "turretEncoder"),
                // Name of the motor port holding the A/B wires
                hardwareMap.get(DcMotorEx.class, "leftFront"),
                false
        );
        turretService.setTargetAngle(0.0);
        turretService.updateTurret(follower.pose().y());


        follower.setPose(new Pose(132.8 ,9.3,Math.toRadians(90)));
        //pinpoint.setPosition(new Pose2D(DistanceUnit.INCH,132.8 ,9.3, AngleUnit.DEGREES,90));

        //Port 3 control hub, with the encoder
        //Yellow launch motor
        launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        //pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        //Bare launch motor
        launchMotor1 = hardwareMap.get(DcMotorEx.class, "launchMotor1");
        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        launchMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        // External PIDF sets power directly, so the hub's built-in velocity PID must be off.
        launchMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        //Servo for the gate
        gateServo = hardwareMap.get(Servo.class, "gateServo");

        //lights
        puckLight1 = hardwareMap.get(Servo.class, "puckLight1");
        puckLight2 = hardwareMap.get(Servo.class, "puckLight2");
        puckLight3 = hardwareMap.get(Servo.class, "puckLight3");
        touchSensor = hardwareMap.get(TouchSensor.class, "touchSensor");

        //Continous servo - boot kicker
        contServo = hardwareMap.get(CRServo.class, "contServo");
        flowerServo1 = hardwareMap.get(Servo.class, "flowerServo1");
        flowerServo1.setDirection(Servo.Direction.REVERSE);
        gateServo.setPosition(0.0);
        activeTPS = ShooterService.getInstance().calculateInterprolateValue(
                distance(follower.pose().x(),follower.pose().y()),
                NEWShooterConfig.DIST_IN_GROUP,
                NEWShooterConfig.TPS_AT_DIST_GROUP,
                2800);
        pidfext.reset();

        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Log the same filtered speed the controller uses. The logger's launch motor probe
        // still reads raw getVelocity() once; both come from one bulk read.
        logger.init(this, follower::pose, pidfext::getVelocityTPS);
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        if (lastLoopNanos != 0) loopMs = (now - lastLoopNanos) / 1e6;
        lastLoopNanos = now;
        controls();
        boolean flywheelActive = activeTPS > 0;
        boolean atSpeed = Math.abs(activeTPS - launchMotor.getVelocity()) <= 10;

        ledService.runLEDS(
                puckLight1, puckLight2,puckLight3,
                flywheelActive,atSpeed,isShooting,fourPollen
        );
        follower.manual(
                -gamepad1.left_stick_y*0.9,
                -gamepad1.left_stick_x*0.9,
                -gamepad1.right_stick_x*0.9
        );
        Pose pose = follower.pose();
        double desired = turretService.getRotationAngle(pose.x(), pose.y(), pose.heading());
        turretService.setTargetAngle(desired);
        turretService.updateTurret(follower.pose().y());




        //It is possible that estimateVelocityTPS is causing loop time issues with bulk cashing.
        //double measuredTPS = pidfext.estimateVelocityTPS(launchMotor);
        double measuredTPS = launchMotor.getVelocity();
        logger.record();



        contServo.setPower(contServoPower);
        intakeMotor.setPower(intakePower);
        transferMotor.setPower(transferPower);
        if(isShooting){
            intakePower = 0.8;
            activeTPS = ShooterService.getInstance().calculateInterprolateValue(
                    distance(follower.pose().x(),follower.pose().y()),
                    NEWShooterConfig.DIST_IN_GROUP,
                    NEWShooterConfig.TPS_AT_DIST_GROUP,
                    2800);
            if(shootTimer.milliseconds() >= endTiming) {
                transferPower = ShooterService.getInstance().calculateInterprolateValue(
                        distance(follower.pose().x(),follower.pose().y()),
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.TransferPower,
                        1.0);
                contServoPower = ShooterService.getInstance().calculateInterprolateValue(
                        distance(follower.pose().x(),follower.pose().y()),
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.CNTServo,
                        1.0);
                gateServo.setPosition(0.0);
                isShooting=false;
            } else if(shootTimer.milliseconds() >= fourthTiming){
                transferPower = ShooterService.getInstance().calculateInterprolateValue(
                        distance(follower.pose().x(),follower.pose().y()),
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.FourthTransferPower,
                        1.0);
                contServoPower = ShooterService.getInstance().calculateInterprolateValue(
                        distance(follower.pose().x(),follower.pose().y()),
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.CNTServo,
                        1.0);
            } else if(shootTimer.milliseconds() >= trdTiming){
                transferPower = ShooterService.getInstance().calculateInterprolateValue(
                        distance(follower.pose().x(),follower.pose().y()),
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.TransferPower,
                        1.0);
                contServoPower = ShooterService.getInstance().calculateInterprolateValue(
                        distance(follower.pose().x(),follower.pose().y()),
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.CNTServo,
                        1.0);
            } else if(shootTimer.milliseconds() >= sndTiming){
                transferPower = ShooterService.getInstance().calculateInterprolateValue(
                        distance(follower.pose().x(),follower.pose().y()),
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.TransferPower,
                        1.0);
                contServoPower = ShooterService.getInstance().calculateInterprolateValue(
                        distance(follower.pose().x(),follower.pose().y()),
                        NEWShooterConfig.DIST_IN_GROUP,
                        NEWShooterConfig.CNTServo,
                        1.0);
            }
        }
        appliedPower = pidfext.loopPIDF(launchMotor, activeTPS, measuredTPS, kP, kI, kD, kF);
        launchMotor1.setPower(appliedPower);



        if(logTimer.milliseconds() >= 50){
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Target Shooter TPS", activeTPS);
            packet.put("Actual Shooter TPS1", measuredTPS);
            packet.put("Shooter Error1", activeTPS-measuredTPS);
            packet.put("Loop Time", loopMs);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
            logTimer.reset();
        }
        telemetry.addData("Distance in Inches: ", distance(follower.pose().x(),follower.pose().y()));
        telemetry.addData("Pose: ", follower.pose());
        //telemetry.addData("Distance in Inches: ", distance(pinpoint.getPosX(DistanceUnit.INCH),pinpoint.getPosY(DistanceUnit.INCH)));
        //telemetry.addData("Pose: ", pinpoint.getPosition());
        telemetry.addData("TPS: ", activeTPS);
        telemetry.addData("TransferPower: ", transferPower);
        telemetry.addData("ContPower: ", contServoPower);
        telemetry.addData("Robot X", pose.x());
        telemetry.addData("Robot Y", pose.y());
        telemetry.addData("Robot Heading Deg", Math.toDegrees(pose.heading()));
        telemetry.addData("Turret Target Deg", Math.toDegrees(turretService.getTargetAngle()));
        telemetry.addData("Turret Current Deg", Math.toDegrees(turretService.getCurrentAngle()));
        telemetry.addData("Turret Power", turretService.getPower());
        telemetry.addData("Encoder Raw Rad", turretService.getEncoderRad());
        telemetry.addData("Quad Counts", turretService.getQuadCounts());
        telemetry.addData("Encoder Fault", turretService.hasEncoderFault());
        telemetry.update();

        follower.update();
    }

    public void controls(){
        intakeControls();

        if(gamepad2.xWasPressed()){
            gateServo.setPosition(0.0);
            contServoPower = 0.0;
            transferPower = 1.0;
            isShooting = false;
        }
        if(gamepad2.yWasPressed()){
            shootTimer.reset();
            gateServo.setPosition(0.35);
            isShooting = true;
            ballNum = 0;
        }


        if(gamepad2.aWasPressed()){
            flowerServo1.setPosition(flowerServo1ActivePos);

        }
        if(gamepad2.bWasPressed()){
            flowerServo1.setPosition(flowerServo1PassPos);

        }
    }
    public void intakeControls(){
        if (!fourPollen) {
            if (gamepad2.rightTriggerWasPressed() && !isShooting) {
                intakePower = 1;
                transferPower = 1.0;
            }
        }else {
            intakePower = 0;
        }
        if (gamepad2.rightTriggerWasPressed() && isShooting) {
            intakePower = 1;
        }
        /*if (touchSensor.getValue()<0.2){
            ballTimer.reset();
            ballNum++;
        }
        if (touchSensor.getValue() < 0.9 && ballTimer.milliseconds()>250&& ballNum ==4){
            intakePower=0.0;
            fourPollen=true;
        } else{
            intakePower=1.0;
            fourPollen=false;
        }

         */



        if(gamepad2.leftTriggerWasPressed()){
            intakePower = 0.0;
            transferPower = defTransferPower;
        }
        if(gamepad2.leftBumperWasPressed()){
            intakePower = -0.9;
            transferPower = -1;
        }
    }

    public double distance(double X, double Y){
        return Math.sqrt(Math.pow((targetX-X), 2)+ Math.pow((targetY-Y), 2));
       // return Math.hypot(targetX-X, targetY-Y);
    }
    @Override
    public void stop() {
        logger.stop();
    }

}
