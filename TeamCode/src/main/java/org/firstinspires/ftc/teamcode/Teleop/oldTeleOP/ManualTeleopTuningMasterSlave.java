package org.firstinspires.ftc.teamcode.Teleop.oldTeleOP;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.Services.LoggingService;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;


@Config
@TeleOp(name = "ManualTeleOpTuningMS")
public class ManualTeleopTuningMasterSlave extends OpMode {

    private Follower follower;

    private DcMotorEx launchMotor;
    private DcMotorEx launchMotor1;

    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;

    //These are axom servos.
   // private CRServo turretServo1;
  //  private CRServo turretServo2;

    private Servo gateServo;
    private CRServo contServo;
    public double shooterTPS = 1100;
    public static double kP = 25;
    public static double kI = 0.01;
    public static double kD = 0.2;
    public static double kF = 11.7;

    private double prevP = kP;
    private double prevI = kI;
    private double prevD = kD;
    private double prevF = kF;



    public static long sndTiming = 150;
    public static long trdTiming = 400;
    public static long fourthTiming = 685;
    public static double sndTransferPower = 1;
    public static double trdTransferPower = 0.8;
    public static double fourthTransferPower = 0.9;

    public static double sndLaunchVelocity = 350;
    public static double trdLaunchVelocity = 1200;
    public static double fourthLaunchVelocity = 1750;
    //These are at 64 inches.

    // At 76 inches the shooterTPS would be 1200;
    public static double MAX_TPS = 2800;
    /** After this many ms from Y, the boost sequence ends and the target goes back to shooterTPS. */
    public static long sequenceEndMs = 900;

    private double intakePower;
    private double transferPower;
    private double contServoPower;

    private double elapsedTime;
    private double timeConst;

    private boolean isShooting;
    private double activeTPS;
    private double activePower = 0.5;

    private final ElapsedTime shootTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private final LoggingService logger = new LoggingService();

    private double loopTime;


    private PIDFCoefficients pidf = new PIDFCoefficients(kP, kI, kD, kF);
    //private PIDFCoefficients pidf1 = new PIDFCoefficients(P1, I1, D1, F1);




    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        //Port 3 control hub, with the encoder
        launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");

        launchMotor1 = hardwareMap.get(DcMotorEx.class, "launchMotor1");
        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        launchMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        launchMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
       // launchMotor1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf1);
        launchMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        contServo = hardwareMap.get(CRServo.class, "contServo");
     //   turretServo1 = hardwareMap.get(CRServo.class, "turretServo1");
      //  turretServo2 = hardwareMap.get(CRServo.class, "turretServo2");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    //    contServo.setDirection(DcMotorSimple.Direction.REVERSE); // positive power pushes the ball toward the shooter
        gateServo.setPosition(0.16);
        activeTPS = shooterTPS;

        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }


        logger.init(this, follower::pose, () -> launchMotor.getVelocity());

    }
    

    @Override
    public void loop() {
        follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

   //     loopTimer.reset();



        if(gamepad2.dpadUpWasPressed()){
            shooterTPS += 25;
        }

        if(gamepad2.dpadDownWasPressed()){
            shooterTPS -= 25;
        }


        logger.record();

        if(gamepad2.rightTriggerWasPressed()){
            intakePower = 1;
            transferPower = 0.8;
        }
        if(gamepad2.leftTriggerWasPressed()){
            intakePower = 0.0;
            transferPower = 0.8;
        }
        if(gamepad2.leftBumperWasPressed()){
            intakePower = -0.9;
            transferPower = -1;
        }
        if(gamepad2.xWasPressed()){
            gateServo.setPosition(0.0);
            contServoPower = 0.0;
            isShooting = false;
        }
        if(gamepad2.yWasPressed()){
            shootTimer.reset();
            gateServo.setPosition(0.35);
            contServoPower = 1.0;
            isShooting = true;
        }

        if(gamepad2.dpadDownWasPressed()){
            shooterTPS -= 10;
        }
        if(gamepad2.dpadUpWasPressed()){
            shooterTPS += 10;
        }

        if(gamepad2.dpadLeftWasPressed()){
            activePower -= 0.05;
        }
        if(gamepad2.dpadRightWasPressed()){
            activePower += 0.05;
        }
      //  turretServo1.setPower(gamepad2.left_stick_x);
      //  turretServo2.setPower(gamepad2.left_stick_x);


        TelemetryPacket packet = new TelemetryPacket();
        double launchMotorV1 = launchMotor.getVelocity();
        packet.put("Target Shooter TPS", activeTPS);
        packet.put("Actual Shooter TPS1", launchMotorV1);
        packet.put("Shooter Error1", activeTPS-launchMotorV1);
        packet.put("Loop Time", loopTimer);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        telemetry.addData("TPS", activeTPS);
        telemetry.addData("Power", (activeTPS * kF) / 32767.0);
        telemetry.addData("P", kP);
        telemetry.addData("I", kI);
        telemetry.addData("D", kD);
        telemetry.addData("F", kF);
        contServo.setPower(contServoPower);
        intakeMotor.setPower(intakePower);
        transferMotor.setPower(transferPower);

/*
        if(currP != P || currI != I || currD != D || currF != F){
            pidf = new PIDFCoefficients(P, I, D, F);
            launchMotor1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
        }

        logger.record();

        if(gamepad2.rightTriggerWasPressed()){
            intakePower = 1;
            transferPower = 1;
        }
        if(gamepad2.leftTriggerWasPressed()){
            intakePower = 0.0;
            transferPower = 1;
        }
        if(gamepad2.leftBumperWasPressed()){
            intakePower = -0.9;
            transferPower = -1;
        }
        if(gamepad2.xWasPressed()){
            gateServo.setPosition(0.16);
            contServoPower = 0.0;
            isShooting = false;
        }
        if(gamepad2.yWasPressed()){
            shootTimer.reset();
            gateServo.setPosition(0.35);
            contServoPower = 1.0;
           isShooting = true;
        }

        if(gamepad2.dpadDownWasPressed()){
            shooterTPS -= 10;
        }
        if(gamepad2.dpadUpWasPressed()){
            shooterTPS += 10;
        }

        if(gamepad2.dpadLeftWasPressed()){
            activePower -= 0.05;
        }
        if(gamepad2.dpadRightWasPressed()){
            activePower += 0.05;
        }


        TelemetryPacket packet = new TelemetryPacket();
        double launchMotorV = launchMotor.getVelocity();
        double launchMotorV1 = launchMotor1.getVelocity();
        packet.put("Target Shooter TPS", shooterTPS);
        packet.put("Actual Shooter TPS1", launchMotorV1);
        packet.put("Shooter Error1", activeTPS-launchMotorV1);
        packet.put("Loop Time", loopTimer);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        telemetry.addData("TPS", shooterTPS);
        telemetry.addData("Power", activePower);
        contServo.setPower(contServoPower);
        intakeMotor.setPower(intakePower);
        transferMotor.setPower(transferPower);


        // Per-ball stages after Y, checked latest-first. Before sndTiming (ball 1) the sequence
        // keeps running at shooterTPS. (It used to end on the first loop, and the stages were in
        // reverse order: ball 2 got the 4th-ball values.)
        if(isShooting){
            if(shootTimer.milliseconds() >= elapsedTime+fourthTiming){
                transferPower = sndTransferPower;
                activeTPS = shooterTPS+sndLaunchVelocity;
            } else if(shootTimer.milliseconds() >= elapsedTime+trdTiming){
                transferPower = trdTransferPower;
                activeTPS =  shooterTPS+trdLaunchVelocity;
            } else if(shootTimer.milliseconds() >= elapsedTime+sndTiming){
                transferPower = fourthTransferPower;
                activeTPS = shooterTPS+fourthLaunchVelocity;
            } else if(t >= trdTiming){
                transferPower = trdTransferPower;
                activeTPS =  shooterTPS+trdLaunchVelocity;
            } else if(t >= sndTiming){
                transferPower = sndTransferPower;
                activeTPS = shooterTPS+sndLaunchVelocity;
            } else{
                activeTPS = shooterTPS;
            }
        } else{
            activeTPS = shooterTPS;
        }

/*
        double V_target = (shooterTPS*60)/500;
        double power = V_target / 12;*/


        if(isShooting){
            if(shootTimer.milliseconds() >= elapsedTime+fourthTiming){
                transferPower = sndTransferPower;
                activeTPS = shooterTPS+sndLaunchVelocity;
            } else if(shootTimer.milliseconds() >= elapsedTime+trdTiming){
                transferPower = trdTransferPower;
                activeTPS =  shooterTPS+trdLaunchVelocity;
            } else if(shootTimer.milliseconds() >= elapsedTime+sndTiming){
                transferPower = fourthTransferPower;
                activeTPS = shooterTPS+fourthLaunchVelocity;
            } else if(shootTimer.milliseconds() >= trdTiming){
                transferPower = trdTransferPower;
                activeTPS =  shooterTPS+trdLaunchVelocity;
            } else if(shootTimer.milliseconds() >= sndTiming){
                transferPower = sndTransferPower;
                activeTPS = shooterTPS+sndLaunchVelocity;
            } else{
                activeTPS = shooterTPS;
            }
        } else{
            activeTPS = shooterTPS;
        }

        if(prevP != kP || prevI != kI || prevD != kD || prevF != kF){
            pidf = new PIDFCoefficients(kP, kI, kD, kF);
            prevP = kP; prevI = kI; prevD = kD; prevF = kF;
            launchMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
        }



        launchMotor1.setPower((activeTPS * kF) / 32767.0);
        launchMotor.setVelocity(activeTPS);





        follower.update();
    }

    @Override
    public void stop() {
        logger.stop();
    }
}