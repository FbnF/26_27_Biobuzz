package org.firstinspires.ftc.teamcode.Teleop;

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
    private Servo gateServo;
    private CRServo contServo;
    public double shooterTPS = 600;
    public static double P = 1350;
    public static double I = 3.5;
    public static double D = 0;
    public static double F = 11.4;
    public static double P1 = 1350;
    public static double I1 = 3.5;
    public static double D1 = 0;
    public static double F1 = 11.4;

    private double currP = P;
    private double currI = I;
    private double currD = D;
    private double currF = F;


    private double currP1 = P1;
    private double currI1 = I1;
    private double currD1 = D1;
    private double currF1 = F1;

    public static long sndTiming = 150;
    public static long trdTiming = 500;
    public static long fourthTiming = 685;
    public static double sndTransferPower = 1;
    public static double trdTransferPower = 0.8;
    public static double fourthTransferPower = 0.9;

    public static double sndLaunchVelocity = 70;
    public static double trdLaunchVelocity = 420;
    public static double fourthLaunchVelocity = 670;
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


    private PIDFCoefficients pidf = new PIDFCoefficients(P, I, D, F);
    private PIDFCoefficients pidf1 = new PIDFCoefficients(P1, I1, D1, F1);




    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        launchMotor1 = hardwareMap.get(DcMotorEx.class, "launchMotor1");
        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        launchMotor1.setDirection(DcMotorSimple.Direction.FORWARD);
      //  launchMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
        launchMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    //    launchMotor1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf1);
        launchMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        contServo = hardwareMap.get(CRServo.class, "contServo");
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
      /*  follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );*/

   //     loopTimer.reset();



        // NOTE: the motors run on activePower (dpad left/right) in this OpMode. shooterTPS and
        // the boosts below only change the "Target" line on the Dashboard graph.
        if(gamepad2.dpadUpWasPressed()){
            shooterTPS += 25;
        }

        if(gamepad2.dpadDownWasPressed()){
            shooterTPS -= 25;
        }
/*
        if(currP != P || currI != I || currD != D || currF != F){
            currP = P; currI = I; currD = D; currF = F;
            pidf = new PIDFCoefficients(P, I, D, F); // rebuild, or Dashboard edits never reach the motor
            launchMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
        }*/
  /*      if(currP1 != P1 || currI1 != I1 || currD1 != D1 || currF1 != F1){
            currP1 = P1; currI1 = I1; currD1 = D1; currF1 = F1;
            pidf1 = new PIDFCoefficients(P1, I1, D1, F1); // rebuild, or Dashboard edits never reach the motor
            launchMotor1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf1);
        }*/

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


        if(gamepad2.dpadLeftWasPressed()){
            activePower -= 0.05;
        }
        if(gamepad2.dpadRightWasPressed()){
            activePower += 0.05;
        }
        if (activePower < 0) {
            activePower = 0;
        }
        if (activePower > 1) {
            activePower = 1;
        }


        TelemetryPacket packet = new TelemetryPacket();
        double launchMotorV = launchMotor.getVelocity();
        double launchMotorV1 = launchMotor1.getVelocity();
        packet.put("Target Shooter TPS", activeTPS);
        packet.put("Actual Shooter TPS", launchMotorV);
        packet.put("Actual Shooter TPS1", launchMotorV1);
        packet.put("Shooter Error", activeTPS-launchMotorV);
        packet.put("Shooter Error1", activeTPS-launchMotorV1);
        packet.put("Loop Time", loopTimer.milliseconds());
        loopTimer.reset();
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
            double t = shootTimer.milliseconds() - elapsedTime;
            if(t >= sequenceEndMs){
                isShooting = false;
                activeTPS = shooterTPS;
            } else if(t >= fourthTiming){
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

       launchMotor.setPower(activePower);
        //  launchMotor1.setVelocity(shooterTPS);
        launchMotor1.setPower(activePower);




        //loopTime = loopTimer.milliseconds();
       // follower.update();
    }

    @Override
    public void stop() {
        logger.stop(); // close the log file (it was left open)
    }
}