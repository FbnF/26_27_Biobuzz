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
@TeleOp(name = "ManualTeleOpTuning")
public class ManualTeleopTuning extends OpMode {

    private Follower follower;

    private DcMotorEx launchMotor;
    private DcMotorEx launchMotor1;

    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;
    private Servo gateServo;
    private CRServo contServo;
    public static double shooterTPS = 1130;
    public static double P = 1350;
    public static double I = 3.5;
    public static double D = 0;
    public static double F = 3;

    public static long sndTiming = 150;
    public static long trdTiming = 500;
    public static long fourthTiming = 685;
    public static double sndTransferPower = 1;
    public static double trdTransferPower = 0.8;
    public static double fourthTransferPower = 0.9;

    public static double sndLaunchVelocity = 70;
    public static double trdLaunchVelocity = 420;
    public static double fourthLaunchVelocity = 670;

    private double intakePower;
    private double transferPower;
    private double contServoPower;

    private double elapsedTime;
    private double timeConst;

    private boolean isShooting;
    private double activeTPS;

    private final ElapsedTime shootTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private final LoggingService logger = new LoggingService();

    private double loopTime;


    private PIDFCoefficients pidf = new PIDFCoefficients(P, I, D, F);
    List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);



    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        launchMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
        launchMotor1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        contServo = hardwareMap.get(CRServo.class, "contServo");
        gateServo.setPosition(0.16);
        activeTPS = shooterTPS;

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


        logger.record();

        if(gamepad2.rightTriggerWasPressed()){
            intakePower = 0.9;
            transferPower = 0.8;
        }
        if(gamepad2.leftTriggerWasPressed()){
            intakePower = 0.0;
            transferPower = 0.8;
        }
        if(gamepad2.leftBumperWasPressed()){
            intakePower = -0.9;
            transferPower = -0.8;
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

        if(gamepad2.dpadUpWasPressed()){
            shooterTPS += 10;
        }
        if(gamepad2.dpadDownWasPressed()){
            shooterTPS -= 10;

        }

        TelemetryPacket packet = new TelemetryPacket();
        double launchMotorV = launchMotor.getVelocity();
        double launchMotorV1 = launchMotor1.getVelocity();
        packet.put("Target Shooter TPS", activeTPS);
        packet.put("Actual Shooter TPS", launchMotorV);
        packet.put("Actual Shooter TPS1", launchMotorV1);
        packet.put("Shooter Error", shooterTPS-launchMotorV);
        packet.put("Shooter Error1", shooterTPS-launchMotorV1);
        packet.put("Loop Time", loopTimer);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        contServo.setPower(contServoPower);
        intakeMotor.setPower(intakePower);
        transferMotor.setPower(transferPower);


        if(isShooting){
            if(shootTimer.milliseconds() >= elapsedTime+fourthTiming){
                transferPower = sndTransferPower;
                //  launchMotor.setVelocity(sndLaunchVelocity);
                activeTPS = shooterTPS+sndLaunchVelocity;
            } else if(shootTimer.milliseconds() >= elapsedTime+trdTiming){
                transferPower = trdTransferPower;
                // launchMotor.setVelocity(trdLaunchVelocity);
                activeTPS =  shooterTPS+trdLaunchVelocity;
            } else if(shootTimer.milliseconds() >= elapsedTime+sndTiming){
                transferPower = fourthTransferPower;
                //   launchMotor.setVelocity(fourthLaunchVelocity);
                activeTPS = shooterTPS+fourthLaunchVelocity;
            } else{
                isShooting = false;
                activeTPS = shooterTPS;
            }
        }

        launchMotor.setVelocity(activeTPS);
        launchMotor1.setVelocity(activeTPS);



        //loopTime = loopTimer.milliseconds();
       // follower.update();
    }
}