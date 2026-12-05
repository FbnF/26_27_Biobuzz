package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import kotlin.time.Clock;

@Config
@TeleOp(name = "ManualTeleOpTuning")
public class ManualTeleopTuning extends OpMode {

    private Follower follower;

    private DcMotorEx launchMotor;

    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;
    private Servo gateServo;
    private CRServo contServo;
    public double shooterTPS = 1150;
    public static double P = 1350;
    public static double I = 3.5;
    public static double D = 0;
    public static double F = 3;

    public static long sndTiming;
    public static long trdTiming;
    public static long fourthTiming;

    public static double sndTransferPower = 0.8;
    public static double trdTransferPower = -0.5;
    public static double fourthTransferPower = 0.8;

    public static double sndLaunchVelocity = 1200;
    public static double trdLaunchVelocity = 1250;
    public static double fourthLaunchVelocity = 1300;

    private double intakePower;
    private double transferPower;
    private double contServoPower;

    private double elapsedTime;
    private double timeConst;

    private boolean isShooting;
   private PIDFCoefficients pidf = new PIDFCoefficients(P, I, D, F);


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        launchMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        contServo = hardwareMap.get(CRServo.class, "contServo");
        gateServo.setPosition(0.35);



    }

    @Override
    public void loop() {
      /*  follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );*/

        pidf = new PIDFCoefficients(P, I, D, F);
        if(isShooting){
            if(System.nanoTime() >= elapsedTime+fourthTiming){
                transferPower = sndTransferPower;
                launchMotor.setVelocity(sndLaunchVelocity);
            } else if(System.nanoTime() >= elapsedTime+trdTiming){
                transferPower = -trdTransferPower;
                launchMotor.setVelocity(trdLaunchVelocity);
            } else if(System.nanoTime() >= elapsedTime+sndTiming){
                transferPower = fourthTransferPower;
                launchMotor.setVelocity(fourthLaunchVelocity);
            } else{
                isShooting = false;
            }
        }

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
        }
        if(gamepad2.yWasPressed()){
            gateServo.setPosition(0.35);
            contServoPower = 0.0;
           isShooting = true;
            elapsedTime = System.nanoTime();
        }

        if(gamepad2.dpadUpWasPressed()){
            shooterTPS += 10;
        }
        if(gamepad2.dpadDownWasPressed()){
            shooterTPS -= 10;

        }

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Target Shooter TPS", shooterTPS);
        packet.put("Actual Shooter TPS", launchMotor.getVelocity());
        packet.put("Shooter Error", shooterTPS-launchMotor.getVelocity());
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        contServo.setPower(contServoPower);
        intakeMotor.setPower(intakePower);
        transferMotor.setPower(transferPower);
        launchMotor.setVelocity(shooterTPS);
       // follower.update();
    }
}