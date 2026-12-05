package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@TeleOp(name = "ManualTeleOpTuning")
public class ManualTeleOpTuning extends OpMode {

    private Follower follower;

    private DcMotorEx launchMotor;

    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;
    private Servo gateServo;
    private CRServo contServo;

    public static double shooterTPS = 1100;
    public static double P;
    public static double I;
    public static double D;
    public static double F;
    private PIDFCoefficients pidf = new PIDFCoefficients(P, I, D, F);
    private double intakePower;
    private double transferPower;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        launchMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        contServo = hardwareMap.get(CRServo.class, "contServo");

    }

    @Override
    public void loop() {
        follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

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
            contServo.setPower(1.0);
        }
        if(gamepad2.yWasPressed()){
            gateServo.setPosition(0.35);
            contServo.setPower(1.0);
        }
        intakeMotor.setPower(intakePower);
        transferMotor.setPower(transferPower);
        launchMotor.setVelocityPIDFCoefficients(pidf.p, pidf.i, pidf.d, pidf.f);
        launchMotor.setVelocity(shooterTPS);
        follower.update();
    }
}