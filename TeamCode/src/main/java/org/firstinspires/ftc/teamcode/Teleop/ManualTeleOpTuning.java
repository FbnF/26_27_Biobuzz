package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@TeleOp(name = "ManualTeleOpTuning")
public class ManualTeleOpTuning extends OpMode {

    private Follower follower;

    private DcMotorEx launchMotor;

    public static double shooterTPS = 1100;
    public static double P;
    public static double I;
    public static double D;
    public static double F;
    private PIDFCoefficients pidf = new PIDFCoefficients(P, I, D, F);

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        launchMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void loop() {
        follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        launchMotor.setVelocityPIDFCoefficients(pidf.p, pidf.i, pidf.d, pidf.f);
        launchMotor.setVelocity(shooterTPS);
        follower.update();
    }
}