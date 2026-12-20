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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.Services.LoggingService;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Services.extPIDF;

import java.util.List;


@Config
@TeleOp(name = "ManualTeleOpTuningMSextPIDF")
public class ManualTeleopTuningMasterSlaveExtPIDF extends OpMode {

    private Follower follower;

    private DcMotorEx launchMotor;
    private DcMotorEx launchMotor1;

    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;

    //These are axom servos.
  //  private CRServo turretServo1;
   // private CRServo turretServo2;

    private Servo gateServo;
    private Servo flowerServo1;
    private Servo flowerServo2;
    private CRServo contServo;
<<<<<<< Updated upstream
    public double shooterTPS = 1050;
  //  public static double kP = 25;
    //We can try the auto tune thing first.
    public static double kP = 46;
    public static double kI = 0.01;
    public static double kD = 0.2;
    public static double kF = 17.4;
    //We can try the auto tune thing first.
    //If that doesn't work we can also tune it manually.
   // public static double kF = 11.7;
=======
    public double shooterTPS = 840;
    public static double kP = 300.68;
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 18.79;
>>>>>>> Stashed changes

    public static long sndTiming = 125;
    public static long trdTiming = 250;
    public static long fourthTiming = 400;
    public static double defTransferPower = 0.6;
    public static double sndTransferPower = 0.7;
    public static double trdTransferPower = 0.6;
    public static double fourthTransferPower = 0.7;
    public static double defCNTPower = 0.75;
    public static double sndCNTPower = 0.6;
    public static double trdCNTPower = 0.5;
    public static double fourthCNTPower = 0.6;

<<<<<<< Updated upstream
    /*
    public static double sndLaunchVelocity = 350;
=======
    public static double sndLaunchVelocity = 450;
>>>>>>> Stashed changes
    public static double trdLaunchVelocity = 1200;
    public static double fourthLaunchVelocity = 1750;*/

    //We need to tune PIDF before
    public static double sndLaunchVelocity = 0;
    public static double trdLaunchVelocity = 0;
    public static double fourthLaunchVelocity = 0;
    //These are at 64 inches.

    // At 76 inches the shooterTPS would be 1200;
    public static double MAX_TPS = 2800;

    public static double flowerServo1ActivePos = 0;
    public static double flowerServo2ActivePos = 0;

    public static double flowerServo1PassPos = 1;
    public static double flowerServo2PassPos = 1;
    private double intakePower;
    private double transferPower;
    private double contServoPower;

    private boolean isShooting;
    private double activeTPS;
    private double activePower = 0.5;

    private final ElapsedTime shootTimer = new ElapsedTime();
    private final ElapsedTime logTimer = new ElapsedTime();
    private final ElapsedTime dashTimer = new ElapsedTime();


    private final LoggingService logger = new LoggingService();
    private final extPIDF pidfext = new extPIDF();

    // Power actually applied to the launch motors (last loop).
    private double appliedPower = 0;

    // Loop timing for telemetry.
    private long lastLoopNanos = 0;
    private double loopMs = 0;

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
        // External PIDF sets power directly, so the hub's built-in velocity PID must be off.
        launchMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        contServo = hardwareMap.get(CRServo.class, "contServo");
      //  turretServo1 = hardwareMap.get(CRServo.class, "turretServo1");
       // turretServo2 = hardwareMap.get(CRServo.class, "turretServo2");
        flowerServo1 = hardwareMap.get(Servo.class, "flowerServo1");
        flowerServo2 = hardwareMap.get(Servo.class, "flowerServo2");
        gateServo.setPosition(0.16);
        activeTPS = shooterTPS;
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

        follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );




        //It is possible that estimateVelocityTPS is causing loop time issues with bulk cashing.
        //double measuredTPS = pidfext.estimateVelocityTPS(launchMotor);
        double measuredTPS = launchMotor.getVelocity();

<<<<<<< Updated upstream
        if(gamepad2.dpadUpWasPressed()){
            shooterTPS += 5;
        }

        if(gamepad2.dpadDownWasPressed()){
            shooterTPS -= 5;
        }
=======
>>>>>>> Stashed changes


        logger.record();

        if(gamepad2.rightTriggerWasPressed()){
            intakePower = 1;
            transferPower = defTransferPower;
        }
        if(gamepad2.leftTriggerWasPressed()){
            intakePower = 0.0;
            transferPower = defTransferPower;
        }
        if(gamepad2.leftBumperWasPressed()){
            intakePower = -0.9;
            transferPower = -1;
        }
        if(gamepad2.xWasPressed()){
            gateServo.setPosition(0.0);
            contServoPower = 0.0;
            transferPower = defTransferPower;
            isShooting = false;
        }
        if(gamepad2.yWasPressed()){
            shootTimer.reset();
            gateServo.setPosition(0.35);
            contServoPower = defCNTPower;
            transferPower = defTransferPower;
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
        //We can enable after proper cable solution is found.
       // turretServo1.setPower(gamepad2.left_stick_x);
     //   turretServo1.setPower(gamepad2.left_stick_x);

        if(gamepad2.aWasPressed()){
            flowerServo1.setPosition(flowerServo1ActivePos);
            flowerServo2.setPosition(flowerServo2ActivePos);
        }
        if(gamepad2.bWasPressed()){
            flowerServo1.setPosition(flowerServo1PassPos);
            flowerServo2.setPosition(flowerServo2PassPos);
        }

        contServo.setPower(contServoPower);
        intakeMotor.setPower(intakePower);
        transferMotor.setPower(transferPower);
        if(isShooting){
            if(shootTimer.milliseconds() >= fourthTiming){
                transferPower = fourthTransferPower;
                contServoPower = fourthCNTPower;
                activeTPS = shooterTPS+fourthLaunchVelocity;
            } else if(shootTimer.milliseconds() >= trdTiming){
                transferPower = trdTransferPower;
                contServoPower = trdCNTPower;
                activeTPS =  shooterTPS+trdLaunchVelocity;
            } else if(shootTimer.milliseconds() >= sndTiming){
                transferPower = sndTransferPower;
                contServoPower = sndCNTPower;
                activeTPS = shooterTPS+sndLaunchVelocity;
            } else{
                activeTPS = shooterTPS;
            }
        } else{
            activeTPS = shooterTPS;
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

        telemetry.addData("TPS", activeTPS);
        telemetry.addData("Power", appliedPower);
        telemetry.addData("P", kP);
        telemetry.addData("I", kI);
        telemetry.addData("D", kD);
        telemetry.addData("F", kF);
        telemetry.addData("Loop Time", "%.1f ms", loopMs);


        follower.update();
    }

    @Override
    public void stop() {
        logger.stop();
    }
}
