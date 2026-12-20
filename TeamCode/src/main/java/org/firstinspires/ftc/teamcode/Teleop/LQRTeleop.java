package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.Services.FlywheelController;
import org.firstinspires.ftc.teamcode.Services.LoggingService;
import org.firstinspires.ftc.teamcode.Services.StateSpaceVelocityController;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static org.firstinspires.ftc.teamcode.Config.FlywheelConfig.*;


@Config
@TeleOp(name = "LQRTeleop")
public class LQRTeleop extends OpMode {

    private Follower follower;

    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;
    private Servo gateServo;

    private Servo flowerServo1;
    private Servo flowerServo2;
    private CRServo contServo;

    private FlywheelController flywheel;

    public double shooterTPS = 1350;
    public static double contServoShootPower = 0.3;

    public static double flowerServo1Pos;
    public static double flowerServo2Pos;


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
    /** After this many ms from Y, the boost sequence ends and the target goes back to shooterTPS. */
    public static long sequenceEndMs = 900;

    private double intakePower;
    private double transferPower;
    private double contServoPower;

    private boolean isShooting;
    private double activeTPS;

    private final ElapsedTime shootTimer = new ElapsedTime();

    private final LoggingService logger = new LoggingService();


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        // FlywheelController runs both launch motors with the same power, picks the LQR controller
        // (forced on here), and handles encoder checks, battery voltage and health faults.
        flywheel = new FlywheelController(hardwareMap, true);
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        flowerServo1 = hardwareMap.get(Servo.class, "flowerServo1");
        flowerServo2 = hardwareMap.get(Servo.class, "flowerServo2");
        contServo = hardwareMap.get(CRServo.class, "contServo");
        contServo.setDirection(DcMotorSimple.Direction.REVERSE);
        gateServo.setPosition(0.16);
        activeTPS = shooterTPS;

        logger.init(this, follower::pose, flywheel::getRawTps);

    }

    @Override
    public void loop() {
        follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        double maxTarget = flywheel.getMaxControllableTps();

        if(gamepad2.dpadUpWasPressed()){
            shooterTPS += 25;
        }

        if(gamepad2.dpadDownWasPressed()){
            shooterTPS -= 25;
        }
        shooterTPS = Math.max(0, Math.min(shooterTPS, maxTarget));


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
            contServoPower = contServoShootPower;
            isShooting = true;
        }

        if(gamepad2.aWasPressed()){
            flowerServo1.setPosition(flowerServo1Pos);
            flowerServo2.setPosition(flowerServo2Pos);
        }

        if(gamepad2.bWasPressed()){
            flowerServo1.setPosition(0);
            flowerServo2.setPosition(0);
        }

        if(isShooting){
            double t = shootTimer.milliseconds();
            if(t >= sequenceEndMs){
                isShooting = false;
                activeTPS = shooterTPS;
            } else if(t >= fourthTiming){
                transferPower = fourthTransferPower;
                activeTPS = stagedTarget(fourthLaunchVelocity, maxTarget);
            } else if(t >= trdTiming){
                transferPower = trdTransferPower;
                activeTPS = stagedTarget(trdLaunchVelocity, maxTarget);
            } else if(t >= sndTiming){
                transferPower = sndTransferPower;
                activeTPS = stagedTarget(sndLaunchVelocity, maxTarget);
            } else{
                activeTPS = shooterTPS;
            }
        } else{
            activeTPS = shooterTPS;
        }
        activeTPS = Math.max(0, Math.min(activeTPS, maxTarget));

        if (gamepad2.rightBumperWasPressed() && flywheel.getFault() != null) {
            flywheel.clearFault(); // same button as FlywheelShotTuner
        }

        flywheel.setTargetTps(activeTPS);
        flywheel.update();

        contServo.setPower(contServoPower);
        intakeMotor.setPower(intakePower);
        transferMotor.setPower(transferPower);

        double measuredTps = flywheel.getRawTps();
        double estimatedTps = flywheel.getTps();
        boolean lqrActive = flywheel.getController() instanceof StateSpaceVelocityController;
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Target Shooter TPS", flywheel.getTargetTps());
        packet.put("Actual Shooter TPS", measuredTps);
        packet.put("Estimated Shooter TPS", estimatedTps);
        packet.put("Shooter Error", flywheel.getTargetTps() - estimatedTps);
        packet.put("Volts", flywheel.getAppliedVolts());
        packet.put("Loop Time ms", flywheel.getLoopMs());
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        telemetry.addData("TPS target", flywheel.getTargetTps());
        telemetry.addData("TPS measured", measuredTps);
        telemetry.addData("TPS estimated", estimatedTps);
        telemetry.addData("Volts", "%.2f", flywheel.getAppliedVolts());
        telemetry.addData("Battery", "%.2f V", flywheel.getBatteryVolts());
        telemetry.addData("Loop ms", "%.1f", flywheel.getLoopMs());
        telemetry.addData("Encoders", flywheel.getEncoderStatus());
        telemetry.addData("Controller", lqrActive ? "LQR (state space)" : "simple feedforward");
        if (lqrActive) {
            telemetry.addData("LQR gain (V/TPS)", "%.5f",
                    ((StateSpaceVelocityController) flywheel.getController()).getLqrGain());
        }
        if (flywheel.getFault() != null) {
            telemetry.addLine("POWER CUT: " + flywheel.getFault() + "  (fix it, then right bumper)");
        } else if (flywheel.getPendingProblem() != null) {
            telemetry.addLine("! " + flywheel.getPendingProblem());
        }
        if (flywheel.getControllerProblem() != null) {
            telemetry.addLine(flywheel.getControllerProblem());
        }

        follower.update();
    }

    /**
     * Target for a ball stage: base speed plus its boost. If the full boosts do not fit below the
     * controllable speed limit, shrink all three by the same factor so ball 2 < ball 3 < ball 4
     * stays ordered and reachable instead of saturating the motor.
     */
    private double stagedTarget(double boost, double maxTarget) {
        double headroom = Math.max(0, maxTarget - shooterTPS);
        double largestBoost = Math.max(sndLaunchVelocity, Math.max(trdLaunchVelocity, fourthLaunchVelocity));
        if (largestBoost > 0 && headroom < largestBoost) {
            boost *= headroom / largestBoost;
        }
        return Math.max(0, Math.min(shooterTPS + boost, maxTarget));
    }

    @Override
    public void stop() {
        logger.stop();
    }
}
