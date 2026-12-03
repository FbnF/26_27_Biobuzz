package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Services.LoggingService;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Timer;
import java.util.TimerTask;

@Config
@TeleOp(name = "FusedManualTeleop", group = "TeleOp")
public class FusedManualTeleop extends LinearOpMode {

    private Follower follower;
    private final LoggingService logger = LoggingService.getInstance();

    private DcMotorEx launchMotor;
    private DcMotorEx turretMotor;
    //private DcMotorEx launchMotor1;
    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;
    private Servo gateServo;
    private CRServo contServo;

    // Tuned PIDF Coefficients (enter final numbers from PIDFFlywheelTuning here)
    public static double TUNED_P = 430.0;
    public static double TUNED_I = 1.0;
    public static double TUNED_D = 0.0;
    public static double TUNED_F = 24.41;

    public static double TPS_ToL_BANG = 240;
    public static double TPS_TOL = 25.0;
    public static double TPS_STEP = 25.0; // 25 TPS per D-Pad Up/Down press
    public static double MAX_TPS_CAP = 2800.0; // Absolute safety cap

    public static long firstTiming = 12;
    public static long secondTiming = 24;
    public static long thirdTiming = 45;


    public static double transferMotorfst = 0.05;
    public static double getTransferMotor2nd = -0.25;
    public static double getTransferMotortrd = 0.9;
    public static double gatePosefst = 0.11;
    public static double getGatePosesnd = 0.35;
    public static double gatePostrd = 0.11;





    private boolean shooting = false;
    private double gatePos = 0.11;
    private double intakeTPS = 0.0;
    private double shooterTPS = 1100;
    private double curTransferTps = 700.0;
    private double turretPower = 0.0;

    private boolean lastRightTrigger2 = false;
    private boolean lastLeftTrigger2 = false;
    private boolean lastLeftBumper2 = false;
    private boolean lastDpadRight2 = false;
    private boolean lastDpadLeft2 = false;
    private boolean lastDpadUp2 = false;
    private boolean lastDpadDown2 = false;
    private boolean lastY2 = false;
    private boolean lastX2 = false;

    @Override
    public void runOpMode() {
        Telemetry dashTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);

        try {
            launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
            launchMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            launchMotor.setDirection(DcMotorSimple.Direction.FORWARD);            launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        } catch (Exception ignored) {
            launchMotor = null;
        }
/*
        try {
            launchMotor1 = hardwareMap.get(DcMotorEx.class, "launchMotor1");
            launchMotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            launchMotor1.setDirection(DcMotorSimple.Direction.FORWARD);            launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        } catch (Exception ignored) {
            launchMotor1 = null;
        }

 */

        try { turretMotor = hardwareMap.get(DcMotorEx.class, "turretMotor"); } catch (Exception ignored) {}
        try { transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor"); } catch (Exception ignored) {}
        try { intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor"); } catch (Exception ignored) {}
        try { gateServo = hardwareMap.get(Servo.class, "gateServo"); } catch (Exception ignored) {}
        try { contServo = hardwareMap.get(CRServo.class, "contServo"); } catch (Exception ignored) {}

        if (contServo != null) {
            contServo.setDirection(CRServo.Direction.REVERSE);
            contServo.setPower(0);
        }

        if (gateServo != null) {
            gateServo.setPosition(gatePos);
        }

        dashTelemetry.addLine("PIDF Manual TeleOp Ready");
        dashTelemetry.addData("Launch Motor", launchMotor != null ? "OK" : "MISSING");
        dashTelemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        logger.init(this, follower::pose, () -> launchMotor != null ? launchMotor.getVelocity() : Double.NaN);

        try {
            while (opModeIsActive()) {
                follower.update();

                double axial = -gamepad1.right_stick_y;
                double lateral = -gamepad1.left_stick_x;
                double turn = -gamepad1.right_stick_x;
                follower.manual(axial, lateral, turn);

                intakeLogic();
                tpsAdjustments();

                shooterLogic(firstTiming, secondTiming, thirdTiming);
                settingPowers();
                postData(dashTelemetry);
                logger.record();

                updateButtonStates();
            }
        } finally {
            logger.stop();
            if (launchMotor != null) {
                launchMotor.setVelocity(0.0);
                launchMotor.setPower(0.0);
            }
            if (intakeMotor != null) intakeMotor.setPower(0.0);
            if (transferMotor != null) transferMotor.setPower(0.0);
            if (contServo != null) contServo.setPower(0.0);
            if (turretMotor != null) turretMotor.setPower(0.0);
        }
    }

    private void updateButtonStates() {
        lastRightTrigger2 = gamepad2.right_trigger > 0.5;
        lastLeftTrigger2 = gamepad2.left_trigger > 0.5;
        lastLeftBumper2 = gamepad2.leftBumperWasPressed();
        lastDpadRight2 = gamepad2.dpadRightWasPressed();
        lastDpadLeft2 = gamepad2.dpadLeftWasPressed();
        lastDpadUp2 = gamepad2.dpadUpWasPressed();
        lastDpadDown2 = gamepad2.dpadDownWasPressed();
        lastY2 = gamepad2.yWasPressed();
        lastX2 = gamepad2.xWasPressed();
    }

    private void intakeLogic() {
        boolean rightTriggerPressed = (gamepad2.right_trigger > 0.5) && !lastRightTrigger2;
        boolean leftTriggerPressed = (gamepad2.left_trigger > 0.5) && !lastLeftTrigger2;
        boolean leftBumperPressed = gamepad2.left_bumper && !lastLeftBumper2;

        if (rightTriggerPressed && !shooting) {
            if (transferMotor != null) transferMotor.setPower(0.7);
            intakeTPS = 0.9;
        }
        if (leftTriggerPressed && !shooting) {
            if (transferMotor != null) transferMotor.setPower(0.7);
            intakeTPS = 0.0;
        }
        if (leftBumperPressed && !shooting) {
            if (transferMotor != null) transferMotor.setPower(-0.7);
            intakeTPS = -0.9;
        }
    }

    private void tpsAdjustments() {
        boolean dpadRightPressed = gamepad2.dpad_right && !lastDpadRight2;
        boolean dpadLeftPressed = gamepad2.dpad_left && !lastDpadLeft2;
        boolean dpadUpPressed = gamepad2.dpad_up && !lastDpadUp2;
        boolean dpadDownPressed = gamepad2.dpad_down && !lastDpadDown2;

        if (dpadRightPressed && !shooting) curTransferTps += TPS_STEP;
        if (dpadLeftPressed && !shooting) curTransferTps -= TPS_STEP;
        if (dpadUpPressed) shooterTPS = Math.min(MAX_TPS_CAP, shooterTPS + TPS_STEP);
        if (dpadDownPressed) shooterTPS = Math.max(0.0, shooterTPS - TPS_STEP);
    }

    private void shooterLogic(long fst, long snd, long trd) {
        boolean yPressed = gamepad2.y && !lastY2;
        boolean xPressed = gamepad2.x && !lastX2;

        if (yPressed) {
            Timer timer = new Timer();
            Timer timer2 = new Timer();
            Timer timer3 = new Timer();

            shooting = true;
            if (transferMotor != null) transferMotor.setPower(0);
            intakeTPS = 0.9;
            gatePos = 0.35;
            timer.schedule(new TimerTask() {
                @Override
                public void run() {
                    //   gatePos = gatePosefst;
                    transferMotor.setPower(transferMotorfst);
                    intakeMotor.setPower(0.0);
                    timer.cancel(); // Stop the timer
                }
            }, fst);
            timer2.schedule(new TimerTask() {
                @Override
                public void run() {
                    //  gatePos = getGatePosesnd;
                    transferMotor.setPower(getTransferMotor2nd);
                    timer.cancel(); // Stop the timer
                }
            }, snd);
            timer3.schedule(new TimerTask() {
                @Override
                public void run() {
                    //   gatePos = gatePostrd;
                    transferMotor.setPower(getTransferMotortrd);
                    intakeMotor.setPower(0.0);
                    timer.cancel(); // Stop the timer
                }
            }, trd);
            if (contServo != null) contServo.setPower(1.0);
        }
        if (xPressed) {
            shooting = false;
            if (transferMotor != null) transferMotor.setPower(1.0);
            intakeTPS = 0.9;
            gatePos = 0.11;
            if (contServo != null) contServo.setPower(0.0);
        }
        turretPower = gamepad2.right_stick_x;
    }

    private void settingPowers() {
        if (gateServo != null) gateServo.setPosition(gatePos);
        if (intakeMotor != null) intakeMotor.setPower(intakeTPS);
        if (turretMotor != null) turretMotor.setPower(turretPower);

        if (launchMotor != null) {
            shooterTPS = Math.min(shooterTPS, MAX_TPS_CAP);
            if (shooterTPS > 0) {
                PIDFCoefficients pidf = new PIDFCoefficients(TUNED_P, TUNED_I, TUNED_D, TUNED_F);
                launchMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                launchMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
                //launchMotor1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
               // launchMotor1.setVelocity(shooterTPS);
                launchMotor.setVelocity(shooterTPS);
            } else {
                launchMotor.setVelocity(0.0);
                launchMotor.setPower(0.0);
                //launchMotor1.setPower(0.0);
            }
            if(shooterTPS < shooterTPS - TPS_ToL_BANG){
                launchMotor.setPower(0.9);
                //launchMotor1.setPower(0.9);
            } else if (shooterTPS > shooterTPS + TPS_ToL_BANG) {
                launchMotor.setPower(0.0);
              //  launchMotor1.setPower(0.0);
            }
        }
    }

    private void postData(Telemetry dashTelemetry) {
        double actualTPS = (launchMotor != null) ? launchMotor.getVelocity() : 0.0;
        double error = shooterTPS - actualTPS;
        boolean isSettled = Math.abs(error) <= TPS_TOL;

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Target Shooter TPS", shooterTPS);
        packet.put("Actual Shooter TPS", actualTPS);
        packet.put("Shooter Error", error);
        packet.put("Motor Power", launchMotor != null ? launchMotor.getPower() * 1000.0 : 0.0);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        dashTelemetry.addLine("PIDF Manual TeleOp Running");
        dashTelemetry.addData("Target Shooter TPS", "%.0f tps (dpad up/down +/- 25)", shooterTPS);
        dashTelemetry.addData("Current Shooter TPS", "%.0f tps", actualTPS);
        dashTelemetry.addData("Shooter Error", "%.0f tps", error);
        if (shooterTPS >= MAX_TPS_CAP) {
            dashTelemetry.addData("TPS Warning", "OVER TPS LIMIT (CLAMPED TO 2800)");
        }
        dashTelemetry.addData("Shooter Power", "%.3f", launchMotor != null ? launchMotor.getPower() : 0.0);
        //dashTelemetry.addData("Shooter Power 1", "%.3f", launchMotor1 != null ? launchMotor1.getPower() : 0.0);

        dashTelemetry.addData("Shooter Settled", isSettled);
        dashTelemetry.addData("Is Shooting", shooting);
        dashTelemetry.addData("Gate Position", "%.2f", gatePos);
        dashTelemetry.addData("Tuned P", "%.5f", TUNED_P);
        dashTelemetry.addData("Tuned I", "%.5f", TUNED_I);
        dashTelemetry.addData("Tuned F", "%.5f", TUNED_F);
        dashTelemetry.update();
    }
}
