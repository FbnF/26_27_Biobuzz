package org.firstinspires.ftc.teamcode.Services;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Config.NEWShooterConfig;
import org.firstinspires.ftc.teamcode.Config.Storage;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.Config.NEWShooterConfig.CloseGate;
import static org.firstinspires.ftc.teamcode.Config.NEWShooterConfig.endTiming;
import static org.firstinspires.ftc.teamcode.Config.NEWShooterConfig.openGate;
import static org.firstinspires.ftc.teamcode.Teleop.TeleOpBlueTesting.fourthTiming;

/** Shooter, intake, turret and flywheel commands shared by all autos. */
@Config
public class AutoCommands {

    public static double KP = 300;
    public static double KI = 0.01;
    public static double KD = 0.2;
    public static double KF = 17.4;

    public static double FLYWHEEL_TRIM = -35;
    public static double TPS_TOL = 100;

    public static double GATE_CLOSED_POS = 0.1;
    public static double FLOWER_ACTIVE_POS = 0.97;
    public static double FLOWER_PASSIVE_POS = 0.5;
    public static double FLOWER_FLICK_POS = 0.92;
    public static double INTAKE_POWER = 0.9;

    private final Follower follower;
    private final Telemetry telemetry;

    private final RobotHardware robot = new RobotHardware();
    private final extPIDF pidfext = new extPIDF();
    private final TurretService turretService;

    private final DcMotorEx launchMotor;
    private final DcMotorEx launchMotor1;
    private final DcMotor intakeMotor;
    private final DcMotor transferMotor;
    private final Servo gateServo;
    private final Servo flowerServo1;
    private final CRServo contServo;
    private final CRServo sideServo1;
    private final CRServo sideServo2;

    private double targetTPS = 0.0;
    private boolean flywheelOn = true;
    private boolean turretParked = false;

    public AutoCommands(HardwareMap hardwareMap, Follower follower, Telemetry telemetry) {
        this.follower = follower;
        this.telemetry = telemetry;

        robot.initAuto(pidfext, hardwareMap);

        launchMotor = robot.getLaunchMotor();
        launchMotor1 = robot.getLaunchMotor1();
        intakeMotor = robot.getIntakeMotor();
        transferMotor = robot.getTransferMotor();
        gateServo = robot.getGateServo();
        flowerServo1 = robot.getFlowerServo1();
        contServo = robot.getContServo();
        sideServo1 = robot.getSideServo1();
        sideServo2 = robot.getSideServo2();
        turretService = robot.getTurretService();
       // gateServo.setPosition(GATE_CLOSED_POS);
    }

    // ---------------- Call from the OpMode ----------------

    /** Call from start(). */
    public void start() {
        pidfext.reset();
    }

    /** Call every loop(), after follower.update() and before Scheduler.execute(). */
    public void update() {
        Storage.autoPose = follower.pose();

        targetTPS = ShooterService.getInstance().calculateInterprolateValue(
                distance(),
                NEWShooterConfig.DIST_IN_GROUP,
                NEWShooterConfig.TPS_AT_DIST_GROUP,
                2800) + FLYWHEEL_TRIM;

        if (turretParked) {
            pointTurret(0.0);
        } else {
            aimTurret();
        }

        updateFlywheel(flywheelOn ? targetTPS : 0.0);
    }

    /** Also call from init_loop(). */
    public void aimTurret() {
        pointTurret(turretService.getRotationAngle(
                follower.pose().x(), follower.pose().y(), follower.pose().heading()));
    }

    /** Call from stop(). */
    public void stop() {
        launchMotor.setPower(0.0);
        launchMotor1.setPower(0.0);
        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);
        contServo.setPower(0.0);
        sideServo1.setPower(0.0);
        sideServo2.setPower(0.0);
        flowerServo1.setPosition(FLOWER_PASSIVE_POS);
        pointTurret(0.0);
    }

    // ---------------- Shooting commands ----------------

    /** Wait a fixed time for the flywheel, then shoot. */
    public Command shootAfter(double delayMs, double durationSec) {
        return sequential(
                waitMs(delayMs),
                fire(durationSec)
        );
    }

    /** Shoot once the flywheel is at speed, or after timeoutMs at the latest. */
    public Command shootWhenReady(double timeoutMs, double durationSec) {
        return sequential(
                waitUntil(() -> Math.abs(launchMotor.getVelocity() - targetTPS) < TPS_TOL)
                        .raceWith(waitMs(timeoutMs)),
                fire(durationSec)
        );
    }

    /** Runs the shooter logic every loop until the shot time is up. */
    public Command fire(double durationSec) {
        ElapsedTime commandTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> commandTimer.reset())
                .setExecute(() -> runShooterLogic())
                .setDone(() -> commandTimer.seconds() >= durationSec)
                .setEnd(endCondition -> {
                    transferMotor.setPower(0.0);
                    intakeMotor.setPower(0.0);
                    contServo.setPower(0.0);
                    gateServo.setPosition(GATE_CLOSED_POS);
                });
    }

    // ---------------- Mechanism commands ----------------

    public Command startCollecting(double transferPower) {
        return instant(() -> {
            flowerServo1.setPosition(FLOWER_ACTIVE_POS);
            intakeMotor.setPower(INTAKE_POWER);
            sideServo1.setPower(INTAKE_POWER);
            sideServo2.setPower(INTAKE_POWER);
            transferMotor.setPower(transferPower);
        });
    }

    public Command stopCollecting() {
        return instant(() -> {
            flowerServo1.setPosition(FLOWER_PASSIVE_POS);
            intakeMotor.setPower(0.0);
            sideServo1.setPower(0.0);
            sideServo2.setPower(0.0);
            transferMotor.setPower(0.0);
        });
    }

    public Command feed(double intakePower, double transferPower, double contPower) {
        return instant(() -> {
            intakeMotor.setPower(intakePower);
            transferMotor.setPower(transferPower);
            contServo.setPower(contPower);
        });
    }

    public Command flickFlower() {
        return sequential(
                instant(() -> flowerServo1.setPosition(FLOWER_FLICK_POS)),
                waitMs(50),
                instant(() -> flowerServo1.setPosition(FLOWER_ACTIVE_POS))
        );
    }

    /** Turns the flywheel off and returns the turret to 0. */
    public Command park() {
        return instant(() -> {
            flywheelOn = false;
            turretParked = true;
            stop();
        });
    }

    // ---------------- Helpers ----------------

    private double distance() {
        return Math.hypot(
                NEWShooterConfig.blueTargetX - follower.pose().x(),
                NEWShooterConfig.blueTargetY - follower.pose().y());
    }

    private void pointTurret(double targetAngle) {
        turretService.setTargetAngle(targetAngle);
        turretService.updateTurret(follower.pose().y(), true, true);
    }

    private void runShooterLogic() {
        // Same as the working auto: this timer restarts on every call, so the
        // endTiming and fourthTiming branches do not take effect for positive timings.
        ElapsedTime shootTimer = new ElapsedTime();
        shootTimer.reset();
        gateServo.setPosition(openGate);

        intakeMotor.setPower(ShooterService.getInstance().calculateInterprolateValue(
                distance(), NEWShooterConfig.DIST_IN_GROUP, NEWShooterConfig.IntakePower, 1.0));
        contServo.setPower(ShooterService.getInstance().calculateInterprolateValue(
                distance(), NEWShooterConfig.DIST_IN_GROUP, NEWShooterConfig.CNTServo, 1.0));

        if (shootTimer.milliseconds() >= endTiming) {
            transferMotor.setPower(0.8);
            contServo.setPower(0.0);
            gateServo.setPosition(CloseGate);
        } else if (shootTimer.milliseconds() >= fourthTiming) {
            transferMotor.setPower(ShooterService.getInstance().calculateInterprolateValue(
                    distance(), NEWShooterConfig.DIST_IN_GROUP, NEWShooterConfig.FourthTransferPower, 1.0));
        } else {
            transferMotor.setPower(ShooterService.getInstance().calculateInterprolateValue(
                    distance(), NEWShooterConfig.DIST_IN_GROUP, NEWShooterConfig.TransferPower, 1.0));
        }
    }

    private void updateFlywheel(double target) {
        double measuredTPS = launchMotor.getVelocity();
        double appliedPower = (target > 0) ? pidfext.loopPIDF(launchMotor, target, measuredTPS, KP, KI, KD, KF) : 0.0;
        launchMotor.setPower(appliedPower);
        launchMotor1.setPower(appliedPower);

        telemetry.addData("Target TPS", "%.0f", target);
        telemetry.addData("Actual TPS", "%.0f", measuredTPS);
        telemetry.addData("Applied Power", "%.3f", appliedPower);
        telemetry.addData("Robot X", "%.2f", follower.pose().x());
        telemetry.addData("Robot Y", "%.2f", follower.pose().y());
        telemetry.addData("Heading", "%.1f deg", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }
}