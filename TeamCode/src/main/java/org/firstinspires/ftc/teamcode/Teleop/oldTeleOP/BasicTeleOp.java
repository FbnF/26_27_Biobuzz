package org.firstinspires.ftc.teamcode.Teleop.oldTeleOP;

import static org.firstinspires.ftc.teamcode.Config.FlywheelConfig.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Services.FlywheelController;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * A plain TeleOp: drive, intake, flywheel, and hold Y to shoot. No auto-feeding, no tuning steps.
 *
 * Ball path: intakeMotor (intake + transfer stage 1) -> contServo (stage 2, pushes to the shooter)
 *            -> gateServo -> flywheel (launchMotor + launchMotor1). Names/directions: FlywheelConfig.
 *
 * Gamepad 1: drive (left stick move, right stick turn).
 * Gamepad 2:
 *   right trigger  intake in          left trigger  intake stop       left bumper  intake out
 *   A              flywheel on / off  dpad up/down  speed +/- 25 TPS
 *   hold Y         SHOOT: gate open + contServo + intake push balls into the wheel
 *   right bumper   clear a flywheel fault (after fixing the cause)
 *
 * The flywheel uses FlywheelController (both motors, finds the working encoder by itself, cuts
 * power and says why if something's wrong). Until kV in FlywheelConfig is filled in from the Auto
 * Tune, it runs on a rough fixed voltage for the speed instead (UNTUNED_KS + UNTUNED_KV * speed).
 */
@Config
@TeleOp(name = "Basic TeleOp", group = "TeleOp")
public class BasicTeleOp extends LinearOpMode {

    /** Flywheel speed at start, in TPS (same units as the tuners). */
    public static double START_TPS = 800;
    public static double TPS_STEP = 25;
    public static double INTAKE_POWER = 1.0;
    public static double OUTTAKE_POWER = -0.9;
    /** Only used while FlywheelConfig.kV is 0 (not tuned yet): volts = UNTUNED_KS + UNTUNED_KV * speed. */
    public static double UNTUNED_KS = 0.3;
    public static double UNTUNED_KV = 0.0045;

    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        FlywheelController flywheel = new FlywheelController(hardwareMap);

        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR);
        intake.setDirection(INTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        CRServo feed = hardwareMap.get(CRServo.class, FEED_CR_SERVO);
        feed.setDirection(FEED_CR_SERVO_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        Servo gate = hardwareMap.get(Servo.class, GATE_SERVO);
        gate.setPosition(GATE_CLOSED);

        double targetTps = START_TPS, intakePower = 0;
        boolean flywheelOn = false;

        telemetry.addLine("Basic TeleOp ready. A on gamepad 2 starts the flywheel.");
        if (kV <= 0) telemetry.addLine("Flywheel not tuned yet (kV = 0): using a rough fixed voltage.");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                // ---- Drive ----
                follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
                follower.update();

                // ---- Buttons ----
                if (gamepad2.aWasPressed()) flywheelOn = !flywheelOn;
                if (gamepad2.dpadUpWasPressed()) targetTps = Math.min(targetTps + TPS_STEP, MAX_TPS);
                if (gamepad2.dpadDownWasPressed()) targetTps = Math.max(targetTps - TPS_STEP, 0);
                if (gamepad2.rightBumperWasPressed()) flywheel.clearFault();
                if (gamepad2.rightTriggerWasPressed()) intakePower = INTAKE_POWER;
                if (gamepad2.leftTriggerWasPressed()) intakePower = 0;
                if (gamepad2.leftBumperWasPressed()) intakePower = OUTTAKE_POWER;

                // ---- Flywheel ----
                double tps = flywheelOn ? targetTps : 0;
                flywheel.setTargetTps(tps);
                if (kV <= 0 && tps > 0) flywheel.setManualVolts(UNTUNED_KS + UNTUNED_KV * tps); // not tuned yet
                flywheel.update();

                // ---- Shoot (hold Y) ----
                boolean shooting = gamepad2.y && flywheelOn && flywheel.getFault() == null;
                if (shooting) {
                    gate.setPosition(GATE_OPEN);
                    feed.setPower(CR_SERVO_FEED_POWER);
                    intake.setPower(INTAKE_FEED_POWER);
                } else {
                    gate.setPosition(GATE_CLOSED);
                    feed.setPower(0);
                    intake.setPower(intakePower);
                }

                // ---- Screen and graph ----
                if (flywheel.getFault() != null) {
                    telemetry.addLine("!! FLYWHEEL OFF: " + flywheel.getFault());
                    telemetry.addLine("   Fix it, then right bumper (gamepad 2).");
                }
                telemetry.addData("Flywheel", flywheelOn ? "ON" : "off  (A to start)");
                telemetry.addData("Target / speed", "%.0f / %.0f TPS", targetTps, flywheel.getTps());
                telemetry.addData("At speed", flywheel.isWithin(BURST_TOLERANCE_TPS) ? "YES" : "no");
                telemetry.addData("Encoders", flywheel.getEncoderStatus());
                telemetry.addData("Volts / battery", "%.1f / %.1f V", flywheel.getAppliedVolts(), flywheel.getBatteryVolts());
                telemetry.addData("Control", kV > 0 ? "tuned" : "NOT TUNED (rough fixed voltage)");
                telemetry.addData("Intake", intakePower > 0 ? "in" : intakePower < 0 ? "out" : "stopped");
                telemetry.update();

                TelemetryPacket packet = new TelemetryPacket();
                packet.put("target", tps);
                packet.put("speed", flywheel.getTps());
                packet.put("volts x100", flywheel.getAppliedVolts() * 100);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);
            }
        } finally {
            flywheel.setTargetTps(0);
            flywheel.update();
            intake.setPower(0);
            feed.setPower(0);
            gate.setPosition(GATE_CLOSED);
        }
    }
}
