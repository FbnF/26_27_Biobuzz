package org.firstinspires.ftc.teamcode.Testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Config.FlywheelConfig;

// Finds kS, kV and kA for the flywheel. Takes about 30 seconds.
//
// Before you start: take all the balls out, close the gate, make sure nothing
// is touching the wheels, and use a charged battery.
// Press START, then press A on gamepad 1. Press B at any time to stop.
//
// Test 0 (direction check): the flywheel has two motors geared together.
//   First we spin only the main motor, then both. If both together is much
//   slower, the motors are fighting each other and we stop right away.
//
// Test 1 (ramp): slowly turn up the volts and write down the speed.
//   If you draw volts vs speed it makes a straight line.
//   The slope of the line is kV. Where it crosses zero speed is kS.
//
// Test 2 (step): start from stopped, jump straight to STEP_VOLTS, and time how
//   long it takes to get to 63% of its top speed. That time times kV is kA.
//
// Copy the numbers into Config/FlywheelConfig.java.
@Config
@TeleOp(name = "FlywheelCharacterization", group = "Testing")
public class FlywheelCharacterization extends LinearOpMode {

    public static double RAMP_VOLTS_PER_SEC = 0.5;
    public static double RAMP_MAX_VOLTS = 10.0;
    // Skip the very start of the ramp while the wheel is just starting to move
    public static double RAMP_IGNORE_BELOW_VOLTS = 1.5;

    public static double STEP_VOLTS = 8.0;
    public static double STEP_TIME_S = 3.0;

    // Volts used for the direction check (kept low so nothing gets hurt)
    public static double CHECK_VOLTS = 3.0;

    private DcMotorEx mainMotor;
    private DcMotorEx secondMotor;
    private VoltageSensor battery;
    private Telemetry dashTelemetry;

    @Override
    public void runOpMode() {
        dashTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        mainMotor = hardwareMap.get(DcMotorEx.class, FlywheelConfig.MAIN_MOTOR_NAME);
        secondMotor = hardwareMap.get(DcMotorEx.class, FlywheelConfig.SECOND_MOTOR_NAME);

        if (FlywheelConfig.MAIN_MOTOR_REVERSED) {
            mainMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            mainMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        }
        if (FlywheelConfig.SECOND_MOTOR_REVERSED) {
            secondMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            secondMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        mainMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        secondMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        mainMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        secondMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        battery = hardwareMap.voltageSensor.iterator().next();

        dashTelemetry.addLine("Take all the balls out. Wheels must spin freely.");
        dashTelemetry.addLine("Press START, then A on gamepad 1.");
        dashTelemetry.update();
        waitForStart();

        while (opModeIsActive() && !gamepad1.a) {
            dashTelemetry.addLine("Press A on gamepad 1 to begin. B stops at any time.");
            dashTelemetry.update();
        }

        // ================= Test 0: direction check =================
        double speedMainOnly = spinForOneSecond(CHECK_VOLTS, false);
        waitForWheelToStop();
        double speedBoth = spinForOneSecond(CHECK_VOLTS, true);
        waitForWheelToStop();
        if (!opModeIsActive() || gamepad1.b) {
            return;
        }

        if (speedMainOnly < 50) {
            showProblem("The main motor didn't spin the wheel (speed " + Math.round(speedMainOnly) + ").",
                    "Check that the encoder cable is plugged into the main motor's port.");
            return;
        }
        if (speedBoth < 0.7 * speedMainOnly) {
            showProblem("The two motors are FIGHTING each other!",
                    "Flip SECOND_MOTOR_REVERSED in FlywheelConfig and run this again.");
            return;
        }

        // ================= Test 1: ramp =================
        // We add up numbers as we go so we can fit a straight line at the end.
        // (This is the normal "line of best fit" math.)
        double count = 0;
        double sumSpeed = 0;
        double sumVolts = 0;
        double sumSpeedSquared = 0;
        double sumSpeedTimesVolts = 0;

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !gamepad1.b) {
            double volts = RAMP_VOLTS_PER_SEC * timer.seconds();
            if (volts > RAMP_MAX_VOLTS) {
                break;
            }

            setMotorPower(volts / battery.getVoltage());
            double speed = mainMotor.getVelocity();

            if (volts >= RAMP_IGNORE_BELOW_VOLTS && speed > 50) {
                count = count + 1;
                sumSpeed = sumSpeed + speed;
                sumVolts = sumVolts + volts;
                sumSpeedSquared = sumSpeedSquared + speed * speed;
                sumSpeedTimesVolts = sumSpeedTimesVolts + speed * volts;
            }

            showProgress("RAMP", volts, speed);
        }
        setMotorPower(0);
        if (!opModeIsActive() || gamepad1.b) {
            return;
        }

        // Line of best fit: volts = kS + kV * speed
        double kV = (count * sumSpeedTimesVolts - sumSpeed * sumVolts)
                / (count * sumSpeedSquared - sumSpeed * sumSpeed);
        double kSFromRamp = (sumVolts - kV * sumSpeed) / count;

        waitForWheelToStop();
        if (!opModeIsActive() || gamepad1.b) {
            return;
        }

        // ================= Test 2: step =================
        double[] times = new double[2000];
        double[] speeds = new double[2000];
        int samples = 0;

        timer.reset();
        while (opModeIsActive() && !gamepad1.b && timer.seconds() < STEP_TIME_S) {
            setMotorPower(STEP_VOLTS / battery.getVoltage());
            double speed = mainMotor.getVelocity();

            if (samples < times.length) {
                times[samples] = timer.seconds();
                speeds[samples] = speed;
                samples = samples + 1;
            }

            showProgress("STEP", STEP_VOLTS, speed);
        }
        setMotorPower(0);
        if (!opModeIsActive() || gamepad1.b) {
            return;
        }

        // Top speed = average speed over the last half second
        double topSpeedSum = 0;
        int topSpeedCount = 0;
        for (int i = 0; i < samples; i++) {
            if (times[i] >= STEP_TIME_S - 0.5) {
                topSpeedSum = topSpeedSum + speeds[i];
                topSpeedCount = topSpeedCount + 1;
            }
        }
        double topSpeed = topSpeedSum / topSpeedCount;

        // Time to reach 63% of top speed
        double timeTo63 = 0;
        for (int i = 0; i < samples; i++) {
            if (speeds[i] >= 0.632 * topSpeed) {
                timeTo63 = times[i];
                break;
            }
        }

        double kA = kV * timeTo63;

        // During the ramp the wheel was also speeding up, which took a little
        // extra voltage. Take that out so kS is only the friction part.
        double kS = kSFromRamp - timeTo63 * RAMP_VOLTS_PER_SEC;

        // Check: what speed does our math say STEP_VOLTS should give?
        double predictedSpeed = (STEP_VOLTS - kS) / kV;

        while (opModeIsActive()) {
            dashTelemetry.addLine("Motor directions OK (both motors push the same way)");
            dashTelemetry.addLine("DONE! Copy these into FlywheelConfig:");
            dashTelemetry.addData("kS", "%.4f", kS);
            dashTelemetry.addData("kV", "%.6f", kV);
            dashTelemetry.addData("kA", "%.6f", kA);
            dashTelemetry.addLine("");
            dashTelemetry.addData("Time to 63%", "%.3f s", timeTo63);
            dashTelemetry.addData("Top speed at 12V (guess)", "%.0f tps", (12 - kS) / kV);
            dashTelemetry.addData("Step test speed", "%.0f tps", topSpeed);
            dashTelemetry.addData("Math says it should be", "%.0f tps", predictedSpeed);
            dashTelemetry.addLine("If those two are more than 5% apart, run it again.");
            dashTelemetry.update();
        }
    }

    // Both motors always get the same power
    private void setMotorPower(double power) {
        mainMotor.setPower(power);
        secondMotor.setPower(power);
    }

    // Spins the flywheel for 1 second and returns the speed at the end.
    // If useBothMotors is false, only the main motor gets power.
    private double spinForOneSecond(double volts, boolean useBothMotors) {
        ElapsedTime timer = new ElapsedTime();
        double speed = 0;
        String name = "DIRECTION CHECK: main motor only";
        if (useBothMotors) {
            name = "DIRECTION CHECK: both motors";
        }

        while (opModeIsActive() && !gamepad1.b && timer.seconds() < 1.0) {
            double power = volts / battery.getVoltage();
            mainMotor.setPower(power);
            if (useBothMotors) {
                secondMotor.setPower(power);
            } else {
                secondMotor.setPower(0);
            }
            speed = mainMotor.getVelocity();
            showProgress(name, volts, speed);
        }
        setMotorPower(0);
        return speed;
    }

    private void waitForWheelToStop() {
        setMotorPower(0);
        while (opModeIsActive() && !gamepad1.b && Math.abs(mainMotor.getVelocity()) > 20) {
            showProgress("SLOWING DOWN", 0, mainMotor.getVelocity());
        }
        sleep(500);
    }

    // Shows a problem on the screen until the opmode is stopped
    private void showProblem(String problem, String fix) {
        setMotorPower(0);
        while (opModeIsActive()) {
            dashTelemetry.addLine("STOPPED: " + problem);
            dashTelemetry.addLine(fix);
            dashTelemetry.update();
        }
    }

    private void showProgress(String test, double volts, double speed) {
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("velocity", speed);
        packet.put("volts x100", volts * 100);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        dashTelemetry.addData("Test", test);
        dashTelemetry.addData("Volts", "%.2f", volts);
        dashTelemetry.addData("Speed", "%.0f tps", speed);
        dashTelemetry.update();
    }
}
