package org.firstinspires.ftc.teamcode.Services;

import org.firstinspires.ftc.teamcode.Config.TunedValues;

import static org.firstinspires.ftc.teamcode.Config.FlywheelConfig.*;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * Flywheel motors + ONE controller + health checks.
 *
 * The two motors are geared together, so they are one mechanism: we read speed once (average of
 * both encoders, or one of them), compute volts once, and send the SAME volts to both. Two
 * separate setVelocity() loops on geared-together motors fight each other through the gears.
 *
 * We control in volts (RUN_WITHOUT_ENCODER) so a full and a tired battery shoot the same.
 *
 * HEALTH CHECKS: the motor model says what speed a voltage should give: (V - kS) / kV. If the
 * wheel disagrees with the model for longer than it should take to spin up, something is wrong,
 * so we cut power (latched until clearFault()) and say what it probably is.
 *
 * Call update() exactly once per loop.
 */
public class FlywheelController {
    private final DcMotorEx motor;
    private final DcMotorEx motor2; // null if FLYWHEEL_MOTOR_2 is ""
    private final VoltageSensor battery;
    private VelocityController controller;
    private boolean stateSpace;

    private double targetTps = 0;
    private double measuredTps = 0, tps1 = 0, tps2 = 0;
    private double appliedVolts = 0;
    private double batteryVolts = 12.0;
    private double amps1 = 0, amps2 = 0, smoothVolts = 0, smoothTps = 0;
    private long lastNanos = 0, lastVoltageNanos = 0, lastCurrentNanos = 0, readySinceNanos = -1;
    private long problemSinceNanos = -1;
    private String fault = null, pendingProblem = null;
    private boolean modelChecks = true;
    private double loopMs = 0;
    private Double manualVolts = null; // for auto-tune only

    public FlywheelController(HardwareMap hw) {
        TunedValues.loadOnce(); // values saved by "Shooter: Auto Tune", if any
        // Bulk reads: one hub read per loop instead of one per sensor call. Faster, steadier loop.
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        motor = setUpMotor(hw, FLYWHEEL_MOTOR, FLYWHEEL_REVERSED);
        motor2 = FLYWHEEL_MOTOR_2.isEmpty() ? null : setUpMotor(hw, FLYWHEEL_MOTOR_2, FLYWHEEL_2_REVERSED);
        battery = hw.voltageSensor.iterator().next();
        batteryVolts = battery.getVoltage();
        pickController();
    }

    private static DcMotorEx setUpMotor(HardwareMap hw, String name, boolean reversed) {
        DcMotorEx m = hw.get(DcMotorEx.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return m;
    }

    private void pickController() {
        stateSpace = USE_STATE_SPACE;
        controller = stateSpace ? new StateSpaceVelocityController() : new FeedforwardVelocityController();
    }

    public void update() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0.02 : (now - lastNanos) / 1e9;
        loopMs = dt * 1000;
        lastNanos = now;

        if (stateSpace != USE_STATE_SPACE) pickController(); // allow switching live from Dashboard

        // Battery voltage and motor current are slow reads (not in the bulk read); do them rarely.
        if (now - lastVoltageNanos > 100_000_000L) {
            batteryVolts += 0.3 * (battery.getVoltage() - batteryVolts);
            lastVoltageNanos = now;
        }
        if (HEALTH_CHECKS && now - lastCurrentNanos > 200_000_000L) {
            amps1 = motor.getCurrent(CurrentUnit.AMPS);
            amps2 = motor2 != null ? motor2.getCurrent(CurrentUnit.AMPS) : 0;
            lastCurrentNanos = now;
        }

        tps1 = motor.getVelocity(); // ticks per second, at the motor
        tps2 = motor2 != null ? motor2.getVelocity() : tps1;
        switch (motor2 == null ? 1 : SPEED_FROM_MOTOR) {
            case 1: measuredTps = tps1; break;
            case 2: measuredTps = tps2; break;
            default: measuredTps = 0.5 * (tps1 + tps2); // averaging halves encoder noise
        }

        // Smoothed (~0.1 s) volts and speed for the model checks, so P-term jitter can't reset them.
        double k = Math.min(1, dt / 0.1);
        smoothVolts += k * (appliedVolts - smoothVolts);
        smoothTps += k * (measuredTps - smoothTps);
        if (HEALTH_CHECKS && fault == null) checkHealth(now);

        double volts = controller.calculate(measuredTps, targetTps, dt, batteryVolts);
        if (manualVolts != null) volts = FeedforwardVelocityController.clip(manualVolts, -batteryVolts, batteryVolts);
        if (fault != null) volts = 0;
        appliedVolts = volts;
        double power = volts / batteryVolts;
        motor.setPower(power);
        if (motor2 != null) motor2.setPower(power);

        // Ready = within tolerance continuously for READY_SETTLE_MS.
        boolean inBand = fault == null && targetTps > 0 && Math.abs(targetTps - getTps()) < READY_TOLERANCE_TPS;
        if (!inBand) readySinceNanos = -1;
        else if (readySinceNanos < 0) readySinceNanos = now;
    }

    /** Does the wheel do what the volts say it should? Uses LAST loop's volts (what it's responding to). */
    private void checkHealth(long now) {
        double v = Math.abs(smoothVolts), speed = Math.abs(smoothTps), amps = Math.max(amps1, amps2);
        String problem = null;

        String pair = checkMotorPair();
        if (pair != null && pair.startsWith("Encoders read opposite")) {
            problem = "MOTORS FIGHTING: " + pair;
        } else if (amps > STALL_AMPS && Math.abs(measuredTps) < 100) {
            // Works even before the motor is characterized.
            problem = String.format(Locale.US, "STALLED: %.1f A but the wheel isn't turning. Jam, or motors fighting.", amps);
        } else if (modelChecks && kV > 0 && v > kS + 1.5) {
            double expected = (v - kS) / kV;
            if (speed < 0.15 * expected) {
                problem = amps < 3.0
                        ? String.format(Locale.US, "NO ENCODER SIGNAL: %.1f V should give ~%.0f TPS, encoder reads %.0f and current is low (%.1f A). Encoder cable unplugged, or wrong SPEED_FROM_MOTOR.", v, expected, speed, amps)
                        : String.format(Locale.US, "NOT SPINNING UP: %.1f V should give ~%.0f TPS, reads %.0f at %.1f A. Jam or rubbing.", v, expected, speed, amps);
            } else if (expected > 300 && speed > 1.2 * expected) {
                // Under closed loop this reads as "holding speed with far fewer volts than the model needs".
                problem = String.format(Locale.US, "TOO FAST FOR THE VOLTAGE: %.1f V should give ~%.0f TPS, reads %.0f. Belt slipped/off, flywheel loose on its shaft, or kV is wrong (rerun Auto Tune).", v, expected, speed);
            }
        }

        if (problem == null) { problemSinceNanos = -1; pendingProblem = null; return; }
        if (problemSinceNanos < 0) problemSinceNanos = now;
        pendingProblem = problem;
        // Give it time to spin up/down first: 4 time constants (98% settled), at least HEALTH_WINDOW_MS.
        double windowMs = HEALTH_WINDOW_MS;
        if (kV > 0 && kA > 0) windowMs = Math.max(windowMs, 4000 * kA / kV);
        if ((now - problemSinceNanos) / 1e6 > windowMs) fault = problem;
    }

    public void setTargetTps(double tps) { targetTps = Math.max(0, Math.min(tps, MAX_TPS)); manualVolts = null; }
    /** Bypass the controller and apply fixed volts. Auto-tune only. Pass null to release. */
    public void setManualVolts(Double volts) { manualVolts = volts; }
    /** Auto-tune turns the model checks off while it is still measuring the model. */
    public void setModelChecks(boolean on) { modelChecks = on; problemSinceNanos = -1; }

    public boolean isReady() {
        return readySinceNanos >= 0 && (System.nanoTime() - readySinceNanos) / 1e6 >= READY_SETTLE_MS;
    }

    /** Within tol of target right now (no settle time). Used between balls for rapid fire. */
    public boolean isWithin(double tol) {
        return fault == null && targetTps > 0 && Math.abs(targetTps - getTps()) < tol;
    }

    /** Non-null = power is cut. Show it to the driver. */
    public String getFault() { return fault; }
    /** A problem that is happening right now but hasn't lasted long enough to cut power. */
    public String getPendingProblem() { return pendingProblem; }
    public void clearFault() { fault = null; problemSinceNanos = -1; pendingProblem = null; }

    public double getTargetTps() { return targetTps; }
    /** Filtered/estimated wheel TPS. Use this one. */
    public double getTps() { return controller.getEstimatedTps(); }
    /** Raw encoder TPS, noisy. For graphs. */
    public double getRawTps() { return measuredTps; }
    /** Each motor's own encoder. With directions set right, both are positive and nearly equal. */
    public double getMotor1Tps() { return tps1; }
    public double getMotor2Tps() { return tps2; }
    public double getMotor1Amps() { return amps1; }
    public double getMotor2Amps() { return amps2; }
    public double getLoopMs() { return loopMs; }
    public boolean hasSecondMotor() { return motor2 != null; }
    /**
     * Problem with the two-motor setup, or null if it looks fine. Only meaningful while spinning.
     * Opposite signs = one direction flag is wrong (the motors are FIGHTING; stop right away).
     */
    public String checkMotorPair() {
        // Comparing encoders only makes sense when both are plugged in and used.
        if (motor2 == null || SPEED_FROM_MOTOR != 0 || Math.abs(tps1) + Math.abs(tps2) < 200) return null;
        if (tps1 * tps2 < 0) return "Encoders read opposite signs: flip FLYWHEEL_2_REVERSED";
        if (tps1 < 0 && tps2 < 0) return "Both encoders negative: flip BOTH direction flags";
        double ratio = Math.min(tps1, tps2) / Math.max(tps1, tps2);
        if (ratio < 0.9) return String.format(Locale.US,
                "Encoders differ by %.0f%%: unequal gears, a loose set screw, or a bad encoder cable",
                (1 - ratio) * 100);
        return null;
    }
    public double getAppliedVolts() { return appliedVolts; }
    public double getBatteryVolts() { return batteryVolts; }
    public VelocityController getController() { return controller; }
}
