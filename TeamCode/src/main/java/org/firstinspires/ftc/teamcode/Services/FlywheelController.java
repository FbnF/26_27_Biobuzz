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
 * The two motors are geared together, so they are one mechanism: we read speed once, compute volts
 * once, and send the SAME volts to both.
 *
 * ENCODERS: works out by itself which motors have a working encoder, like the Auto Tune does. An
 * encoder "works" once it reads real speed; it's "missing" if it reads ~0 while the other one reads
 * the wheel turning. Speed = average of the working ones (both: average, one: just that one). If
 * volts go in and NEITHER counts, power is cut and the driver is told. SPEED_FROM_MOTOR = 1 or 2
 * forces one motor instead. Two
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
    // null = follow FlywheelConfig.USE_STATE_SPACE; true/false = forced by the OpMode (e.g. LQRTeleop)
    private final Boolean forceStateSpace;
    private boolean stateSpaceWanted;
    private String controllerProblem = null;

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

    // Encoder detection. "works" = has read real speed; "missing" = reads ~0 while the other reads the wheel turning.
    private static final double ENC_COUNTS_TPS = 60, ENC_ZERO_TPS = 20, ENC_OTHER_MOVING_TPS = 300;
    private final boolean[] encWorks = new boolean[2], encMissing = new boolean[2];
    private final long[] encZeroSince = {-1, -1};
    private long noEncoderSince = -1;

    public FlywheelController(HardwareMap hw) {
        this(hw, null);
    }

    /**
     * @param useStateSpace true = always use the LQR controller, false = always use the simple one,
     *                      null = follow FlywheelConfig.USE_STATE_SPACE (Dashboard switch works)
     */
    public FlywheelController(HardwareMap hw, Boolean useStateSpace) {
        forceStateSpace = useStateSpace;
        TunedValues.loadOnce(); // only if FlywheelConfig.USE_SAVED_TUNING is on (off by default)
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

    private boolean wantStateSpace() {
        return forceStateSpace != null ? forceStateSpace : USE_STATE_SPACE;
    }

    private boolean stateSpaceAvailable() {
        return kV > 0 && kA > 0;
    }

    private void pickController() {
        boolean want = wantStateSpace();
        boolean can = stateSpaceAvailable();
        stateSpaceWanted = want;
        stateSpace = want && can;
        controller = stateSpace ? new StateSpaceVelocityController() : new FeedforwardVelocityController();
        // Never throw in the loop because the model is not tuned yet: fall back and say why.
        controllerProblem = (want && !can)
                ? "LQR/state space is OFF: set kV and kA in FlywheelConfig (run Flywheel Auto Tune). Using the simple controller."
                : null;
    }

    public void update() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0.02 : (now - lastNanos) / 1e9;
        loopMs = dt * 1000;
        lastNanos = now;

        // Re-pick when the Dashboard switch changes, a forced choice differs, or the model becomes
        // ready / not ready while state space is wanted.
        boolean wantSs = wantStateSpace();
        if (wantSs != stateSpaceWanted || (wantSs && stateSpaceAvailable() != stateSpace)) pickController();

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
        detectEncoders(now);
        boolean use1 = encWorks[0] && !encMissing[0], use2 = motor2 != null && encWorks[1] && !encMissing[1];
        switch (motor2 == null ? 1 : SPEED_FROM_MOTOR) {
            case 1: measuredTps = tps1; break;
            case 2: measuredTps = tps2; break;
            default:
                if (use1 && use2) measuredTps = 0.5 * (tps1 + tps2); // averaging halves encoder noise
                else if (use1) measuredTps = tps1;
                else if (use2) measuredTps = tps2;
                else measuredTps = Math.abs(tps1) >= Math.abs(tps2) ? tps1 : tps2; // not sure yet: the one that moves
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

    /** Which encoders count? Also cuts power if volts go in and neither one does. */
    private void detectEncoders(long now) {
        double[] t = {Math.abs(tps1), motor2 != null ? Math.abs(tps2) : 0};
        int n = motor2 != null ? 2 : 1;
        for (int i = 0; i < n; i++) {
            if (t[i] > ENC_COUNTS_TPS) { encWorks[i] = true; encMissing[i] = false; encZeroSince[i] = -1; continue; }
            // The other encoder sees the wheel turning but this one reads ~0 for 0.3 s: this one is missing.
            boolean otherMoving = n == 2 && t[1 - i] > ENC_OTHER_MOVING_TPS;
            if (otherMoving && t[i] < ENC_ZERO_TPS) {
                if (encZeroSince[i] < 0) encZeroSince[i] = now;
                if (now - encZeroSince[i] > 300_000_000L) encMissing[i] = true;
            } else {
                encZeroSince[i] = -1;
            }
        }
        // Neither encoder has ever counted, but real volts have gone in for a second.
        boolean anyWorks = encWorks[0] || (n == 2 && encWorks[1]);
        if (!anyWorks && fault == null && Math.abs(smoothVolts) > 3.0) {
            if (noEncoderSince < 0) noEncoderSince = now;
            if (now - noEncoderSince > 1_000_000_000L) {
                fault = String.format(Locale.US, "NO SPEED READING: %.1f V went in but %s. "
                        + "Plug an encoder cable into the encoder port with the SAME number as that motor's port, "
                        + "or the wheel is jammed.", Math.abs(smoothVolts),
                        n == 2 ? "neither flywheel encoder counts" : "the flywheel encoder doesn't count");
                pendingProblem = null;
            }
        } else {
            noEncoderSince = -1;
        }
    }

    /** For the driver: which encoders the speed comes from. */
    public String getEncoderStatus() {
        if (motor2 == null) return encWorks[0] ? FLYWHEEL_MOTOR + " OK" : "not checked yet (spin the flywheel)";
        if (SPEED_FROM_MOTOR == 1 || SPEED_FROM_MOTOR == 2)
            return "forced to " + (SPEED_FROM_MOTOR == 1 ? FLYWHEEL_MOTOR : FLYWHEEL_MOTOR_2) + " (SPEED_FROM_MOTOR)";
        boolean ok1 = encWorks[0] && !encMissing[0], ok2 = encWorks[1] && !encMissing[1];
        if (ok1 && ok2) return "both OK, using the average";
        if (ok1) return "using " + FLYWHEEL_MOTOR + (encMissing[1] ? " (" + FLYWHEEL_MOTOR_2 + " has no encoder)" : " (checking " + FLYWHEEL_MOTOR_2 + ")");
        if (ok2) return "using " + FLYWHEEL_MOTOR_2 + (encMissing[0] ? " (" + FLYWHEEL_MOTOR + " has no encoder)" : " (checking " + FLYWHEEL_MOTOR + ")");
        return "not checked yet (spin the flywheel)";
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
    public void clearFault() { fault = null; problemSinceNanos = -1; pendingProblem = null; noEncoderSince = -1; }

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
        if (!encWorks[0] || !encWorks[1] || encMissing[0] || encMissing[1]) return null; // only one encoder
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
    /** Non-null when the requested controller cannot run yet (state space needs kV and kA). */
    public String getControllerProblem() { return controllerProblem; }

    /**
     * Highest target the flywheel can actually hold. Limited by MAX_TPS and by the motor model
     * (volts = kS + kV * tps) at the current battery voltage. Keeps 15% of the battery voltage
     * for feedback, so the LQR always has room to correct instead of sitting at full voltage.
     * Without a model, returns MAX_TPS.
     */
    public double getMaxControllableTps() {
        double max = MAX_TPS;
        if (kV > 0 && kA > 0) {
            double usableVolts = 0.85 * batteryVolts;
            double modelMax = (usableVolts - kS) / kV;
            if (modelMax > 0) max = Math.min(max, modelMax);
        }
        return Math.max(0, max);
    }
}
