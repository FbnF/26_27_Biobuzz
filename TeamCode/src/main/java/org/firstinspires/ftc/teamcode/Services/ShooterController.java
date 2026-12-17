package org.firstinspires.ftc.teamcode.Services;

import static org.firstinspires.ftc.teamcode.Config.FlywheelConfig.*;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Flywheel + feed + gate, with closed-loop shot spacing and misfeed handling.
 *
 * Ball path:  intakeMotor (intake AND transfer stage 1)  ->  feed servo (contServo, stage 2,
 *             pushes the ball to the shooter)  ->  gate servo  ->  flywheel (2 motors).
 * While a burst is firing this class runs the intake motor too; leave it alone during isBusy().
 *
 * For each ball:  wait until wheel is READY -> feed -> see the speed DIP (ball left)
 *                 -> stop feed -> wait until READY again -> next ball.
 *
 * MISFEEDS: the feed can spin without moving the ball (slipping) or jam on it. If no shot
 * is seen within FEED_ATTEMPT_MS, we reverse briefly (UNJAM_MS) to re-seat the ball and push
 * again, up to FEED_RETRIES times. Then we give up on the burst and say why:
 *   - with a handoff sensor: ball there but not fed = STUCK/SLIPPING; no ball = OUT OF BALLS.
 *   - without one: intake motor current high = JAMMED; low = out of balls OR slipping (can't tell).
 * Every retry and failure is counted and logged, so feed reliability is visible in the data.
 *
 * Non-blocking: call update() once every loop (TeleOp or Auto). No Timer threads.
 */
public class ShooterController {
    public enum State { IDLE, SPINNING, WAIT_READY, FEEDING, UNJAM, RECOVERING }

    public final FlywheelController flywheel;
    private final DcMotorEx intake;   // intake + transfer stage 1
    private final CRServo feedServo;
    private final Servo gate;
    private final DistanceSensor handoff; // null if HANDOFF_SENSOR is ""

    private State state = State.IDLE;
    private int ballsRemaining = 0, ballInBurst = 0, burstCount = 0;
    private int attempt = 0, lowSamples = 0;
    private long stateStartNanos = System.nanoTime(), ballStartNanos = 0, lastAmpsNanos = 0;
    private double ampsSum = 0, intakeAmps = 0;
    private int ampsN = 0;
    private ShotRecord current;
    private String lastFeedProblem = null;
    private final List<ShotRecord> shots = new ArrayList<>();
    private final List<ShotRecord> feedFailures = new ArrayList<>();
    private int totalRetries = 0, firstTryBalls = 0;

    public ShooterController(HardwareMap hw) {
        flywheel = new FlywheelController(hw);
        intake = hw.get(DcMotorEx.class, INTAKE_MOTOR);
        intake.setDirection(INTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // stop the next ball crisply between shots
        feedServo = hw.get(CRServo.class, FEED_CR_SERVO);
        feedServo.setDirection(FEED_CR_SERVO_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        gate = hw.get(Servo.class, GATE_SERVO);
        handoff = HANDOFF_SENSOR.isEmpty() ? null : hw.get(DistanceSensor.class, HANDOFF_SENSOR);
        gate.setPosition(GATE_CLOSED);
        feedOff();
    }

    /** Start (or change) wheel speed without shooting. Spin up early, while driving. */
    public void spinUp(double tps) {
        flywheel.setTargetTps(tps);
        if (state == State.IDLE) setState(State.SPINNING);
    }

    /** Shoot up to n balls, each one only when the wheel is ready. */
    public void fire(int n) {
        if (flywheel.getTargetTps() <= 0) spinUp(TARGET_TPS);
        if (isBusy()) return;
        ballsRemaining = n;
        ballInBurst = 0;
        burstCount++;
        lastFeedProblem = null;
        startNextBall();
    }

    /** Abort a burst but keep the wheel spinning. */
    public void cancelBurst() {
        if (isBusy()) { current = null; endBurst(); }
    }

    public void stop() {
        feedOff();
        gate.setPosition(GATE_CLOSED);
        flywheel.setTargetTps(0);
        ballsRemaining = 0;
        current = null;
        setState(State.IDLE);
    }

    public void update() {
        flywheel.update();
        if (flywheel.getFault() != null && isBusy()) { current = null; endBurst(); } // power was cut: stop feeding
        double tps = flywheel.getTps();

        switch (state) {
            case IDLE:
            case SPINNING:
                break; // intake and feed servo are left alone so intake code can use them

            case WAIT_READY:
                feedHold();
                if (attempt > 0 && dipSeen()) { shotLeft(); break; } // a "failed" push that went in late
                if (readyForBall()) {
                    if (attempt == 0) current.waitedMs = msInState();
                    current.tpsAtFeed = tps;
                    current.minTps = tps;
                    lowSamples = 0;
                    current.batteryVolts = flywheel.getBatteryVolts();
                    gate.setPosition(GATE_OPEN);
                    ampsSum = 0;
                    ampsN = 0;
                    setState(State.FEEDING);
                }
                break;

            case FEEDING:
                feedOn();
                sampleIntakeAmps();
                if (dipSeen()) {
                    shotLeft();
                } else if (msInState() > FEED_ATTEMPT_MS) {
                    handleNoShot();
                }
                break;

            case UNJAM:
                if (dipSeen()) { shotLeft(); break; } // the ball went in just as the push timed out
                intake.setPower(INTAKE_UNJAM_POWER);
                feedServo.setPower(-Math.signum(CR_SERVO_FEED_POWER) * Math.abs(CR_SERVO_UNJAM_POWER));
                if (msInState() > UNJAM_MS) setState(State.WAIT_READY); // then push again
                break;

            case RECOVERING:
                feedHold();
                current.minTps = Math.min(current.minTps, flywheel.getRawTps());
                if (readyForNextBall()) {
                    current.recoveryMs = msInState();
                    shots.add(current);
                    current = null;
                    if (ballsRemaining > 0) startNextBall();
                    else endBurst();
                }
                break;
        }
    }

    /** First ball: the full READY check. Later balls and re-pushes: the looser rapid-fire band. */
    private boolean readyForBall() {
        return (ballInBurst == 1 && attempt == 0) ? flywheel.isReady() : readyForNextBall();
    }

    private boolean readyForNextBall() {
        return BURST_TOLERANCE_TPS > 0 ? flywheel.isWithin(BURST_TOLERANCE_TPS) : flywheel.isReady();
    }

    /**
     * Has a ball gone through? Compares the raw encoder to the TARGET (the controller holds the
     * wheel there; one reading at feed time can sit anywhere in the ready band). A ball = two
     * readings in a row more than SHOT_DIP_TPS low, or one reading 1.5x that low (with a strong
     * kP the wheel recovers within 2-3 loops, so a short dip can give only one low reading).
     */
    private boolean dipSeen() {
        double raw = flywheel.getRawTps(), drop = current.targetTps - raw;
        current.minTps = Math.min(current.minTps, raw);
        lowSamples = drop > SHOT_DIP_TPS ? lowSamples + 1 : 0;
        return lowSamples >= 2 || drop > 1.5 * SHOT_DIP_TPS;
    }

    private void shotLeft() {
        feedHold(); // ball is in the wheel; the next one waits its turn
        if (CLOSE_GATE_BETWEEN_BALLS) gate.setPosition(GATE_CLOSED);
        current.feedAttempts = attempt + 1;
        current.feedMs = (System.nanoTime() - ballStartNanos) / 1e6;
        if (attempt == 0) firstTryBalls++;
        ballsRemaining--;
        setState(State.RECOVERING);
    }

    /** No shot within FEED_ATTEMPT_MS: decide between retry, out of balls, and stuck. */
    private void handleNoShot() {
        double amps = ampsN > 0 ? ampsSum / ampsN : 0;
        Boolean ballThere = ballAtHandoff();
        int fed = ballInBurst - 1, asked = ballInBurst - 1 + ballsRemaining;
        if (Boolean.FALSE.equals(ballThere)) { // sensor says nothing is there
            lastFeedProblem = f("Out of balls: fed %d of %d.", fed, asked);
            current = null;
            endBurst();
            return;
        }
        if (attempt < FEED_RETRIES) {
            attempt++;
            totalRetries++;
            setState(State.UNJAM);
            return;
        }
        // Gave up on this ball.
        String why;
        if (Boolean.TRUE.equals(ballThere)) why = "STUCK: a ball is at the handoff but the feed servo can't push it in (slipping or not enough push).";
        else if (amps > INTAKE_STUCK_AMPS) why = f("JAMMED: intake motor pulling %.1f A but no ball reached the wheel.", amps);
        else why = f("MISFEED: ball %d of %d never reached the wheel. If %d were loaded, the intake or feed servo is slipping on it or it's stuck. (If fewer were loaded, lower BALLS_PER_BURST.)",
                ballInBurst, asked, asked);
        lastFeedProblem = f("%s Fed %d of %d; tried the last one %d times.", why, fed, asked, attempt + 1);
        current.feedAttempts = attempt + 1;
        current.feedMs = (System.nanoTime() - ballStartNanos) / 1e6;
        current.result = "not fed";
        feedFailures.add(current);
        current = null;
        endBurst();
    }

    /** true/false from the handoff sensor, or null if there isn't one. */
    public Boolean ballAtHandoff() {
        if (handoff == null) return null;
        return handoff.getDistance(DistanceUnit.MM) < HANDOFF_BALL_MM;
    }

    private void sampleIntakeAmps() {
        long now = System.nanoTime();
        if (now - lastAmpsNanos > 100_000_000L) { // current is a slow read; 10x/second is plenty
            lastAmpsNanos = now;
            intakeAmps = intake.getCurrent(CurrentUnit.AMPS);
            ampsSum += intakeAmps;
            ampsN++;
        }
    }

    private void feedOn() {
        intake.setPower(INTAKE_FEED_POWER);
        feedServo.setPower(CR_SERVO_FEED_POWER);
    }

    private void feedHold() {
        intake.setPower(INTAKE_HOLD_POWER);
        feedServo.setPower(CR_SERVO_HOLD_POWER);
    }

    private void feedOff() {
        intake.setPower(0);
        feedServo.setPower(0);
    }

    private void startNextBall() {
        ballInBurst++;
        attempt = 0;
        ballStartNanos = System.nanoTime();
        current = new ShotRecord();
        current.burst = burstCount;
        current.index = ballInBurst;
        current.targetTps = flywheel.getTargetTps();
        setState(State.WAIT_READY);
    }

    private void endBurst() {
        feedOff();
        gate.setPosition(GATE_CLOSED);
        ballsRemaining = 0;
        setState(State.SPINNING); // keep the wheel spinning for the next burst
    }


    private void setState(State s) { state = s; stateStartNanos = System.nanoTime(); }
    private double msInState() { return (System.nanoTime() - stateStartNanos) / 1e6; }
    private static String f(String fmt, Object... a) { return String.format(Locale.US, fmt, a); }

    public boolean isBusy() {
        return state == State.WAIT_READY || state == State.FEEDING || state == State.UNJAM || state == State.RECOVERING;
    }
    public State getState() { return state; }
    /** Balls that were shot (a speed dip was seen). */
    public List<ShotRecord> getShots() { return shots; }
    /** Balls the feed gave up on. */
    public List<ShotRecord> getFeedFailures() { return feedFailures; }
    /** Why the last burst ended early, or null. Show it to the driver. */
    public String getLastFeedProblem() { return lastFeedProblem; }
    public int getTotalRetries() { return totalRetries; }
    /** Fraction of shot balls that went in on the first push (feed reliability). */
    public double getFirstTryRate() { return shots.isEmpty() ? Double.NaN : (double) firstTryBalls / shots.size(); }
    /** Intake motor current while pushing a ball (it's transfer stage 1). */
    public double getIntakeAmps() { return intakeAmps; }
}
