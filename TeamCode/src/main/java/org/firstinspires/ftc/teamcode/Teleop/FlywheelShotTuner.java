package org.firstinspires.ftc.teamcode.Teleop;

import static org.firstinspires.ftc.teamcode.Config.FlywheelConfig.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Config.FlywheelConfig;
import org.firstinspires.ftc.teamcode.Config.ShotResults;
import org.firstinspires.ftc.teamcode.Config.TunedValues;
import org.firstinspires.ftc.teamcode.Services.FlywheelController;
import org.firstinspires.ftc.teamcode.Services.ShooterController;
import org.firstinspires.ftc.teamcode.Services.ShooterTrace;
import org.firstinspires.ftc.teamcode.Services.ShotRecord;
import org.firstinspires.ftc.teamcode.Services.StateSpaceVelocityController;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.io.FileWriter;
import java.util.List;
import java.util.Locale;

// Teleop for tuning the shooter. Run "Flywheel Auto Tune (2 motors)" first and copy its numbers
// into FlywheelConfig; this OpMode uses whatever is in FlywheelConfig.
//
// Shooting is done by ShooterController: each ball is fed only when the flywheel is at speed,
// the transfer stops the moment the ball's speed dip is seen, and the next ball goes as soon as
// the wheel is back up. If a ball doesn't go in, it backs up and pushes again, and says why if
// it gives up. Every setting is in Config/FlywheelConfig.
//
// SPEED FINDER: after every volley, tell the robot where each ball went and it picks the next
// speed for you. It starts with big changes and makes them smaller each time it switches
// between too slow and too fast. When enough volleys in a row are good, it saves the distance
// and speed.
//
// Gamepad 2:
//   Y              shoot BALLS_PER_BURST balls (FlywheelConfig)
//   X              stop shooting / close gate
//   B              switch between PID and state space
//   A              flywheel on / off
//   right bumper   clear a flywheel fault (after fixing the problem)
//   dpad up/down   target speed up / down
//   dpad right     distance +5 inches (measure it with a tape!)
//   dpad left      distance -5 inches
//   right trigger  intake in
//   left trigger   intake stop
//   left bumper    intake reverse
//
// After a volley:
//   1. In FTC Dashboard, open "ShotResults" and pick UNDER, IN or OVER for each ball
//   2. Press A on gamepad 2 to send them (they clear themselves after)
//   Press X on gamepad 2 to skip that volley instead.
//
// How the robot decides (in this order):
//   more than half IN        -> good volley, speed stays the same
//   more UNDER than OVER     -> speed up
//   more OVER than UNDER     -> slow down
//   even, and half IN        -> good volley
//   even, but less than half IN -> speed is about right but the balls are
//                                  spread out, so the speed stays the same
//
// Saved:
//   /sdcard/FIRST/settings/shooter_speeds.txt                distance -> speed, each time one is saved
//   /sdcard/FIRST/shooter_logs/shots_<time>.csv              one row per ball, with under/in/over
//   /sdcard/FIRST/shooter_logs/trace_tuner_<date-time>.csv   one row per loop, for debugging
// Gamepad 1: drive
//
// In FTC Dashboard, graph "target", "velocity", "raw velocity" and "volts x100".
@Config
@TeleOp(name = "FlywheelShotTuner", group = "TeleOp")
public class FlywheelShotTuner extends LinearOpMode {

    public static double TPS_STEP = 25;

    // ----- Speed finder settings -----
    // How far the robot is from the goal right now (measure with a tape)
    public static double DISTANCE_IN = 70;
    public static double DISTANCE_STEP_IN = 5;
    // First speed change after an answer. It gets cut in half each time you
    // switch between undershot and overshot.
    public static double FINDER_START_STEP_TPS = 60;
    public static double FINDER_SMALLEST_STEP_TPS = 10;
    // How many good volleys in a row before the speed gets saved
    public static int IN_ANSWERS_TO_SAVE = 2;

    private Follower follower;
    private ShooterController shooter;
    private FlywheelController flywheel;
    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;

    private boolean flywheelOn = true;
    private double intakePower = 0;
    private double transferPower = 0;

    // The volley being fired / waiting for an answer
    private boolean wasBusy = false;
    private int volleyFirstShot = 0;  // index into shooter.getShots() where this volley starts
    private int volleyShots = 0;

    // Speed finder
    private enum Answer { NONE, UNDERSHOT, OVERSHOT, IN, MIXED }
    private boolean waitingForAnswer = false;
    private Answer lastAnswer = Answer.NONE;
    private double finderStep = 60;
    private int inInARow = 0;
    private String finderMessage = "";
    private double[] savedDistance = new double[30];
    private double[] savedTps = new double[30];
    private int savedCount = 0;

    // Logs
    private ShooterTrace trace;
    private File shotsFile;
    private boolean shotsChanged = false;
    private int shotsTraced = 0, failuresSaved = 0;
    private String lastFault = null, lastFeedProblem = null;

    @Override
    public void runOpMode() {
        Telemetry dashTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);

        // Flywheel (both motors), transfer, contServo and gate. Names are in FlywheelConfig.
        shooter = new ShooterController(hardwareMap);
        flywheel = shooter.flywheel;
        transferMotor = hardwareMap.get(DcMotorEx.class, TRANSFER_MOTOR);
        intakeMotor = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR);

        dashTelemetry.addLine("FlywheelShotTuner ready");
        dashTelemetry.addLine("Y = shoot, X = stop, B = switch PID / state space");
        dashTelemetry.addData("Saved tuning", TunedValues.getStatus());
        if (kV == 0) dashTelemetry.addLine("WARNING: kV is 0. Run 'Flywheel Auto Tune (2 motors)' and put its numbers in FlywheelConfig.");
        dashTelemetry.update();

        finderStep = FINDER_START_STEP_TPS;

        waitForStart();

        trace = new ShooterTrace("tuner");
        trace.mark("START");
        shotsFile = new File(TunedValues.DIR, "shots_" + System.currentTimeMillis() + ".csv");

        try {
            while (opModeIsActive()) {
                follower.update();
                follower.manual(-gamepad1.right_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

                checkButtons();

                if (flywheelOn) {
                    shooter.spinUp(Math.min(TARGET_TPS, MAX_TPS));
                }

                // Intake. While a volley is firing the shooter owns the transfer.
                if (shooter.isBusy()) {
                    intakeMotor.setPower(INTAKE_WHILE_SHOOTING);
                } else {
                    intakeMotor.setPower(intakePower);
                    transferMotor.setPower(transferPower);
                }

                shooter.update();
                checkVolleyDone();
                checkMotorPair();
                traceAndSave();

                showTelemetry(dashTelemetry);
            }
        } finally {
            shooter.stop();
            intakeMotor.setPower(0);
            transferMotor.setPower(0);
            trace.mark("STOP");
            trace.log("stopped", shooter);
            trace.close();
            saveShots();
        }
    }

    private void checkButtons() {
        if (gamepad2.rightBumperWasPressed() && flywheel.getFault() != null) {
            trace.mark("clear fault");
            flywheel.clearFault();
        }

        // After a volley, the buttons are used to answer how it went
        if (waitingForAnswer) {
            if (gamepad2.aWasPressed()) {
                submitResults();
            } else if (gamepad2.xWasPressed()) {
                // Skip this volley
                waitingForAnswer = false;
                clearResults();
                finderMessage = "Skipped that volley";
                trace.mark("volley skipped");
            }
            return;
        }

        if (gamepad2.dpadRightWasPressed()) {
            DISTANCE_IN = DISTANCE_IN + DISTANCE_STEP_IN;
            trace.mark("distance " + DISTANCE_IN);
        }
        if (gamepad2.dpadLeftWasPressed()) {
            DISTANCE_IN = DISTANCE_IN - DISTANCE_STEP_IN;
            trace.mark("distance " + DISTANCE_IN);
        }

        if (gamepad2.dpadUpWasPressed()) {
            TARGET_TPS = TARGET_TPS + TPS_STEP;
            trace.mark("target " + TARGET_TPS);
        }
        if (gamepad2.dpadDownWasPressed()) {
            TARGET_TPS = TARGET_TPS - TPS_STEP;
            trace.mark("target " + TARGET_TPS);
        }
        if (TARGET_TPS > MAX_TPS) {
            TARGET_TPS = MAX_TPS;
        }
        if (TARGET_TPS < 0) {
            TARGET_TPS = 0;
        }

        if (gamepad2.bWasPressed()) {
            FlywheelConfig.USE_STATE_SPACE = !FlywheelConfig.USE_STATE_SPACE;
            trace.mark(USE_STATE_SPACE ? "state space ON" : "state space OFF");
        }
        if (gamepad2.aWasPressed()) {
            flywheelOn = !flywheelOn;
            if (!flywheelOn) shooter.stop();
            trace.mark(flywheelOn ? "flywheel on" : "flywheel off");
        }

        // Intake buttons only work when we are not shooting
        if (!shooter.isBusy()) {
            if (gamepad2.rightTriggerWasPressed()) {
                intakePower = 0.9;
                transferPower = 0.7;
            }
            if (gamepad2.leftTriggerWasPressed()) {
                intakePower = 0;
                transferPower = 0.7;
            }
            if (gamepad2.leftBumperWasPressed()) {
                intakePower = -0.9;
                transferPower = -0.7;
            }
        }

        if (gamepad2.yWasPressed()) {
            if (!shooter.isBusy() && flywheelOn) {
                volleyFirstShot = shooter.getShots().size();
                shooter.fire(BALLS_PER_BURST);
                trace.mark("Y: fire " + BALLS_PER_BURST);
            }
        }
        if (gamepad2.xWasPressed() && shooter.isBusy()) {
            shooter.cancelBurst();
            trace.mark("X: stop shooting");
        }
    }

    // When a volley ends (all balls shot, X pressed, or the feed gave up), ask how it went
    private void checkVolleyDone() {
        boolean busy = shooter.isBusy();
        if (wasBusy && !busy) {
            volleyShots = shooter.getShots().size() - volleyFirstShot;
            if (volleyShots > 0) {
                waitingForAnswer = true;
            }
        }
        wasBusy = busy;
    }

    // Two motors geared together reading opposite ways = fighting through the gears: shut it down
    private void checkMotorPair() {
        if (flywheel.hasSecondMotor() && flywheel.getMotor1Tps() * flywheel.getMotor2Tps() < 0
                && flywheel.checkMotorPair() != null) {
            shooter.stop();
            flywheelOn = false;
            trace.mark("MOTORS FIGHTING, stopped: " + flywheel.checkMotorPair());
        }
    }

    // ---------------- Speed finder ----------------

    // Reads the dropdowns from Dashboard and decides what to do
    private void submitResults() {
        ShotResults.Result[] results = {
                ShotResults.BALL_1,
                ShotResults.BALL_2,
                ShotResults.BALL_3,
                ShotResults.BALL_4
        };

        int under = 0;
        int in = 0;
        int over = 0;
        for (int i = 0; i < volleyShots && i < results.length; i++) {
            if (results[i] == ShotResults.Result.UNDER) {
                under = under + 1;
            }
            if (results[i] == ShotResults.Result.IN) {
                in = in + 1;
            }
            if (results[i] == ShotResults.Result.OVER) {
                over = over + 1;
            }
        }

        int total = under + in + over;
        if (total == 0) {
            finderMessage = "Pick UNDER / IN / OVER in Dashboard first, then press A";
            return;
        }

        // Put the answers in the shot log too, next to each ball's speed data
        List<ShotRecord> shots = shooter.getShots();
        for (int i = 0; i < volleyShots && i < results.length; i++) {
            int j = volleyFirstShot + i;
            if (j < shots.size() && results[i] != ShotResults.Result.NOT_SET) {
                shots.get(j).result = results[i].name().toLowerCase(Locale.US);
            }
        }
        shotsChanged = true;

        String counts = under + " under, " + in + " in, " + over + " over";

        if (in * 2 > total) {
            // More than half went in
            finderMessage = counts + " -> good volley!";
            answer(Answer.IN);
        } else if (under > over) {
            answer(Answer.UNDERSHOT);
            finderMessage = counts + " -> speeding up to " + Math.round(TARGET_TPS);
        } else if (over > under) {
            answer(Answer.OVERSHOT);
            finderMessage = counts + " -> slowing down to " + Math.round(TARGET_TPS);
        } else if (in * 2 == total) {
            // Exactly half in, and the misses are even short and long
            finderMessage = counts + " -> good volley!";
            answer(Answer.IN);
        } else {
            answer(Answer.MIXED);
            finderMessage = counts + " -> speed is about right but shots are spread out. Speed stays the same.";
        }
        trace.mark("answer: " + finderMessage);

        clearResults();
    }

    // Sets all the dropdowns back to NOT_SET
    private void clearResults() {
        ShotResults.BALL_1 = ShotResults.Result.NOT_SET;
        ShotResults.BALL_2 = ShotResults.Result.NOT_SET;
        ShotResults.BALL_3 = ShotResults.Result.NOT_SET;
        ShotResults.BALL_4 = ShotResults.Result.NOT_SET;
        // Tell Dashboard to show the cleared values
        FtcDashboard.getInstance().updateConfig();
    }

    private void answer(Answer newAnswer) {
        waitingForAnswer = false;

        if (newAnswer == Answer.MIXED) {
            // Don't change the speed, but this doesn't count as a good volley
            inInARow = 0;
            return;
        }

        if (newAnswer == Answer.IN) {
            inInARow = inInARow + 1;
            if (inInARow >= IN_ANSWERS_TO_SAVE) {
                saveSpeed();
                finderMessage = "SAVED " + Math.round(DISTANCE_IN) + " in -> " + Math.round(TARGET_TPS) + " tps. Move to the next distance!";
                // Get ready for the next distance
                inInARow = 0;
                finderStep = FINDER_START_STEP_TPS;
                lastAnswer = Answer.NONE;
                return;
            }
            lastAnswer = newAnswer;
            return;
        }

        inInARow = 0;

        // Switched between undershot and overshot, so we went past the right speed.
        // Make the steps smaller to close in on it.
        if (newAnswer == Answer.UNDERSHOT && lastAnswer == Answer.OVERSHOT) {
            finderStep = finderStep / 2;
        }
        if (newAnswer == Answer.OVERSHOT && lastAnswer == Answer.UNDERSHOT) {
            finderStep = finderStep / 2;
        }
        if (finderStep < FINDER_SMALLEST_STEP_TPS) {
            finderStep = FINDER_SMALLEST_STEP_TPS;
        }

        if (newAnswer == Answer.UNDERSHOT) {
            TARGET_TPS = TARGET_TPS + finderStep;
        } else {
            TARGET_TPS = TARGET_TPS - finderStep;
        }

        lastAnswer = newAnswer;
    }

    private void saveSpeed() {
        // If this distance was already saved, replace it
        boolean replaced = false;
        for (int i = 0; i < savedCount; i++) {
            if (savedDistance[i] == DISTANCE_IN) {
                savedTps[i] = TARGET_TPS;
                replaced = true;
            }
        }
        if (!replaced && savedCount < savedDistance.length) {
            savedDistance[savedCount] = DISTANCE_IN;
            savedTps[savedCount] = TARGET_TPS;
            savedCount = savedCount + 1;
        }

        // Add a line to the file on the robot so nothing gets lost
        File file = AppUtil.getInstance().getSettingsFile("shooter_speeds.txt");
        String oldText = "";
        if (file.exists()) {
            oldText = ReadWriteFile.readFile(file);
        }
        String newLine = "distance " + DISTANCE_IN + " in, speed " + TARGET_TPS + " tps\n";
        ReadWriteFile.writeFile(file, oldText + newLine);
        trace.mark("saved speed: " + newLine.trim());
    }

    // ---------------- Logs ----------------

    // Trace row, events for things that changed, and the shots file whenever it changed
    private void traceAndSave() {
        String fault = flywheel.getFault();
        if (fault != null && !fault.equals(lastFault)) trace.mark("FAULT: " + fault);
        lastFault = fault;
        String feed = shooter.getLastFeedProblem();
        if (feed != null && !feed.equals(lastFeedProblem)) trace.mark("FEED: " + feed);
        lastFeedProblem = feed;
        List<ShotRecord> shots = shooter.getShots();
        while (shotsTraced < shots.size()) {
            ShotRecord s = shots.get(shotsTraced++);
            trace.mark("shot " + s.burst + "." + s.index);
            shotsChanged = true;
        }
        if (failuresSaved != shooter.getFeedFailures().size()) {
            failuresSaved = shooter.getFeedFailures().size();
            shotsChanged = true;
        }
        String stage = shooter.isBusy() ? "firing" : waitingForAnswer ? "waiting for answer" : flywheelOn ? "spinning" : "off";
        trace.log(stage, shooter);
        if (shotsChanged) {
            saveShots();
            shotsChanged = false;
        }
    }

    private void saveShots() {
        if (shotsFile == null) return;
        try {
            new File(TunedValues.DIR).mkdirs();
            try (FileWriter w = new FileWriter(shotsFile)) {
                w.write(ShotRecord.csvHeader() + ",distance_in\n");
                for (ShotRecord s : shooter.getShots()) w.write(s.toCsv() + "," + DISTANCE_IN + "\n");
                for (ShotRecord s : shooter.getFeedFailures()) w.write(s.toCsv() + "," + DISTANCE_IN + "\n"); // result = "not fed"
            }
        } catch (Exception ignored) { }
    }

    // ---------------- Screen ----------------

    private void showTelemetry(Telemetry dashTelemetry) {
        // Graph in Dashboard
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("target", flywheel.getTargetTps());
        packet.put("velocity", flywheel.getTps());
        packet.put("raw velocity", flywheel.getRawTps());
        packet.put("volts x100", flywheel.getAppliedVolts() * 100);
        if (flywheel.hasSecondMotor()) {
            packet.put("motor1 tps", flywheel.getMotor1Tps());
            packet.put("motor2 tps", flywheel.getMotor2Tps());
        }
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        if (flywheel.getFault() != null) {
            dashTelemetry.addLine("!! POWER CUT: " + flywheel.getFault() + "  (fix it, then right bumper)");
        } else if (flywheel.getPendingProblem() != null) {
            dashTelemetry.addLine("! " + flywheel.getPendingProblem());
        }
        String pair = flywheel.checkMotorPair();
        if (pair != null) dashTelemetry.addLine("!! " + pair);
        dashTelemetry.addData("Encoders", flywheel.getEncoderStatus());
        if (shooter.getLastFeedProblem() != null) dashTelemetry.addLine("!! FEED: " + shooter.getLastFeedProblem());

        if (FlywheelConfig.USE_STATE_SPACE) {
            dashTelemetry.addData("Controller", "STATE SPACE");
            if (flywheel.getController() instanceof StateSpaceVelocityController) {
                dashTelemetry.addData("LQR gain (compare to kP)", "%.5f",
                        ((StateSpaceVelocityController) flywheel.getController()).getLqrGain());
            }
        } else {
            dashTelemetry.addData("Controller", "PID (kP %.4f)", kP);
        }
        dashTelemetry.addData("Target", "%.0f tps", flywheel.getTargetTps());
        dashTelemetry.addData("Speed", "%.0f tps", flywheel.getTps());
        dashTelemetry.addData("Error", "%.0f tps", flywheel.getTargetTps() - flywheel.getTps());
        dashTelemetry.addData("Volts", "%.2f", flywheel.getAppliedVolts());
        dashTelemetry.addData("Battery", "%.2f", flywheel.getBatteryVolts());
        dashTelemetry.addData("Ready", flywheel.isReady());
        dashTelemetry.addData("Step", shooter.getState());
        dashTelemetry.addData("Loop", "%.1f ms", flywheel.getLoopMs());
        double firstTry = shooter.getFirstTryRate();
        dashTelemetry.addData("Feed", "%s first try, %d retries, %d gave up",
                Double.isNaN(firstTry) ? "-" : String.format(Locale.US, "%.0f%%", 100 * firstTry),
                shooter.getTotalRetries(), shooter.getFeedFailures().size());

        if (waitingForAnswer) {
            dashTelemetry.addLine("");
            dashTelemetry.addLine("WHERE DID EACH BALL GO? (" + volleyShots + " shot)");
            dashTelemetry.addLine("Pick them in Dashboard -> ShotResults");
            dashTelemetry.addLine("Then A = send   X = skip");
            dashTelemetry.addLine("");
        }

        dashTelemetry.addLine("--- Speed finder ---");
        dashTelemetry.addData("Distance", "%.0f in (dpad left/right)", DISTANCE_IN);
        dashTelemetry.addData("Next change", "%.0f tps", finderStep);
        dashTelemetry.addData("Good volleys in a row", "%d of %d", inInARow, IN_ANSWERS_TO_SAVE);
        if (!finderMessage.isEmpty()) dashTelemetry.addLine(finderMessage);
        for (int i = 0; i < savedCount; i++) {
            dashTelemetry.addData("Saved", "%.0f in -> %.0f tps", savedDistance[i], savedTps[i]);
        }

        // Last few balls: speed when fed, how far it dropped, how fast it came back
        List<ShotRecord> shots = shooter.getShots();
        for (int i = Math.max(0, shots.size() - 4); i < shots.size(); i++) {
            ShotRecord s = shots.get(i);
            dashTelemetry.addLine(String.format(Locale.US,
                    "#%d.%d  fed@%.0f  dip %.0f  recov %.0fms%s  %s",
                    s.burst, s.index, s.tpsAtFeed, s.targetTps - s.minTps, s.recoveryMs,
                    s.feedAttempts > 1 ? "  (" + s.feedAttempts + " pushes)" : "", s.result));
        }
        if (trace.getError() != null) dashTelemetry.addLine("! " + trace.getError());
        dashTelemetry.update();
    }
}
