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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Config.FlywheelConfig;
import org.firstinspires.ftc.teamcode.Config.ShotResults;
import org.firstinspires.ftc.teamcode.Services.FlywheelController;
import org.firstinspires.ftc.teamcode.Services.LoggingService;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;

// Teleop for tuning the shooter.
//
// Instead of guessing transfer timings, the transfer only runs when the flywheel
// is up to speed. When a ball hits the flywheel, the speed drops. We see that drop,
// stop the transfer, wait for the flywheel to get back to speed, then feed the
// next ball. That way every ball leaves at the same speed.
//
// SPEED FINDER: after every volley, tell the robot where each ball went and it
// picks the next speed for you. It starts with big changes and makes them
// smaller each time it switches between too slow and too fast. When enough
// volleys in a row are good, it saves the distance and speed.
//
// Gamepad 2:
//   Y            shoot all the balls
//   X            stop shooting / close gate
//   B            switch between PID and state space
//   A            flywheel on / off
//   dpad up      target speed up
//   dpad down    target speed down
//   dpad right   distance +5 inches (measure it with a tape!)
//   dpad left    distance -5 inches
//   right trigger  intake in
//   left trigger   intake stop
//   left bumper    intake reverse
//   right stick x  turret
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
// Saved speeds are added to /sdcard/FIRST/settings/shooter_speeds.txt
// Gamepad 1: drive
//
// In FTC Dashboard, graph "target", "velocity" and "volts x100".
@Config
@TeleOp(name = "FlywheelShotTuner", group = "TeleOp")
public class FlywheelShotTuner extends LinearOpMode {

    // ----- Shooter settings (change these in Dashboard) -----
    // Old speeds were about 1150. The new 24:16 belt spins the flywheel 1.5x faster,
    // so start around 2/3 of that.
    public static double TARGET_TPS = 800;
    public static double TPS_STEP = 25;
    public static double MAX_TPS = 2600;

    public static int BALLS_PER_VOLLEY = 4;

    // true = stop the transfer after each shot until the flywheel is back to speed
    // false = keep the transfer running the whole time (like the old code)
    public static boolean PAUSE_BETWEEN_SHOTS = true;

    // We count a shot when the speed drops this far below the target
    public static double SHOT_DROP_TPS = 60;

    // If no shot happens for this many seconds, the robot is probably empty
    public static double FEED_TIMEOUT_S = 1.5;

    public static double TRANSFER_FEED_POWER = 1.0;
    public static double CONT_SERVO_FEED_POWER = 1.0;
    public static double INTAKE_WHILE_SHOOTING = 0.9;

    public static double GATE_CLOSED = 0.11;
    public static double GATE_OPEN = 0.35;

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

    // ----- Shooting steps -----
    // NOT_SHOOTING  - normal driving and intaking
    // SPINNING_UP   - gate open, waiting for the flywheel to be ready
    // FEEDING       - transfer on, waiting for a ball to hit the flywheel
    // RECOVERING    - a ball just shot, waiting for the flywheel to get back to speed
    private enum ShootStep { NOT_SHOOTING, SPINNING_UP, FEEDING, RECOVERING }

    private ShootStep shootStep = ShootStep.NOT_SHOOTING;
    private ElapsedTime stepTimer = new ElapsedTime();

    private Follower follower;
    private LoggingService logger = LoggingService.getInstance();
    private FlywheelController flywheel;

  //  private DcMotorEx turretMotor;
    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;
    private Servo gateServo;
    private CRServo contServo;

    private boolean flywheelOn = true;
    private double intakePower = 0;
    private double transferPower = 0;

    // Info about each shot so we can show it on the screen
    private int shotsFired = 0;
    private double speedBeforeShot = 0;
    private double lowestSpeed = 0;
    private double[] shotSpeed = new double[10];
    private double[] shotLowestSpeed = new double[10];
    private double[] shotRecoverTime = new double[10];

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

    @Override
    public void runOpMode() {
        Telemetry dashTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);

        // This sets up both flywheel motors (names are in FlywheelConfig)
        flywheel = new FlywheelController(hardwareMap);

    //    turretMotor = hardwareMap.get(DcMotorEx.class, "turretMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        contServo = hardwareMap.get(CRServo.class, "contServo");

        // Brake so the spikes stop right away when we pause between shots
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        contServo.setDirection(CRServo.Direction.REVERSE);
        gateServo.setPosition(GATE_CLOSED);

        dashTelemetry.addLine("FlywheelShotTuner ready");
        dashTelemetry.addLine("Y = shoot, X = stop, B = switch PID / state space");
        dashTelemetry.update();

        finderStep = FINDER_START_STEP_TPS;

        waitForStart();

        logger.init(this, follower::pose, () -> flywheel.getMeasuredTps());

        while (opModeIsActive()) {
            follower.update();
            follower.manual(-gamepad1.right_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

            checkButtons();

            if (flywheelOn) {
                flywheel.setTargetTps(Math.min(TARGET_TPS, MAX_TPS));
            } else {
                flywheel.setTargetTps(0);
            }
            flywheel.update();

            runShooter();

         //   turretMotor.setPower(gamepad2.right_stick_x);

            showTelemetry(dashTelemetry);
            logger.record();
        }

        logger.stop();
        flywheel.stop();
        intakeMotor.setPower(0);
        transferMotor.setPower(0);
        contServo.setPower(0);
     //   turretMotor.setPower(0);
    }

    private void checkButtons() {
        // After a volley, the buttons are used to answer how it went
        if (waitingForAnswer) {
            if (gamepad2.aWasPressed()) {
                submitResults();
            } else if (gamepad2.xWasPressed()) {
                // Skip this volley
                waitingForAnswer = false;
                clearResults();
                finderMessage = "Skipped that volley";
            }
            return;
        }

        if (gamepad2.dpadRightWasPressed()) {
            DISTANCE_IN = DISTANCE_IN + DISTANCE_STEP_IN;
        }
        if (gamepad2.dpadLeftWasPressed()) {
            DISTANCE_IN = DISTANCE_IN - DISTANCE_STEP_IN;
        }

        if (gamepad2.dpadUpWasPressed()) {
            TARGET_TPS = TARGET_TPS + TPS_STEP;
        }
        if (gamepad2.dpadDownWasPressed()) {
            TARGET_TPS = TARGET_TPS - TPS_STEP;
        }
        if (TARGET_TPS > MAX_TPS) {
            TARGET_TPS = MAX_TPS;
        }
        if (TARGET_TPS < 0) {
            TARGET_TPS = 0;
        }

        if (gamepad2.bWasPressed()) {
            FlywheelConfig.USE_STATE_SPACE = !FlywheelConfig.USE_STATE_SPACE;
        }
        if (gamepad2.aWasPressed()) {
            flywheelOn = !flywheelOn;
        }

        // Intake buttons only work when we are not shooting
        if (shootStep == ShootStep.NOT_SHOOTING) {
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
            if (shootStep == ShootStep.NOT_SHOOTING && flywheelOn) {
                startShooting();
            }
        }
        if (gamepad2.xWasPressed()) {
            stopShooting();
        }
    }

    private void startShooting() {
        shotsFired = 0;
        goToStep(ShootStep.SPINNING_UP);
    }

    private void stopShooting() {
        // If we stopped while recovering, still save that shot
        if (shootStep == ShootStep.RECOVERING) {
            saveShot(-1);
        }
        transferPower = 0;
        goToStep(ShootStep.NOT_SHOOTING);
    }

    // Called when all the balls are shot (not when X is pressed)
    private void volleyDone() {
        stopShooting();
        if (shotsFired > 0) {
            waitingForAnswer = true;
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
        for (int i = 0; i < shotsFired && i < results.length; i++) {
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
    }

    private void goToStep(ShootStep newStep) {
        shootStep = newStep;
        stepTimer.reset();
    }

    private void runShooter() {
        double speed = flywheel.getVelocityTps();
        double target = flywheel.getTargetTps();

        if (shootStep == ShootStep.NOT_SHOOTING) {
            gateServo.setPosition(GATE_CLOSED);
            contServo.setPower(0);
            intakeMotor.setPower(intakePower);
            transferMotor.setPower(transferPower);
            return;
        }

        // Everything below is for when we are shooting
        gateServo.setPosition(GATE_OPEN);
        intakeMotor.setPower(INTAKE_WHILE_SHOOTING);

        if (shootStep == ShootStep.SPINNING_UP) {
            feeders(false);

            if (flywheel.isReady()) {
                goToStep(ShootStep.FEEDING);
            }
        }

        else if (shootStep == ShootStep.FEEDING) {
            feeders(true);

            if (speed < target - SHOT_DROP_TPS) {
                // The speed dropped, so a ball just hit the flywheel
                shotsFired = shotsFired + 1;
                lowestSpeed = speed;
                goToStep(ShootStep.RECOVERING);
            } else {
                // Remember the speed right before the shot
                speedBeforeShot = speed;

                if (stepTimer.seconds() > FEED_TIMEOUT_S) {
                    // No ball came, the robot is empty
                    volleyDone();
                }
            }
        }

        else if (shootStep == ShootStep.RECOVERING) {
            if (PAUSE_BETWEEN_SHOTS) {
                feeders(false);
            } else {
                feeders(true);
            }

            if (speed < lowestSpeed) {
                lowestSpeed = speed;
            }

            if (flywheel.isReady()) {
                saveShot(stepTimer.milliseconds());

                if (shotsFired >= BALLS_PER_VOLLEY) {
                    volleyDone();
                } else {
                    goToStep(ShootStep.FEEDING);
                }
            }
        }
    }

    private void feeders(boolean on) {
        if (on) {
            transferMotor.setPower(TRANSFER_FEED_POWER);
            contServo.setPower(CONT_SERVO_FEED_POWER);
        } else {
            transferMotor.setPower(0);
            contServo.setPower(0);
        }
    }

    private void saveShot(double recoverTimeMs) {
        int i = shotsFired - 1;
        if (i < 0 || i >= shotSpeed.length) {
            return;
        }
        shotSpeed[i] = speedBeforeShot;
        shotLowestSpeed[i] = lowestSpeed;
        shotRecoverTime[i] = recoverTimeMs;
    }

    private void showTelemetry(Telemetry dashTelemetry) {
        // Graph in Dashboard
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("target", flywheel.getTargetTps());
        packet.put("velocity", flywheel.getVelocityTps());
        packet.put("raw velocity", flywheel.getMeasuredTps());
        packet.put("volts x100", flywheel.getAppliedVolts() * 100);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        if (FlywheelConfig.USE_STATE_SPACE) {
            dashTelemetry.addData("Controller", "STATE SPACE");
            dashTelemetry.addData("LQR gain", "%.4f", flywheel.getLqrGain());
        } else {
            dashTelemetry.addData("Controller", "PID");
        }
        dashTelemetry.addData("Target", "%.0f tps", flywheel.getTargetTps());
        dashTelemetry.addData("Speed", "%.0f tps", flywheel.getVelocityTps());
        dashTelemetry.addData("Error", "%.0f tps", flywheel.getErrorTps());
        dashTelemetry.addData("Volts", "%.2f", flywheel.getAppliedVolts());
        dashTelemetry.addData("Battery", "%.2f", flywheel.getBatteryVolts());
        dashTelemetry.addData("Ready", flywheel.isReady());
        dashTelemetry.addData("Step", shootStep);
        dashTelemetry.addData("Shots", shotsFired);

        if (waitingForAnswer) {
            dashTelemetry.addLine("");
            dashTelemetry.addLine("WHERE DID EACH BALL GO?");
            dashTelemetry.addLine("Pick them in Dashboard -> ShotResults");
            dashTelemetry.addLine("Then A = send   X = skip");
            dashTelemetry.addLine("");
        }

        dashTelemetry.addLine("--- Speed finder ---");
        dashTelemetry.addData("Distance", "%.0f in (dpad left/right)", DISTANCE_IN);
        dashTelemetry.addData("Next change", "%.0f tps", finderStep);
        dashTelemetry.addData("Good volleys in a row", "%d of %d", inInARow, IN_ANSWERS_TO_SAVE);
        dashTelemetry.addLine(finderMessage);
        for (int i = 0; i < savedCount; i++) {
            dashTelemetry.addData("Saved", "%.0f in -> %.0f tps", savedDistance[i], savedTps[i]);
        }

        dashTelemetry.addLine("--- Last volley ---");
        for (int i = 0; i < shotsFired && i < shotSpeed.length; i++) {
            dashTelemetry.addData("Ball " + (i + 1),
                    "shot at %.0f, dropped to %.0f, back in %.0f ms",
                    shotSpeed[i], shotLowestSpeed[i], shotRecoverTime[i]);
        }
        dashTelemetry.update();
    }
}
