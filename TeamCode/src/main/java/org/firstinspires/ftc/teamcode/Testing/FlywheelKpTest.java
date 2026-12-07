package org.firstinspires.ftc.teamcode.Testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Config.FlywheelConfig;
import org.firstinspires.ftc.teamcode.Services.FlywheelController;

// Tries a bunch of kP values by itself, then YOU pick the one to keep.
//
// Do FlywheelCharacterization first so kS, kV and kA are already right.
// No balls in the robot. Takes about 1 minute.
//
// For each kP, the flywheel holds LOW_TPS, then jumps up to HIGH_TPS.
// That jump is like getting back to speed after a shot. We measure:
//   Settle    - how long until it is at the target and stays there (smaller is better)
//   Overshoot - how far it goes past the target (smaller is better)
//   Wiggle    - how much it bounces around once it is there (smaller is better)
//
// The robot marks the one it thinks is best, but you get the final pick.
//
// Gamepad 1:
//   A          start the test (then later: pick the highlighted kP)
//   B          stop the test
//   dpad up    move up the list
//   dpad down  move down the list
@Config
@TeleOp(name = "FlywheelKpTest", group = "Testing")
public class FlywheelKpTest extends LinearOpMode {

    public static double[] KP_TO_TRY = {0.005, 0.01, 0.015, 0.02, 0.03, 0.04};
    public static int TRIES_EACH = 2;

    public static double LOW_TPS = 700;
    public static double HIGH_TPS = 900;

    // How long to sit at LOW_TPS before the jump
    public static double HOLD_LOW_S = 1.5;
    // How long to watch after the jump
    public static double WATCH_S = 1.5;

    // The robot won't pick a kP that overshoots or wiggles more than this
    public static double OVERSHOOT_LIMIT_TPS = 25;
    public static double WIGGLE_LIMIT_TPS = 10;

    private FlywheelController flywheel;
    private Telemetry dashTelemetry;

    @Override
    public void runOpMode() {
        dashTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        flywheel = new FlywheelController(hardwareMap);

        dashTelemetry.addLine("No balls in the robot!");
        dashTelemetry.addLine("Press START, then A on gamepad 1.");
        dashTelemetry.update();
        waitForStart();

        while (opModeIsActive() && !gamepad1.a) {
            dashTelemetry.addLine("Press A on gamepad 1 to begin. B stops at any time.");
            dashTelemetry.update();
        }

        // This test is for PID mode
        FlywheelConfig.USE_STATE_SPACE = false;
        double startingKp = FlywheelConfig.kP;

        int count = KP_TO_TRY.length;
        double[] settleTime = new double[count];
        double[] overshoot = new double[count];
        double[] wiggle = new double[count];
        boolean[] neverSettled = new boolean[count];

        // ---------------- Run the tests ----------------
        for (int i = 0; i < count; i++) {
            FlywheelConfig.kP = KP_TO_TRY[i];

            for (int t = 0; t < TRIES_EACH; t++) {
                // Sit at the low speed first
                flywheel.setTargetTps(LOW_TPS);
                ElapsedTime timer = new ElapsedTime();
                while (opModeIsActive() && !gamepad1.b && timer.seconds() < HOLD_LOW_S) {
                    flywheel.update();
                    showProgress(i, t);
                }

                // Jump up and watch what happens
                flywheel.setTargetTps(HIGH_TPS);
                timer.reset();
                double lastTimeOutside = 0;
                double highest = 0;
                double lowestAtEnd = 99999;
                double highestAtEnd = 0;

                while (opModeIsActive() && !gamepad1.b && timer.seconds() < WATCH_S) {
                    flywheel.update();
                    double speed = flywheel.getVelocityTps();
                    double now = timer.seconds();

                    // Remember the last time we were NOT close to the target
                    if (Math.abs(HIGH_TPS - speed) > FlywheelConfig.READY_TOL_TPS) {
                        lastTimeOutside = now;
                    }
                    if (speed > highest) {
                        highest = speed;
                    }
                    // Wiggle = how much it moves around in the last half second
                    if (now > WATCH_S - 0.5) {
                        if (speed < lowestAtEnd) {
                            lowestAtEnd = speed;
                        }
                        if (speed > highestAtEnd) {
                            highestAtEnd = speed;
                        }
                    }
                    showProgress(i, t);
                }

                if (!opModeIsActive() || gamepad1.b) {
                    flywheel.stop();
                    FlywheelConfig.kP = startingKp;
                    return;
                }

                // If it was still outside right at the end, it never settled
                if (lastTimeOutside > WATCH_S - 0.1) {
                    neverSettled[i] = true;
                }

                double thisOvershoot = highest - HIGH_TPS;
                if (thisOvershoot < 0) {
                    thisOvershoot = 0;
                }

                // Add up so we can average the tries
                settleTime[i] = settleTime[i] + lastTimeOutside;
                overshoot[i] = overshoot[i] + thisOvershoot;
                wiggle[i] = wiggle[i] + (highestAtEnd - lowestAtEnd) / 2;
            }

            settleTime[i] = settleTime[i] / TRIES_EACH;
            overshoot[i] = overshoot[i] / TRIES_EACH;
            wiggle[i] = wiggle[i] / TRIES_EACH;
        }

        flywheel.stop();

        // ---------------- Robot's pick ----------------
        // The fastest one that doesn't overshoot or wiggle too much
        int robotPick = -1;
        for (int i = 0; i < count; i++) {
            boolean ok = true;
            if (neverSettled[i]) {
                ok = false;
            }
            if (overshoot[i] > OVERSHOOT_LIMIT_TPS) {
                ok = false;
            }
            if (wiggle[i] > WIGGLE_LIMIT_TPS) {
                ok = false;
            }

            if (ok) {
                if (robotPick == -1 || settleTime[i] < settleTime[robotPick]) {
                    robotPick = i;
                }
            }
        }

        // ---------------- You pick ----------------
        int selected = 0;
        if (robotPick != -1) {
            selected = robotPick;
        }
        boolean picked = false;

        // Wait for A to be let go so it doesn't instantly pick
        while (opModeIsActive() && gamepad1.a) {
            idle();
        }
        // Clear old button presses from before the test
        gamepad1.aWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();

        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed() && selected > 0) {
                selected = selected - 1;
            }
            if (gamepad1.dpadDownWasPressed() && selected < count - 1) {
                selected = selected + 1;
            }
            if (gamepad1.aWasPressed()) {
                FlywheelConfig.kP = KP_TO_TRY[selected];
                picked = true;
            }

            dashTelemetry.addLine("DONE. dpad up/down to move, A to pick.");
            if (robotPick == -1) {
                dashTelemetry.addLine("Robot pick: none passed. Check kS/kV or try smaller kP values.");
            } else {
                dashTelemetry.addData("Robot pick", "kP = %.4f", KP_TO_TRY[robotPick]);
            }
            dashTelemetry.addLine("");
            dashTelemetry.addLine("   kP       settle   overshoot  wiggle");

            for (int i = 0; i < count; i++) {
                String arrow = "   ";
                if (i == selected) {
                    arrow = ">> ";
                }
                String note = "";
                if (i == robotPick) {
                    note = "  <- robot pick";
                }
                String settleText = String.format("%.2f s", settleTime[i]);
                if (neverSettled[i]) {
                    settleText = "never ";
                }
                dashTelemetry.addLine(arrow
                        + String.format("%.4f   %s   %.0f tps    %.0f tps", KP_TO_TRY[i], settleText, overshoot[i], wiggle[i])
                        + note);
            }

            dashTelemetry.addLine("");
            if (picked) {
                dashTelemetry.addData("You picked", "kP = %.4f", FlywheelConfig.kP);
                dashTelemetry.addLine("Now type this into kP in FlywheelConfig.java!");
            }
            dashTelemetry.update();
        }
    }

    private void showProgress(int kpIndex, int tryNumber) {
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("target", flywheel.getTargetTps());
        packet.put("velocity", flywheel.getVelocityTps());
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        dashTelemetry.addData("Testing kP", "%.4f  (%d of %d)", KP_TO_TRY[kpIndex], kpIndex + 1, KP_TO_TRY.length);
        dashTelemetry.addData("Try", "%d of %d", tryNumber + 1, TRIES_EACH);
        dashTelemetry.addData("Target", "%.0f", flywheel.getTargetTps());
        dashTelemetry.addData("Speed", "%.0f", flywheel.getVelocityTps());
        dashTelemetry.addLine("B = stop");
        dashTelemetry.update();
    }
}
