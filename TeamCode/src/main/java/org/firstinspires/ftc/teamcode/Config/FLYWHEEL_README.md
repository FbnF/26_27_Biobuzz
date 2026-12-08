# Flywheel / shooter

Where things are:

| File | What it is |
|---|---|
| `Config/FlywheelConfig.java` | **Every** flywheel and feed setting (Dashboard-editable) |
| `Config/TunedValues.java` | Saves/loads what Auto Tune measured, on the Control Hub |
| `Services/FlywheelController.java` | The two flywheel motors, one controller, health checks |
| `Services/ShooterController.java` | Flywheel + transfer + contServo + gate: shot spacing and misfeeds |
| `Services/FeedforwardVelocityController.java` | kS + kV + kP controller (the default) |
| `Services/StateSpaceVelocityController.java` | Optional Kalman + LQR controller |
| `Services/ShotRecord.java`, `Services/ShooterTrace.java` | Per-ball and per-loop logs |
| `Testing/FlywheelAutoTune.java` | OpMode **"Shooter: Auto Tune"**: the robot tunes itself |
| `Teleop/FlywheelShotTuner.java` | OpMode **"FlywheelShotTuner"**: driving, shooting practice, speed finder |

This replaced the earlier FlywheelCharacterization / FlywheelKpTest OpModes: Auto Tune does both.

## What we found in the current code

These explain much of the "we keep tuning and it doesn't help" problem:

1. **The Dec 6 `ManualTeleopTuning` on master will crash before it runs.**
   - `List<LynxModule> allHubs = hardwareMap.getAll(...)` is a field initializer. Field initializers run when the OpMode object is created, before the SDK fills in `hardwareMap`, so it throws a NullPointerException. Move that line inside `init()`.
   - `launchMotor1` is never fetched with `hardwareMap.get(...)`, so `launchMotor1.setPIDFCoefficients(...)` in `init()` throws a NullPointerException too. Its direction is also never set.
2. **The per-ball sequence in that OpMode ends on the first loop.** Right after Y, `shootTimer` is under `sndTiming` (150 ms), so the `else` branch sets `isShooting = false`. The +670/+420/+70 TPS boosts never happen. (Also, the order is reversed: the latest timing is checked first.)
   - The boosts are a good instinct, though: they're a hand-made fix for the wheel slowing down after each ball. The new code solves that by waiting for recovery before each ball.
   - **PIDF is set once in `init()`**, so Dashboard edits only take effect after stop → INIT. The Dec 5 version never sent the PIDF to the motor at all, so write down which OpMode and branch you ran when you tune. The new code reads its constants every loop.
3. **`PIDFManualTeleop`'s timers don't space shots.** 12, 24 and 45 ms are shorter than one wheel recovery, and all three set the transfer to 1.0, so the balls go out as fast as the feed pushes them. Each task calls `timer.cancel()` instead of cancelling its own timer, so every Y press leaves Timer threads running, and those threads control motors from outside the main loop.
4. **`PIDFManualTeleop` calls `setMode` and `setPIDFCoefficients` every loop.** That's extra hub traffic every cycle. Set them once in init.
5. **The gains jumped about 360×.** P went from 430 to 1.2 and F from 24.41 to 1.5 between Dec 4 and Dec 5. Two very different sets both seeming "OK" means shot results can't tell good gains from bad ones. The FTC PIDF guide's starting point is F ≈ 32767 / max TPS ≈ 11–12 for this motor.
6. **`isSettled` is computed but never used.** Nothing waits for the wheel to be at speed before feeding.
7. **The distance → TPS table goes up and down** (1195 at 70 in, 1165 at 75 in, 1185 at 80 in). A real table should rise smoothly with distance. A zigzag means it was built from inconsistent shots.
8. **`TeleOpRed` never initializes `launchMotor`** (the line is commented out), so it crashes when `loop()` calls `launchMotor.setVelocity`.
9. The built-in `RUN_USING_ENCODER` F is in power units, so it doesn't adjust as the battery drops. A shot tuned on a fresh battery will be short on a tired one.

## How the new code is different

| | Old | New |
|---|---|---|
| Speed control | Hub PIDF, gains guessed from shots | **Measured** feedforward (kS, kV) + kP, in **volts** with battery compensation |
| Two motors | Two separate `setVelocity` loops, each on its own encoder | **One** controller, the **same volts to both**, speed = average of both encoders |
| kI | Used | **Not used**: it overshoots after every shot dip, so later balls go faster |
| Shot spacing | Timers / transfer speed | The transfer **stops the instant a ball's speed dip is seen** and restarts as soon as the wheel is back within `BURST_TOLERANCE_TPS` (rapid fire: about 0.1 s per ball) |
| Misfeeds | Transfer keeps spinning; nobody knows a ball didn't go | **No speed dip = the ball didn't go in.** Backs up, pushes again, and says why if it gives up |
| Evidence | Watching the ball | A **CSV row per ball**: speed at feed, dip, recovery time, battery, pushes needed, under/in/over |

## Steps

The robot measures and tunes everything it can on its own. People only do what the robot can't know: whether a shot went in.

**0. Setup (5 minutes, once).** In `FlywheelConfig`, check the motor/servo names, directions and gate positions.
- Both flywheel motors run FORWARD (both flags `false`), matching `ManualTeleopTuningMasterSlave`. Auto Tune checks this at 2 V first.
- Default speed = average of both encoders. If only one motor has its encoder cable plugged in, set `SPEED_FROM_MOTOR` to that motor (1 or 2).

**1. Run "Shooter: Auto Tune" (about 90 seconds, NO balls, hands clear).** It does, by itself:
1. **Transfer current with no balls** → sets `TRANSFER_STUCK_AMPS` (used to recognize a jam).
2. **Direction check at 2 V.** Stops if the motors fight (high current, no motion) or there's no encoder signal (low current, no reading).
3. **Motor model.** 21 voltage steps from 1 to 11 V → least-squares fit of kS and kV (prints R²), then 4 step tests → kA (prints how well they agree).
4. **Noise.** Holds the target on feedforward alone → sets `READY_TOLERANCE_TPS` and `KALMAN_SENSOR_STDDEV`, and checks feedforward lands within 5%.
5. **kP search.** For each of 10 kP values it cuts power for 60 ms (a fake shot) and times how fast the wheel is ready again. It picks the fastest kP that doesn't overshoot or make the voltage jitter, then re-checks it 3 times.
6. **State space.** Runs the same fake shot for comparison.

Then it **saves** everything to the Control Hub. Every shooter OpMode loads the saved values automatically; nobody copies numbers. Each run is also added to `shooter_tuning_history.csv`, so a kV that creeps up over the season means something is wearing.

**2. Part 2 of Auto Tune: real balls (2 minutes).** When it asks, load `BALLS_PER_BURST` balls (4 by default; change it on Dashboard) and press **A** to fire a burst; repeat 2–3 times, then press **B**.
- It measures each ball's real speed drop and sets `SHOT_DIP_TPS` to 40% of the typical drop.
- If a ball slowed the wheel but wasn't counted, it lowers the threshold and asks you to fire again. If a ball didn't slow the wheel at all, that's a real misfeed, not a threshold problem, and it says so.
- It reports **feed reliability**: the share of balls that went in on the first push.
- It reports how much the speed at feed varied per burst. That should be under the ready tolerance.

**3. Find the scoring speeds (practice time; the only step that needs people).** Run **FlywheelShotTuner** (all on gamepad 2; gamepad 1 drives).
- Measure the distance with a tape and set it with **D-pad left/right**. Press **Y** to fire a volley.
- In Dashboard → **ShotResults**, pick UNDER / IN / OVER for each ball, then press **A** (X skips). The speed finder changes the speed for you, and after `IN_ANSWERS_TO_SAVE` good volleys in a row it saves the distance and speed to `/sdcard/FIRST/settings/shooter_speeds.txt`.
- Repeat at 3–4 distances and rebuild `TPS_AT_DIST` in `ShooterConfig` (it should rise smoothly).
- The answers also go in the shot log next to each ball's speed data.

**4. Rerun Auto Tune** after any mechanical change (new wheel, belt, gear, added weight) or if FlywheelShotTuner shows a fault.

**Health checks (always on).** The model says what speed a voltage should give, so the code can tell when the wheel disagrees. If a problem lasts longer than spin-up should take, it **cuts power** and says why. Press **right bumper** (gamepad 2) in FlywheelShotTuner to clear it after fixing.

| Message | What it means |
|---|---|
| STALLED | High current and no motion: jam, or motors fighting. |
| MOTORS FIGHTING | The two encoders read opposite signs: flip `FLYWHEEL_2_REVERSED`. |
| NO ENCODER SIGNAL | Volts applied, encoder reads ~0, current is low: cable unplugged or wrong `SPEED_FROM_MOTOR`. |
| NOT SPINNING UP | Volts applied, no speed, current is high: jam or rubbing. |
| TOO FAST FOR THE VOLTAGE | Holds speed with far fewer volts than the model needs: belt slipped or off, or the flywheel is loose on its shaft. |

**When balls still scatter.** If every ball's `fed@` speed matches but shots still scatter, the cause is mechanical. Check hood flex (the tape shim), whether the waiting ball touches the wheel early, ball wear, and turret wobble. Big speed drops with slow recovery → add flywheel mass.

## Rapid fire: how the spacing is controlled

The code controls spacing with the **transfer motor and `contServo` only**: not the intake, and not the gate (a servo takes 0.1–0.2 s to move, too slow to use per ball; it opens once per burst).

- **Ball 1** waits for the full READY check (within `READY_TOLERANCE_TPS` for `READY_SETTLE_MS`). The wheel is usually spun up while driving, so this is instant.
- The transfer pushes. The moment the speed dip shows the ball is in the wheel, the transfer **stops** (BRAKE, so the next ball doesn't creep in).
- As soon as the wheel is back within **`BURST_TOLERANCE_TPS`** (50 by default) the transfer pushes the next ball. There's no settle wait. With Auto Tune's kP that's about 0.1 s.

Simulated 4-ball bursts (Java, the real Shooter code, wheel model from the motor fits):

| Ball spacing if fed nonstop | Nonstop feed (old way) | Every ball fully settled | **Rapid fire (default, 50)** | Rapid fire, 80 |
|---|---|---|---|---|
| 160 ms | 0.65 s | 1.18 s | **0.83 s** | 0.75 s |
| 100 ms | 0.41 s | 0.93 s | **0.59 s** | 0.54 s |
| 60 ms | 0.24 s, last ball 22 TPS slower | 0.77 s | **0.43 s** | 0.36 s |

`BURST_TOLERANCE_TPS` is the speed-versus-consistency knob: raise it for faster bursts, lower it (or 0 = fully settle every ball) if the shot log's `fed@` speeds spread out. The simulator's wheel recovers fast because it uses the new controller. The real robot's droop also came from the soft hub PIDF, so **the measured kP is most of the fix; the waiting is the safety net.** Check with FlywheelShotTuner's `fed@` column.

## Misfeeds (the transfer spins but the ball doesn't go in)

The code can tell a ball went into the wheel because the wheel **slows down** for a moment. No slowdown means no ball. For each ball:

1. Push for `FEED_ATTEMPT_MS` (600 ms). Slowdown seen → shot counted, next ball.
2. No slowdown → **back up** for `UNJAM_MS` (150 ms at `TRANSFER_UNJAM_POWER`) to re-seat the ball, wait until the wheel is ready, then push again. Up to `FEED_RETRIES` (2) extra pushes.
3. Still nothing → stop the burst and say why on the screen (`FEED:` line):

| Message | What it means |
|---|---|
| JAMMED | The transfer drew more than `TRANSFER_STUCK_AMPS` but nothing went in: it's pushing against something. |
| MISFEED | The transfer ran freely and ball *k* of `BALLS_PER_BURST` never went in. The code counts dips, so if you loaded that many, it's slipping or stuck. **Set `BALLS_PER_BURST` on Dashboard to how many you loaded.** |
| STUCK *(sensor)* | A ball is sitting at the handoff and won't go in: slipping or not enough push. |
| Out of balls *(sensor)* | Nothing at the handoff. Ends the burst right away, with no retries. |

**Retries only happen when a ball fails.** A ball that goes in on the first push (dip seen) never waits or backs up. Set `FEED_RETRIES = 0` to just stop and report instead.

**Optional handoff sensor.** A REV 2m distance or color sensor aimed at the spot just before the wheel lets the code tell "out of balls" from "stuck" for certain. Set `HANDOFF_SENSOR` to its config name and `HANDOFF_BALL_MM` to a distance between the readings with and without a ball. Check the reading with and without a ball.

**Everything is logged.** Each ball's CSV row has `feed_attempts` (1 = first try) and `feed_ms`. Balls the feed gave up on are saved as `not fed` rows. FlywheelShotTuner shows the first-try percentage, retries and give-ups. **If first-try is under ~90%, fix the transfer** (more compression on the ball, more grip, higher `TRANSFER_FEED_POWER`): retries rescue the shot but cost about 0.8 s each.

Simulated check (Java, real Shooter code, 30% of balls slipping, 40 balls per run): retries recovered every slipping ball except ones that slipped on all three pushes. In every scenario, balls counted = balls that actually left. Jammed, slipping-forever and out-of-balls each got the right message, with and without a sensor.

## Using it in TeleOp / Auto

```java
ShooterController shooter = new ShooterController(hardwareMap); // in init
shooter.spinUp(ShooterService.getInstance()...);     // early, while driving
if (gamepad2.yWasPressed()) shooter.fire(4);         // gated burst
shooter.update();                                    // EVERY loop, once
if (shooter.getLastFeedProblem() != null)            // a burst stopped early: tell the driver
    telemetry.addLine("FEED: " + shooter.getLastFeedProblem());
```

While `shooter.isBusy()` is true, the shooter controls `transferMotor`, `contServo` and the gate, so intake code should leave them alone during a burst. Don't call `launchMotor.setVelocity` or `launchMotor1.setVelocity` anywhere else.

## Logs for debugging

Everything goes to `/sdcard/FIRST/shooter_logs/` on the Control Hub. Copy the folder off over USB, or `adb pull /sdcard/FIRST/shooter_logs`.

| File | From | Contents |
|---|---|---|
| `trace_autotune_<date-time>.csv`, `trace_tuner_<date-time>.csv` | Auto Tune, FlywheelShotTuner | **One row per loop**: target, raw and per-motor speed, volts, battery, motor current, loop time, shooter state, problems, and the gains in use. The `event` column has button presses, shots, faults and every report line. Saved every 0.5 s, so a crash loses at most half a second. `wall_clock` is the hub's clock, to line it up with videos. |
| `autotune_<time>.txt` | Auto Tune | The report shown on screen, every saved value, and the stack trace if the code crashed. |
| `characterization_<time>.csv` | Auto Tune | Speed vs. volts for each voltage step. |
| `shots_<time>.csv` | FlywheelShotTuner | One row per ball (with under/in/over and distance), rewritten after every shot and answer. |
| `shooter_tuning_history.csv` | Auto Tune | One row per run, to spot drift over the season. |

## State space (optional, after steps 1–4 work)

Set `USE_STATE_SPACE = true`. It replaces the low-pass filter with a **Kalman filter**, which estimates speed from the model plus the noisy 28-count encoder. It replaces hand-picked kP with an **LQR** gain, which FlywheelShotTuner prints next to kP. It needs kA from step 1. Compare it with the simple controller on the graph and in the logs. It recovers faster, but it can't fix mechanical scatter.
