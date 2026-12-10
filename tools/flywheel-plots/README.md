# Flywheel Auto Tune

The tuner finds the best settings for a shooter flywheel on its own. Then it lets you shoot real balls to check them.

There are two versions, one per robot:

| Robot | OpMode on the Driver Station | File |
|---|---|---|
| One launch motor (`launchMotor`) | **Flywheel Auto Tune (1 motor)** | `FlywheelAutoTune.java` |
| Stinger, two motors on the same wheel (`launchMotor` + `launchMotor1`) | **Flywheel Auto Tune (2 motors)** | `FlywheelAutoTuneDual.java` |

They tune two kinds of controller and compare them:

- **Built-in PIDF:** the one `setVelocity()` uses. The tuner finds **P** and **F**.
- **State space:** a Kalman filter plus LQR, built from a measured model of the motor. The tuner finds the model (**kS, kV, kA**) and the **LQR effort**.

The live graph on a computer is optional. It works on **Mac and Windows**.

---

## Where the files go in the repo

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Config/
    FlywheelAutoTune.java        <- 1-motor robot (tuner + Controller for TeleOp)
    FlywheelAutoTuneDual.java    <- Stinger (tuner + Controller for TeleOp)

tools/flywheel-plots/
    README.md                    <- this file
    plot_flywheel.py             <- draws the graphs
    Flywheel Plots.command       <- Mac: double-click
    Flywheel Plots.bat           <- Windows: double-click
```

**Coach, once:** git has to keep the Mac file runnable and the Windows file's line endings correct. (`.gitattributes` is already in the repo with the two lines below.) From the repo folder:

```
git add tools/flywheel-plots
git update-index --chmod=+x "tools/flywheel-plots/Flywheel Plots.command"
```

Then add these two lines to `.gitattributes` at the top of the repo (create the file if it isn't there):

```
*.bat     text eol=crlf
*.command text eol=lf
```

---

## 1. Before you start (every time)

1. **Charge the battery:** above 12.5 V.
2. **Empty the robot of balls:** no balls in the intake, transfer, spindexer or hopper.
3. **Clear the flywheel:** hands, cables and tools away from it. It spins up to full speed.
4. **Check the robot configuration:** the motor names must match the file. That's `launchMotor`, and on Stinger also `launchMotor1`.
5. **Deploy the latest code** from Android Studio.

Only the launch motor(s) move. Drive, turret, intake and transfer stay still.

---

## 2. Start the live graph (optional)

### Mac
1. Plug the robot's Control Hub into the Mac with **USB**.
2. In Finder, open the repo, go to `tools/flywheel-plots`, and **double-click `Flywheel Plots.command`**.
   - **First time on this Mac:** it installs the graphing library by itself, which takes about a minute. If a window asks to install **"command line developer tools"**, click **Install**, wait for it to finish, then double-click the file again.
   - **"Unidentified developer" warning:** right-click the file, choose **Open**, then **Open** again. You only do this once.
3. A graph window opens saying **"Waiting for the robot…"**. Leave it open.

### Windows
1. Plug the robot's Control Hub into the computer with **USB**.
2. In File Explorer, open the repo, go to `tools\flywheel-plots`, and **double-click `Flywheel Plots.bat`**.
   - **First time on this computer:** it sets everything up by itself. If Python is missing, it installs it with `winget`, which is built into Windows 10 and 11 and may ask for permission. Then it installs the graphing library. This takes a few minutes.
   - **"Windows protected your PC" warning:** click **More info**, then **Run anyway**.
3. A graph window opens saying **"Waiting for the robot…"**. Leave it open.

> **What gets installed:** Python's graphing library (matplotlib) goes into its own folder, `flyplot`, in your user folder, and nothing else on the computer changes. To remove it, delete that folder.
>
> **adb:** both double-click files use adb, which comes with Android Studio. If you can deploy code from Android Studio on this computer, adb is already there.

---

## 3. Run the tuner

1. On the Driver Station, pick **Flywheel Auto Tune (1 motor)** or **Flywheel Auto Tune (2 motors)**.
2. Press **INIT**, then **START**. From here it runs by itself. It takes about 3 minutes, plus a few seconds to feed balls when it asks.

What you'll see, step by step:

| Step | What happens | What you do |
|---|---|---|
| **0/5 Matching the 2 motors** *(2-motor only)* | Each motor runs **alone**, slowly, to check the two push the same way and both encoders count. If they fight, it flips one and tells you which setting to keep. | Watch. If it says it **flipped** one, write the setting down (see section 6). |
| **0/5 Direction check** | Slowly raises the voltage until the wheel turns. | Watch. |
| **1/5 Motor model (kS, kV)** | Holds 2 V, 3 V, 4 V… and measures the speed at each. | Hands off. |
| **2/5 Inertia (kA)** | Steps the voltage up and times how fast the wheel responds. | Hands off. |
| **2b/5 Real-ball calibration** | The screen says **FEED BALL 1 of 3 NOW**. Then it brakes the wheel a few times to make a "fake shot" that hits like a real ball. | **Push one ball into the flywheel** each time it asks (3 balls), then hands clear. Press **B** to skip (it then uses a standard fake shot). |
| **3/5 Built-in PIDF** | Finds F, then tries P values with fake shots. | Hands off. The wheel spinning up and getting braked over and over is normal. |
| **4/5 State space** | Tries LQR effort values with fake shots. | Hands off. |
| **5/5 Results** | Shows the numbers to put in your code (section 5). **It waits here.** | **Take a photo of the screen**, then press **A**. |
| **TRY IT** (shooting) | The wheel spins at `SHOOT_TPS` (1550 on the 1-motor robot, 800 on Stinger) with state space. | Shoot (section 4). |

**STOP on the Driver Station stops the motors at any time.** Stop if anything rubs, smells hot, or shakes hard.

---

## 4. Shoot real balls (TRY IT)

- Wait for **`>>> READY - SHOOT NOW <<<`**, then push a ball in. Do about 5.
- Then press **X** (built-in PIDF) and do about 5 more, so you can compare the two.

| Button | Does |
|---|---|
| **A** | Wheel on / off |
| **B** | State space |
| **X** | Built-in PIDF |
| **Dpad up / down** | Target speed +20 / −20 TPS |
| **RB** | Fake shot (no ball) |

After each ball the screen shows the wheel speed when the ball hit, how far the speed dropped, and how fast it came back. The averages for each controller are shown at the bottom.

When done, press **STOP**. If the live graph is open, **close the graph window**. The graphs are saved on the **Desktop** in `flywheel_plots/<date and time>/` and the folder opens by itself:

| File | Shows |
|---|---|
| `1_whole_run.png` | The whole run, each step labelled |
| `2_pidf_tests.png` | Every P value tried, with the fake shots |
| `3_state_space_tests.png` | Every state-space setting tried |
| `4_real_shots.png` | Every real ball lined up, plus the wheel speed at each shot |
| `flywheel_autotune.txt` | All the numbers and the code to paste |
| `flywheel_log.csv` | Every speed reading (for your own graphs) |

---

## 5. Put the results in your TeleOp

The results screen looks like this (your numbers will be different):

**1 motor:**
```
DONE. Put these in your TeleOp (Gains g):
  g.reversed = true;
  g.pidfP = 97.73;  g.pidfF = 12.22;
  g.kS = 0.3059;  g.kV = 0.0045083;  g.kA = 0.0015522;
  g.lqrEffort = 12.00;  g.tolerance = 18.2;  g.noise = 5.9;
Built-in PIDF only: setVelocityPIDFCoefficients(97.73, 0, 0, 12.22)
```

**2 motors (Stinger):**
```
DONE. Put these in your TeleOp (Gains g):
  g.reversed = new boolean[] {false, false};
  g.encoderWorks = new boolean[] {true, true};
  g.pidfP = 97.42;  g.pidfF = 12.18;
  g.kS = 0.3099;  g.kV = 0.0045034;  g.kA = 0.0014747;
  g.lqrEffort = 12.00;  g.tolerance = 18.2;  g.noise = 5.6;
Built-in PIDF only: setVelocityPIDFCoefficients(97.42, 0, 0, 12.18)
```

Copy the `g.` lines **exactly** into your TeleOp. The same lines are also in `flywheel_autotune.txt`.

### 1-motor robot

```java
import org.firstinspires.ftc.teamcode.Config.FlywheelAutoTune;

private FlywheelAutoTune.Controller flywheel;

// in init():
FlywheelAutoTune.Gains g = new FlywheelAutoTune.Gains();
g.reversed = true;                                              // <- from the results screen
g.pidfP = 97.73;  g.pidfF = 12.22;                              // <-
g.kS = 0.3059;  g.kV = 0.0045083;  g.kA = 0.0015522;            // <-
g.lqrEffort = 12.00;  g.tolerance = 18.2;  g.noise = 5.9;       // <-
flywheel = new FlywheelAutoTune.Controller(hardwareMap, g, "launchMotor");

// in loop():
flywheel.setTarget(1550);          // ticks per second; 0 = off
flywheel.update();                 // once every loop
if (flywheel.ready()) {
    // wheel is at speed: feed the ball
}
```

### Stinger (2 motors)

```java
import org.firstinspires.ftc.teamcode.Config.FlywheelAutoTuneDual;

private FlywheelAutoTuneDual.Controller flywheel;

// in init():
FlywheelAutoTuneDual.Gains g = new FlywheelAutoTuneDual.Gains();
g.reversed = new boolean[] {false, false};                      // <- from the results screen
g.encoderWorks = new boolean[] {true, true};                    // <- false = that encoder is dead; the Controller ignores it
g.pidfP = 97.42;  g.pidfF = 12.18;                              // <-
g.kS = 0.3099;  g.kV = 0.0045034;  g.kA = 0.0014747;            // <-
g.lqrEffort = 12.00;  g.tolerance = 18.2;  g.noise = 5.6;       // <-
flywheel = new FlywheelAutoTuneDual.Controller(hardwareMap, g, "launchMotor", "launchMotor1");

// in loop(): same as above
flywheel.setTarget(800);
flywheel.update();
if (flywheel.ready()) { /* feed the ball */ }
```

**Which controller to use:** state space is the default. For built-in PIDF instead, put this line before `new ...Controller(...)`:

```java
FlywheelAutoTune.Controller.USE_STATE_SPACE = false;       // 1 motor
FlywheelAutoTuneDual.Controller.USE_STATE_SPACE = false;   // Stinger
```

**Built-in PIDF without the Controller:** if you only want the PIDF numbers in existing code, use the "Built-in PIDF only" line, on every launch motor:

```java
launchMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
launchMotor.setVelocityPIDFCoefficients(97.42, 0, 0, 12.18);
launchMotor.setVelocity(1550);
```

**Other Controller methods:** `flywheel.getVelocity()`, `flywheel.getTarget()`, `flywheel.getEstimate()` (Kalman estimate), and `flywheel.stop()`.

If your OpMode uses bulk caching in **MANUAL** mode, clear the cache before `flywheel.update()` as you normally do.

---

## 6. Settings (top of each tuner file)

You can also change them in **FTC Dashboard → Config → FlywheelAutoTune / FlywheelAutoTuneDual** before pressing INIT. Dashboard changes are lost when the robot restarts, so put the ones you keep in the file.

| Setting | 1 motor | 2 motors | What it does |
|---|---|---|---|
| `MOTOR_NAME` | `"launchMotor"` | `"launchMotor"` | Motor name in the robot configuration |
| `MOTOR2_NAME` | – | `"launchMotor1"` | Second motor on the same wheel |
| `REVERSED` | `true` | `false` | Direction of `MOTOR_NAME` |
| `REVERSED2` | – | `false` | Direction of `MOTOR2_NAME`. If step 0 says it **flipped** this motor, change it here. |
| `HANDS_OFF` | `true` | `true` | `true` = no questions, goes straight to shooting after the results. `false` = asks about the direction and waits for A. |
| `SHOOT_TPS` | `1550` | `800` | Shooting speed in TRY IT (`0` = the test speed) |
| `CALIBRATION_BALLS` | `3` | `3` | Balls fed in step 2b (`0` = skip, use `FAKE_SHOT_MS`) |
| `FAKE_SHOT_MS` | `50` | `50` | Fake-shot length if the ball calibration is skipped |
| `TARGET_TPS` | `0` | `800` | Speed used for tuning (`0` = 70% of top speed). Stinger tunes at its shooting speed. |
| `MAX_VOLTS` | `12` | `12` | Voltage limit |

---

## 7. Doing it by hand in a terminal

You don't need any of this if the double-click file works. It's here for when something goes wrong, or if you want to see how it works.

**Opening a terminal:**
- **Mac:** open **Terminal** (Cmd+Space, type Terminal).
- **Windows:** open **PowerShell** (Start menu, type PowerShell).

**Where adb is:**
- **Mac:** `~/Library/Android/sdk/platform-tools/adb`
- **Windows:** `%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe`

In the commands below, `adb` means that path. To use the short name instead:

```bash
# Mac (Terminal), for this window only
export PATH="$PATH:$HOME/Library/Android/sdk/platform-tools"
```
```powershell
# Windows (PowerShell), for this window only
$env:Path += ";$env:LOCALAPPDATA\Android\Sdk\platform-tools"
```

### Is the robot connected?
```
adb devices
```
You should see a line ending in `device`, for example `0722331b3bf3e0b8   device`. If you see `more than one device`, add `-s <serial>` after `adb` in every command, using the USB serial (the one without a `:` in it).

### Copy the results off the robot
```bash
adb pull /sdcard/FIRST/flywheel_autotune.txt
adb pull /sdcard/FIRST/flywheel_log.csv
```
They're copied into the folder the terminal is in.

### Set up Python for the graphs (once per computer)
```bash
# Mac
python3 -m venv ~/flyplot
~/flyplot/bin/pip install matplotlib
```
```powershell
# Windows
py -3 -m venv $env:USERPROFILE\flyplot
& "$env:USERPROFILE\flyplot\Scripts\python.exe" -m pip install matplotlib
```
(A Mac with Homebrew Python refuses `pip3 install` system-wide. That's why this uses its own folder, `flyplot`.)

### Run the graphs by hand
First go into the folder with `plot_flywheel.py`, for example `cd path/to/repo/tools/flywheel-plots`.

```bash
# Mac
~/flyplot/bin/python plot_flywheel.py --live          # live graph (press INIT first)
~/flyplot/bin/python plot_flywheel.py                 # after STOP: save the graphs
~/flyplot/bin/python plot_flywheel.py --file flywheel_log.csv   # graphs from a log you already copied
~/flyplot/bin/python plot_flywheel.py --dashboard     # open FTC Dashboard over USB
```
```powershell
# Windows
& "$env:USERPROFILE\flyplot\Scripts\python.exe" plot_flywheel.py --live
& "$env:USERPROFILE\flyplot\Scripts\python.exe" plot_flywheel.py
& "$env:USERPROFILE\flyplot\Scripts\python.exe" plot_flywheel.py --file flywheel_log.csv
& "$env:USERPROFILE\flyplot\Scripts\python.exe" plot_flywheel.py --dashboard
```
Extra options: `--serial <serial>` picks a robot when more than one is connected. `--seconds 20` makes the live graph show 20 seconds instead of 10.

### FTC Dashboard over USB, without the script
This keeps your computer on normal Wi-Fi:
```
adb forward tcp:8080 tcp:8080
adb forward tcp:8000 tcp:8000
```
Then open <http://localhost:8080/dash> in a browser. In the Graph panel, pick **speed (TPS)**, **target (TPS)**, **Kalman estimate (TPS)** and **volts x100**.

---

## 8. Troubleshooting

| Problem | Fix |
|---|---|
| **"No robot found"** | Unplug and replug the USB cable, wait 10 s, try again. Check `adb devices`. On **Windows**, if nothing shows up, install the **Google USB Driver** in Android Studio (SDK Manager → SDK Tools). |
| **"Couldn't find adb"** | Install Android Studio, or in Android Studio go to SDK Manager → SDK Tools and tick **Android SDK Platform-Tools**. |
| **Graph stays on "Waiting…"** | Make sure the **latest code is deployed** and you pressed **INIT**. The message under the title shows what adb said. |
| **Windows: "Couldn't install Python by itself"** | Install Python from python.org, **tick "Add python.exe to PATH"**, then double-click the file again. |
| **Setup failed / graphs library broken** | Delete the `flyplot` folder in your user folder and double-click again. It reinstalls. |
| **Mac: "permission denied" or nothing happens on double-click** | In Terminal: `chmod +x "path/to/Flywheel Plots.command"`, then right-click → Open the first time. |
| **Tuner: "NOT TURNING" or encoder questions** | Follow the screen. It's usually a cable in the wrong port, or something jammed. |
| **2 motors: "didn't turn the wheel that … encoder is on"** | The two motors aren't on the same wheel, or a power cable is in the wrong port. |
| **2 motors: an encoder isn't counting** | It keeps going with the other encoder, but built-in PIDF is skipped. Copy the `g.encoderWorks` line too: the Controller then ignores the dead encoder and always uses state space. Fix the encoder cable when you can. |
| **Shots land in different places at the same speed** | That's mechanical (feeding, guides, compression), not the controller. Check `4_real_shots.png`: if "speed when the ball hit" is the same every time, the wheel is doing its job. |
