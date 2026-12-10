#!/usr/bin/env python3
"""
Plots the flywheel auto-tuner's log (flywheel_log.csv), live or after a run.

Needs Python 3 and matplotlib (the double-click files set this up). Works on Mac, Windows and Linux.
The robot must be plugged in by USB (adb working), unless you use --file.

  python3 plot_flywheel.py            pull the log from the robot and save the plots
  python3 plot_flywheel.py --live     watch the wheel live while the tuner runs
  python3 plot_flywheel.py --file flywheel_log.csv     plot a log you already copied

It finds the robot by itself (the one plugged in by USB). --serial picks a different one.
Easiest: double-click "Flywheel Plots.command" (Mac) or "Flywheel Plots.bat" (Windows) instead.
Plots are saved in a folder called flywheel_plots next to where you run this.
"""
import argparse
import csv
import os
import shutil
import subprocess
import sys
import threading
import time
from collections import deque

try:
    import matplotlib
    import matplotlib.pyplot as plt
except ImportError:
    sys.exit("matplotlib is missing. Install it with:  pip3 install matplotlib")

ROBOT_LOG = "/sdcard/FIRST/flywheel_log.csv"
RESULTS_TXT = "/sdcard/FIRST/flywheel_autotune.txt"

# Colors: speed is the main series; target is a gray reference line.
SPEED = "#257de0"     # blue
KALMAN = "#f47230"    # orange
TARGET = "#666666"    # gray
VOLTS = "#257de0"
CTRL_COLOR = {"PIDF": "#257de0", "state space": "#f47230"}
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"

plt.rcParams.update({
    "figure.dpi": 110, "savefig.dpi": 160, "font.size": 9,
    "axes.edgecolor": INK2, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 1.4,
    "legend.frameon": False,
})


_ADB = None


def find_adb():
    local = os.environ.get("LOCALAPPDATA", "")
    for p in (shutil.which("adb"),
              os.path.expanduser("~/Library/Android/sdk/platform-tools/adb"),   # Android Studio on a Mac
              "/opt/homebrew/bin/adb", "/usr/local/bin/adb",
              os.path.join(local, "Android", "Sdk", "platform-tools", "adb.exe") if local else None,   # Android Studio on Windows
              os.path.expanduser("~/Android/Sdk/platform-tools/adb")):          # Android Studio on Linux
        if p and os.path.exists(p):
            return p
    sys.exit("Couldn't find adb. It comes with Android Studio (SDK Manager > SDK Tools > Android SDK Platform-Tools).\n"
             "Mac: ~/Library/Android/sdk/platform-tools    Windows: %LOCALAPPDATA%\\Android\\Sdk\\platform-tools")


def open_thing(path_or_url):
    """Open a folder or web page the normal way on Mac, Windows or Linux."""
    try:
        if path_or_url.startswith("http"):
            import webbrowser
            webbrowser.open(path_or_url)
        elif sys.platform == "darwin":
            subprocess.call(["open", path_or_url])
        elif sys.platform.startswith("win"):
            os.startfile(os.path.abspath(path_or_url))   # noqa: only exists on Windows
        else:
            subprocess.call(["xdg-open", path_or_url])
    except Exception:
        pass


def pick_robot(adb):
    """The robot plugged in by USB. A Wi-Fi entry (192.168.43.1:5555) is often 'offline', so prefer USB."""
    out = subprocess.run([adb, "devices"], capture_output=True, text=True).stdout.splitlines()[1:]
    ready = [l.split()[0] for l in out if l.strip().endswith("device")]
    usb = [d for d in ready if ":" not in d]
    if usb or ready:
        return (usb or ready)[0]
    sys.exit("No robot found. Plug the Control Hub into this computer with USB, wait 10 seconds, and try again.")


def adb_cmd(serial):
    global _ADB
    if _ADB is None:
        adb = find_adb()
        _ADB = [adb, "-s", serial or pick_robot(adb)]
    return list(_ADB)


def fnum(x):
    try:
        return float(x)
    except ValueError:
        return None


def parse_row(r):
    d = _parse_row(r)
    if d["kalman"] is not None and d["speed"] is not None and abs(d["kalman"] - d["speed"]) > 500:
        d["kalman"] = None   # the filter was just reset; don't draw a spike to 0
    return d


def _parse_row(r):
    return {"t": fnum(r["time_s"]), "step": r["step"], "trial": r["trial"], "target": fnum(r["target"]),
            "speed": fnum(r["speed"]), "kalman": fnum(r["kalman"]), "volts": fnum(r["volts"]), "event": r["event"]}


def load(path):
    with open(path, newline="") as f:
        rows = [parse_row(r) for r in csv.DictReader(f)]
    return [r for r in rows if r["t"] is not None and r["speed"] is not None]


def segments(rows, key):
    """Consecutive runs of rows with the same value of `key` -> OrderedDict-ish list of (value, rows)."""
    out = []
    for r in rows:
        if not out or out[-1][0] != r[key]:
            out.append((r[key], []))
        out[-1][1].append(r)
    return out


def xy(rows, field, t0=0.0):
    xs, ys = [], []
    for r in rows:
        xs.append(r["t"] - t0)
        ys.append(r[field] if r[field] is not None else float("nan"))
    return xs, ys


# ---------------------------------------------------------------- after-the-run plots

def plot_overview(rows, out):
    fig, (ax, axv) = plt.subplots(2, 1, figsize=(12, 6), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
    for k, (name, seg) in enumerate(segments(rows, "step")):
        x0 = seg[0]["t"]
        ax.axvline(x0, color=GRID, linewidth=1)
        ax.text(x0 + 0.3, 1.01 + 0.06 * (k % 2), name, transform=ax.get_xaxis_transform(), va="bottom",
                fontsize=8, color=INK2, clip_on=False)   # alternate heights so short steps don't overlap
    ax.plot(*xy(rows, "speed"), color=SPEED, label="speed")
    ax.plot(*xy(rows, "target"), color=TARGET, linestyle="--", linewidth=1, label="target")
    ax.plot(*xy(rows, "kalman"), color=KALMAN, linewidth=1, label="Kalman estimate")
    ax.set_ylabel("wheel speed (TPS)")
    ax.legend(loc="lower right", ncol=3)
    axv.plot(*xy(rows, "volts"), color=VOLTS, linewidth=1)
    axv.set_ylabel("volts sent")
    axv.set_xlabel("time since START (s)")
    axv.set_title("gaps = built-in PIDF running (the hub picks the volts, so they can't be logged)",
                  loc="left", fontsize=8, color=INK2)
    fig.suptitle("Whole run: wheel speed and volts", x=0.01, ha="left", color=INK, y=1.06)
    fig.tight_layout()
    fig.savefig(out, bbox_inches="tight")
    plt.close(fig)


def plot_trials(rows, step_prefix, title, out):
    step_rows = [r for r in rows if r["step"].startswith(step_prefix)]
    trials = [(name, seg) for name, seg in segments(step_rows, "trial") if name]
    if not trials:
        return False
    # the same setting can be tried more than once; keep them apart
    n = len(trials)
    cols = min(3, n)
    rows_n = (n + cols - 1) // cols
    fig, axes = plt.subplots(rows_n, cols, figsize=(4.2 * cols, 2.6 * rows_n), sharey=True, squeeze=False)
    lo = min(r["speed"] for _, seg in trials for r in seg)
    hi = max(r["speed"] for _, seg in trials for r in seg)
    for i, (name, seg) in enumerate(trials):
        ax = axes[i // cols][i % cols]
        t0 = seg[0]["t"]
        ax.plot(*xy(seg, "speed", t0), color=SPEED, linewidth=1.1, label="speed")
        ax.plot(*xy(seg, "target", t0), color=TARGET, linestyle="--", linewidth=1, label="target")
        if any(r["kalman"] is not None for r in seg):
            ax.plot(*xy(seg, "kalman", t0), color=KALMAN, linewidth=1, label="Kalman")
        for r in seg:
            if r["event"] == "fake shot":
                ax.axvline(r["t"] - t0, color=INK2, linewidth=0.8, linestyle=":")
        ax.set_title(name, fontsize=9, color=INK, loc="left")
        ax.set_ylim(max(0, lo - 50), hi + 50)
        if i % cols == 0:
            ax.set_ylabel("TPS")
        if i // cols == rows_n - 1:
            ax.set_xlabel("seconds into this test")
    for j in range(n, rows_n * cols):
        axes[j // cols][j % cols].set_visible(False)
    axes[0][0].legend(loc="lower right", fontsize=8)
    fig.suptitle(title + "   (dotted lines = fake shots)", x=0.01, ha="left", color=INK)
    fig.tight_layout()
    fig.savefig(out, bbox_inches="tight")
    plt.close(fig)
    return True


def plot_shots(rows, out):
    """Every counted ball in TRY IT, lined up at the moment the dip started."""
    try_rows = [r for r in rows if r["step"] == "TRY IT"]
    dips, shots = [], []   # index of last "dip" row; then (dip index, shot label, controller)
    for i, r in enumerate(try_rows):
        if r["event"] == "dip":
            dips.append(i)
        elif r["event"].startswith("shot") and dips:
            shots.append((dips[-1], r["event"], r["trial"]))
    if not shots:
        return False
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(12, 4.2), gridspec_kw={"width_ratios": [3, 2]})
    seen = set()
    for di, label, ctrl in shots:
        t0 = try_rows[di]["t"]
        win = [r for r in try_rows[max(0, di - 200): di + 600] if -0.2 <= r["t"] - t0 <= 1.0]
        xs = [r["t"] - t0 for r in win]
        ys = [r["speed"] - (r["target"] or 0) for r in win]
        ax.plot(xs, ys, color=CTRL_COLOR.get(ctrl, INK2), linewidth=1, alpha=0.8,
                label=ctrl if ctrl not in seen else None)
        seen.add(ctrl)
    ax.axhline(0, color=TARGET, linestyle="--", linewidth=1)
    ax.set_xlabel("seconds after the dip was noticed")
    ax.set_ylabel("speed minus target (TPS)")
    ax.set_title("Each ball: how far the wheel dropped and how fast it came back", loc="left", fontsize=9, color=INK)
    ax.legend(loc="lower right")
    # speed at the moment of each shot: the thing that decides distance
    for k, (di, label, ctrl) in enumerate(shots):
        at = fnum(label.split(" at ")[-1]) if " at " in label else None
        tgt = try_rows[di]["target"]
        if at is None or tgt is None:
            continue
        ax2.plot([k + 1], [at - tgt], "o", markersize=7, color=CTRL_COLOR.get(ctrl, INK2),
                 markeredgecolor="white", markeredgewidth=1.5)
    ax2.axhline(0, color=TARGET, linestyle="--", linewidth=1)
    lo, hi = ax2.get_ylim()
    ax2.set_ylim(min(lo, -50), max(hi, 50))   # at least +/-50 TPS, so tiny differences don't look huge
    ax2.set_xlabel("shot number")
    ax2.set_ylabel("speed when the ball hit, minus target (TPS)")
    ax2.set_title("Was the wheel at speed for every shot?", loc="left", fontsize=9, color=INK)
    fig.suptitle("TRY IT with real balls   (blue = built-in PIDF, orange = state space)", x=0.01, ha="left", color=INK)
    fig.tight_layout()
    fig.savefig(out, bbox_inches="tight")
    plt.close(fig)
    return True


def after_run(args):
    # Each run gets its own folder, so nothing is overwritten:  flywheel_plots/2026-12-09_19-57/
    folder = os.path.join("flywheel_plots", time.strftime("%Y-%m-%d_%H-%M"))
    os.makedirs(folder, exist_ok=True)
    path = args.file
    if path is None:
        path = os.path.join(folder, "flywheel_log.csv")
        print("Copying the log from the robot...")
        if subprocess.call(adb_cmd(args.serial) + ["pull", ROBOT_LOG, path]) != 0:
            sys.exit("Couldn't copy the log. Is the robot plugged in by USB, and has the tuner been run?")
        subprocess.call(adb_cmd(args.serial) + ["pull", RESULTS_TXT, os.path.join(folder, "flywheel_autotune.txt")],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)   # the text results too, if there
    rows = load(path)
    if not rows:
        sys.exit("The log is empty. Run the tuner (press START) first.")
    made = []
    plot_overview(rows, os.path.join(folder, "1_whole_run.png")); made.append("1_whole_run.png")
    if plot_trials(rows, "3/5", "Built-in PIDF: each P value tried", os.path.join(folder, "2_pidf_tests.png")):
        made.append("2_pidf_tests.png")
    if plot_trials(rows, "4/5", "State space: each LQR effort tried", os.path.join(folder, "3_state_space_tests.png")):
        made.append("3_state_space_tests.png")
    if plot_shots(rows, os.path.join(folder, "4_real_shots.png")):
        made.append("4_real_shots.png")
    print("Saved in %s: %s" % (os.path.abspath(folder), ", ".join(made)))
    open_thing(folder)


# ---------------------------------------------------------------- live plot

def live(args):
    window = args.seconds
    adb_cmd(args.serial)   # find adb and the robot now, so a problem shows up here instead of in the background
    buf = deque()
    state = {"step": "", "trial": "", "header": None, "problem": ""}
    lock = threading.Lock()

    def reader():
        # Ask the robot for whatever is new in the log about 10 times a second.
        # (tail -f on the robot only checks once a second, which makes the plot jumpy.)
        offset, partial = 0, ""
        while True:
            try:
                res = subprocess.run(adb_cmd(args.serial) + ["exec-out", "stat -c %%s %s && tail -c +%d %s" % (ROBOT_LOG, offset + 1, ROBOT_LOG)],
                                     capture_output=True, timeout=5)
            except subprocess.TimeoutExpired:
                state["problem"] = "adb timed out"
                continue
            if res.returncode != 0 or not res.stdout:
                err = (res.stderr or res.stdout).decode(errors="replace").strip().splitlines()
                state["problem"] = err[-1] if err else "adb stopped"
                time.sleep(1.0)
                continue
            first, _, data = res.stdout.partition(b"\n")
            try:
                size = int(first.strip())
            except ValueError:
                state["problem"] = first.decode(errors="replace")[:90]
                time.sleep(1.0)
                continue
            if size < offset:          # the file was started again: a new run
                offset, partial = 0, ""
                continue
            offset += len(data)
            text = partial + data.decode(errors="replace")
            lines = text.split("\n")
            partial = lines.pop()      # last piece may be half a line; keep it for next time
            follow(lines)
            time.sleep(0.1)

    def follow(lines):
        for line in lines:
            state["problem"] = ""
            line = line.strip()
            if not line:
                continue
            if line.startswith("time_s"):
                with lock:
                    buf.clear()
                    state["header"] = line.split(",")
                continue
            if state["header"] is None:
                state["header"] = "time_s,step,trial,target,speed,kalman,volts,event".split(",")
            parts = line.split(",")
            if len(parts) != len(state["header"]):
                continue
            r = parse_row(dict(zip(state["header"], parts)))
            if r["t"] is None or r["speed"] is None:
                continue
            with lock:
                if buf and r["t"] < buf[-1]["t"]:
                    buf.clear()   # a new run started
                buf.append(r)
                while buf and buf[-1]["t"] - buf[0]["t"] > window:
                    buf.popleft()
                state["step"], state["trial"] = r["step"], r["trial"]

    threading.Thread(target=reader, daemon=True).start()

    fig, (ax, axv) = plt.subplots(2, 1, figsize=(11, 6), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
    l_speed, = ax.plot([], [], color=SPEED, label="speed")
    l_target, = ax.plot([], [], color=TARGET, linestyle="--", linewidth=1, label="target")
    l_kal, = ax.plot([], [], color=KALMAN, linewidth=1, label="Kalman estimate")
    l_volts, = axv.plot([], [], color=VOLTS, linewidth=1)
    ax.set_ylabel("wheel speed (TPS)")
    axv.set_ylabel("volts sent")
    axv.set_xlabel("time since START (s)")
    ax.legend(loc="lower right", ncol=3)
    title = fig.suptitle("Waiting for the robot... (INIT and START the tuner)", x=0.01, ha="left", color=INK)

    def update(_):
        with lock:
            rows = list(buf)
            step, trial, problem = state["step"], state["trial"], state["problem"]
        if not rows:
            if problem:
                title.set_text("Waiting... adb says: %s\n(robot plugged in by USB? new tuner code deployed and INIT pressed?)" % problem[:90])
            return
        for line, field in ((l_speed, "speed"), (l_target, "target"), (l_kal, "kalman"), (l_volts, "volts")):
            line.set_data(*xy(rows, field))
        t1 = rows[-1]["t"]
        ax.set_xlim(max(0, t1 - window), max(window, t1))
        sp = [r["speed"] for r in rows] + [r["target"] for r in rows if r["target"] is not None]
        ax.set_ylim(min(0, min(sp)) - 50, max(sp) + 100)
        vs = [r["volts"] for r in rows if r["volts"] is not None]
        axv.set_ylim(min([0] + vs) - 0.5, max([12] + vs) + 0.5)
        last = rows[-1]
        title.set_text("%s   %s   speed %.0f TPS%s" % (step, trial, last["speed"],
                       "   target %.0f" % last["target"] if last["target"] is not None else ""))

    from matplotlib.animation import FuncAnimation
    anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841 (must stay referenced)
    print("Live graph open. When you're done, press STOP on the Driver Station and close the graph window.")
    plt.show()


def dashboard(args):
    """FTC Dashboard through the USB cable, so the computer can stay on normal Wi-Fi."""
    for port in ("8080", "8000"):   # 8080 = the page, 8000 = the live data
        subprocess.call(adb_cmd(args.serial) + ["forward", "tcp:" + port, "tcp:" + port])
    url = "http://localhost:8080/dash"
    print("FTC Dashboard:", url)
    open_thing(url)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--live", action="store_true", help="live plot while the tuner runs")
    ap.add_argument("--file", help="plot this CSV instead of pulling it from the robot")
    ap.add_argument("--serial", help="adb device serial, if more than one device is connected")
    ap.add_argument("--dashboard", action="store_true", help="open FTC Dashboard over USB")
    ap.add_argument("--seconds", type=float, default=10, help="how many seconds the live plot shows (default 10)")
    a = ap.parse_args()
    if a.dashboard:
        dashboard(a)
    elif a.live:
        live(a)
    else:
        after_run(a)
