#!/bin/bash
# Double-click this file to watch the flywheel live, then save the graphs when you close the window.
# Keep it in the same folder as plot_flywheel.py. The graphs are saved on the Desktop in flywheel_plots.

HERE="$(cd "$(dirname "$0")" && pwd)"   # the folder this file is in (e.g. the repo's tools folder)
VENV="$HOME/flyplot"
OUT="$HOME/Desktop"                      # graphs and logs go on the Desktop, never into the repo
cd "$OUT" || exit 1

if [ ! -f "$HERE/plot_flywheel.py" ]; then
    echo "plot_flywheel.py must be in the same folder as this file."
    read -n 1 -s -r -p "Press any key to close." ; exit 1
fi

# First time only: a private Python with matplotlib (about a minute).
if [ ! -x "$VENV/bin/python" ] || ! "$VENV/bin/python" -c "import matplotlib" 2>/dev/null; then
    echo "First-time setup: installing Python's graphing library (about a minute)..."
    echo "(If a window asks to install \"command line developer tools\", click Install, wait, then double-click this file again.)"
    rm -rf "$VENV"
    python3 -m venv "$VENV" && "$VENV/bin/pip" install -q matplotlib || {
        rm -rf "$VENV"
        echo "Setup failed. Send a screenshot of this window to your coach."
        read -n 1 -s -r -p "Press any key to close." ; exit 1
    }
fi

echo ""
echo "  1) Plug the robot into this computer with USB."
echo "  2) On the Driver Station: pick Flywheel Auto Tune (1 motor or 2 motors), press INIT, then START."
echo "  3) Watch the graph. When you're done shooting, press STOP and close the graph window."
echo ""
"$VENV/bin/python" "$HERE/plot_flywheel.py" --live || { read -n 1 -s -r -p "Press any key to close." ; exit 1; }

echo ""
echo "Saving the graphs..."
"$VENV/bin/python" "$HERE/plot_flywheel.py"
echo ""
read -n 1 -s -r -p "Done. Press any key to close this window."
