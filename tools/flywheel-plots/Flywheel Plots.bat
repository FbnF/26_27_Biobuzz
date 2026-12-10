@echo off
REM Double-click this file to watch the flywheel live, then save the graphs when you close the window.
REM Keep it in the same folder as plot_flywheel.py. The graphs are saved on the Desktop in flywheel_plots.
setlocal
set "HERE=%~dp0"
set "VENV=%USERPROFILE%\flyplot"

REM The real Desktop folder (it can be inside OneDrive)
set "OUT="
for /f "usebackq delims=" %%D in (`powershell -NoProfile -Command "[Environment]::GetFolderPath('Desktop')"`) do set "OUT=%%D"
if not defined OUT set "OUT=%USERPROFILE%\Desktop"
cd /d "%OUT%"

if not exist "%HERE%plot_flywheel.py" (
    echo plot_flywheel.py must be in the same folder as this file.
    pause
    exit /b 1
)

REM First time only: a private Python with matplotlib (about a minute).
if exist "%VENV%\Scripts\python.exe" goto havevenv
echo First-time setup: making a Python environment...
call :makevenv
if exist "%VENV%\Scripts\python.exe" goto havevenv
REM No Python on this computer: install it with winget (built into Windows 10 and 11).
echo Python isn't installed. Installing it now (a few minutes, may ask for permission)...
winget install -e --id Python.Python.3.12 --scope user --accept-source-agreements --accept-package-agreements
call :makevenv
if exist "%VENV%\Scripts\python.exe" goto havevenv
echo.
echo Couldn't install Python by itself. Install it from https://www.python.org/downloads/
echo and tick "Add python.exe to PATH" in the installer. Then double-click this file again.
pause
exit /b 1
:havevenv
"%VENV%\Scripts\python.exe" -c "import matplotlib" >nul 2>&1
if errorlevel 1 (
    echo First-time setup: installing the graphing library...
    "%VENV%\Scripts\python.exe" -m pip install -q matplotlib
    if errorlevel 1 (
        echo Setup failed. Send a screenshot of this window to your coach.
        pause
        exit /b 1
    )
)

echo.
echo   1^) Plug the robot into this computer with USB.
echo   2^) On the Driver Station: pick Flywheel Auto Tune (1 motor or 2 motors^), press INIT, then START.
echo   3^) Watch the graph. When you're done shooting, press STOP and close the graph window.
echo.
"%VENV%\Scripts\python.exe" "%HERE%plot_flywheel.py" --live
if errorlevel 1 (
    pause
    exit /b 1
)

echo.
echo Saving the graphs...
"%VENV%\Scripts\python.exe" "%HERE%plot_flywheel.py"
echo.
echo Done.
pause
exit /b 0

:makevenv
REM Try every usual place Python lives (a fresh install isn't on PATH until a new window).
py -3 -m venv "%VENV%" >nul 2>&1
if exist "%VENV%\Scripts\python.exe" exit /b 0
python -m venv "%VENV%" >nul 2>&1
if exist "%VENV%\Scripts\python.exe" exit /b 0
for /d %%P in ("%LOCALAPPDATA%\Programs\Python\Python3*") do (
    if not exist "%VENV%\Scripts\python.exe" "%%P\python.exe" -m venv "%VENV%" >nul 2>&1
)
exit /b 0
