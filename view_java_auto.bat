@echo off
REM Run a FTC Java AUTO program with a live 3D window. Double-click to use.
REM (ASCII only: cmd.exe legacy codepage breaks parsing on non-ASCII text.)
setlocal
cd /d "%~dp0"
chcp 65001 >nul 2>nul
set PYTHONIOENCODING=utf-8

set PY=python
where %PY% >nul 2>nul || set PY=py
where %PY% >nul 2>nul
if errorlevel 1 (
    echo [ERROR] Python not found in PATH.
    pause
    exit /b 1
)

REM Defaults: DualShoot + AB config, 1x (pause/speed in the window).
set JAVA=examples\java\DualShoot.java
set CFG=examples\java\robot_config_AB.yaml
set SPEED=1
if not "%~1"=="" set JAVA=%1
if not "%~2"=="" set CFG=%2

echo ============================================================
echo   BIOBUZZ - live Java AUTO visualization
echo   program: %JAVA%
echo   config : %CFG%
echo   speed  : %SPEED%x  (P=pause, buttons/slider in window)
echo ============================================================
echo.

%PY% run_java_auto_view.py "%JAVA%" --config "%CFG%" --speed %SPEED% --hold-ticks 4
if errorlevel 1 (
    echo.
    echo [FAILED] see the message above.
    pause
    exit /b 1
)

echo.
echo Done.
pause
endlocal
