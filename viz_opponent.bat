@echo off
REM BIOBUZZ opponent visualizer - double-click to run.
REM (ASCII only: cmd.exe uses a legacy codepage, non-ASCII text in .bat
REM  can break parsing and produce "not recognized as an internal command".)
setlocal
cd /d "%~dp0"
rem UTF-8 console so the Chinese progress text is readable
chcp 65001 >nul 2>nul
set PYTHONIOENCODING=utf-8

set PY=python
where %PY% >nul 2>nul || set PY=py
where %PY% >nul 2>nul
if errorlevel 1 (
    echo [ERROR] Python not found in PATH. Install Python first.
    pause
    exit /b 1
)

echo ============================================================
echo   BIOBUZZ opponent visualizer
echo   default: counter_blocker, 6 frames -^> logs\opponent_viz.png
echo   usage:   viz_opponent.bat --opponent counter_poacher --seed 5
echo ============================================================
echo.

%PY% tools\viz_opponent.py %*
if errorlevel 1 (
    echo.
    echo [FAILED] see the message above.
    pause
    exit /b 1
)

pause
endlocal
