@echo off
rem ---------------------------------------------------------------------------
rem  Launcher for build_ardurover_wsl.ps1
rem
rem  The ArduRover firmware is built INSIDE WSL. This shell only starts the
rem  PowerShell wrapper; waf is never invoked from cmd.exe or PowerShell.
rem
rem  The console is kept open at the end so failures stay readable:
rem    - always on a non-zero exit code
rem    - on success only when the script was launched by double-click
rem  Pass -NoPause to disable the prompt entirely (for automation).
rem
rem  This file is intentionally ASCII-only: cmd.exe reads .cmd files using the
rem  active console codepage, and non-ASCII text here would be garbled.
rem
rem  Examples:
rem      build_ardurover_wsl.cmd -CheckOnly
rem      build_ardurover_wsl.cmd
rem      build_ardurover_wsl.cmd -InstallPrereqs
rem      build_ardurover_wsl.cmd -Clean
rem      build_ardurover_wsl.cmd -RunSafetyHostTest -LaunchFlashingTool
rem ---------------------------------------------------------------------------
setlocal
chcp 65001 >nul

set "RC=0"
set "HOLD="
set "NOPAUSE="

rem Explorer runs a double-clicked .cmd as: cmd /c ""<path>\this.cmd" "
rem so the script name appears in %cmdcmdline% only in that case.
echo %cmdcmdline% | findstr /i /c:"%~nx0" >nul 2>nul && set "HOLD=1"

echo %* | findstr /i /c:"-NoPause" >nul 2>nul && set "NOPAUSE=1"

set "SCRIPT=%~dp0build_ardurover_wsl.ps1"
if not exist "%SCRIPT%" (
    echo [ERROR] wrapper script not found: "%SCRIPT%"
    set "RC=2"
    goto :finish
)

where powershell.exe >nul 2>nul
if errorlevel 1 (
    echo [ERROR] powershell.exe not found in PATH.
    set "RC=2"
    goto :finish
)

powershell.exe -NoProfile -NoLogo -ExecutionPolicy Bypass -File "%SCRIPT%" %*
set "RC=%ERRORLEVEL%"

if not "%RC%"=="0" (
    echo.
    echo [ERROR] firmware build script exited with code %RC%
    echo [INFO]  newest log: "%LOCALAPPDATA%\USV-Firmware-Build\logs"
    set "HOLD=1"
)

:finish
if defined NOPAUSE goto :done
if not defined HOLD goto :done
echo.
pause

:done
endlocal & exit /b %RC%
