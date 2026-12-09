@echo off
setlocal EnableDelayedExpansion
:: flash_sd.bat - Windows entry point for provisioning the drone Pi SD card.
::
:: Requires: Windows 10 1803+ (curl.exe, tar.exe, PowerShell 5+), run as Admin.
:: An .xz decompressor is needed for the downloaded image: xz.exe, 7-Zip, or
:: Python. Pass a pre-decompressed .img via --image to skip decompression.
::
:: Usage:
::   tools\flash_sd.bat                              list removable disks
::   tools\flash_sd.bat --disk 3 --yes               flash disk 3 (defaults)
::   tools\flash_sd.bat --disk 3 --laptop-ip 192.168.1.23 --yes
::   tools\flash_sd.bat --disk 3 --image %USERPROFILE%\Downloads\raspios.img.xz
::
:: Options:
::   --disk N         target disk number (from the list)
::   --image PATH     local .img or .img.xz (default: download latest Lite arm64)
::   --laptop-ip IP   baked into FIRST_BOOT.md receiver examples
::   --hostname NAME  first-boot Pi hostname (default: dronepi)
::   --user NAME      first-boot user (default: pi)
::   --password PW    first-boot password (default: raspberry; CHANGE IT)
::   --yes            skip the confirmation prompt

set "DISK=-1"
set "IMAGE="
set "LAPTOP_IP=<LAPTOP_IP>"
set "PI_HOSTNAME=dronepi"
set "USERNAME=pi"
set "PASSWORD=raspberry"
set "YES=0"

:parse
if "%~1"=="" goto :done_parse
if /i "%~1"=="--disk"       ( set "DISK=%~2"      & shift & shift & goto :parse )
if /i "%~1"=="--image"      ( set "IMAGE=%~2"     & shift & shift & goto :parse )
if /i "%~1"=="--laptop-ip"  ( set "LAPTOP_IP=%~2" & shift & shift & goto :parse )
if /i "%~1"=="--hostname"   ( set "PI_HOSTNAME=%~2" & shift & shift & goto :parse )
if /i "%~1"=="--user"       ( set "USERNAME=%~2"  & shift & shift & goto :parse )
if /i "%~1"=="--password"   ( set "PASSWORD=%~2"  & shift & shift & goto :parse )
if /i "%~1"=="--yes"        ( set "YES=1"          & shift & goto :parse )
if /i "%~1"=="-h"           goto :usage
if /i "%~1"=="--help"       goto :usage
echo Unknown option: %~1 >&2
goto :usage
:done_parse

:: ── no arguments: list disks and exit ────────────────────────────────────────
if "%DISK%"=="-1" (
    echo Removable USB/SD disks:
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash_sd.ps1" list
    echo.
    echo Re-run with --disk N to flash a disk.
    exit /b 0
)

:: ── check Admin ──────────────────────────────────────────────────────────────
net session >nul 2>&1
if errorlevel 1 (
    echo ABORT: run from an elevated Command Prompt ^(right-click -^> Run as administrator^) >&2
    exit /b 1
)

:: ── describe target ──────────────────────────────────────────────────────────
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash_sd.ps1" describe -Disk %DISK%
if errorlevel 1 exit /b 1

:: ── resolve / download image ─────────────────────────────────────────────────
set "IMG_PATH=%IMAGE%"
set "TEMP_IMG="

if "%IMG_PATH%"=="" (
    set "IMG_XZ=%TEMP%\raspios-lite-arm64-latest.img.xz"
    set "IMG_RAW=%TEMP%\raspios-lite-arm64-latest.img"
    set "IMG_URL=https://downloads.raspberrypi.com/raspios_lite_arm64_latest"

    if not exist "!IMG_XZ!" (
        echo Downloading Raspberry Pi OS Lite arm64 ...
        curl.exe -L --progress-bar -o "!IMG_XZ!" "!IMG_URL!"
        if errorlevel 1 ( echo ABORT: download failed >&2 & exit /b 1 )
    ) else (
        echo Using cached: !IMG_XZ!
    )
    set "IMG_PATH=!IMG_XZ!"
    set "TEMP_IMG=!IMG_XZ!"
)

:: ── decompress .xz if needed ─────────────────────────────────────────────────
set "FINAL_IMG=%IMG_PATH%"
echo %IMG_PATH% | findstr /i "\.xz$" >nul 2>&1
if not errorlevel 1 (
    set "RAW_PATH=%IMG_PATH:~0,-3%"
    if "!RAW_PATH:~-4!"==".img" (
        if not exist "!RAW_PATH!" (
            echo Decompressing image ...
            :: try xz.exe
            where xz >nul 2>&1
            if not errorlevel 1 (
                xz -dk "!IMG_PATH!"
                set "FINAL_IMG=!RAW_PATH!"
                goto :decompressed
            )
            :: try Python
            python -c "import lzma,shutil,sys; shutil.copyfileobj(lzma.open(sys.argv[1],'rb'),open(sys.argv[2],'wb'))" "!IMG_PATH!" "!RAW_PATH!" 2>nul
            if not errorlevel 1 ( set "FINAL_IMG=!RAW_PATH!" & goto :decompressed )
            :: try 7-Zip
            where 7z >nul 2>&1
            if not errorlevel 1 (
                7z e -o"%TEMP%" "!IMG_PATH!" >nul
                set "FINAL_IMG=!RAW_PATH!"
                goto :decompressed
            )
            echo ABORT: no .xz decompressor found (install xz, 7-Zip, or Python) >&2
            exit /b 1
        ) else (
            set "FINAL_IMG=!RAW_PATH!"
        )
    )
)
:decompressed

:: ── confirmation ─────────────────────────────────────────────────────────────
if "%YES%"=="0" (
    echo.
    echo WARNING: ALL DATA ON DISK %DISK% WILL BE DESTROYED.
    echo.
    set /p "CONFIRM=Type the disk number to confirm [%DISK%]: "
    if not "!CONFIRM!"=="%DISK%" (
        echo Aborted.
        exit /b 1
    )
)

:: ── write image ──────────────────────────────────────────────────────────────
echo.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash_sd.ps1" write ^
    -Disk %DISK% -Image "!FINAL_IMG!"
if errorlevel 1 exit /b 1

:: ── build payload tarball ────────────────────────────────────────────────────
set "PAYLOAD=%TEMP%\drone_payload_%DISK%.tar.gz"
echo Building payload tarball ...
set "REPO_ROOT=%~dp0..\.."
:: exclude venv, pycache, runs, and the tarball itself
tar -czf "!PAYLOAD!" ^
    --exclude=".venv" --exclude="__pycache__" --exclude="runs" ^
    --exclude="*.pyc" ^
    -C "!REPO_ROOT!" . 2>nul
if errorlevel 1 (
    echo WARN: tar failed; payload will not be on the card >&2
    set "PAYLOAD="
)

:: ── provision boot partition ─────────────────────────────────────────────────
if defined PAYLOAD (
    if exist "!PAYLOAD!" (
        powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash_sd.ps1" provision ^
            -Disk %DISK% ^
            -User "%USERNAME%" ^
            -HostName "%PI_HOSTNAME%" ^
            -LaptopIp "%LAPTOP_IP%" ^
            -Payload "!PAYLOAD!"
        if errorlevel 1 exit /b 1
        del /f /q "!PAYLOAD!" 2>nul
    )
)

:: ── eject ────────────────────────────────────────────────────────────────────
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash_sd.ps1" eject -Disk %DISK%

echo.
echo Done. Insert the SD card into the Pi and power on.
echo SSH: ssh %USERNAME%@%PI_HOSTNAME%.local   (password: %PASSWORD%)
echo Follow ~/drone/FIRST_BOOT.md for the next steps.
exit /b 0

:usage
echo.
echo Usage: tools\flash_sd.bat [--disk N] [--laptop-ip IP] [--image PATH]
echo        [--hostname NAME] [--user NAME] [--password PW] [--yes]
echo.
echo No --disk: list removable USB/SD disks.
exit /b 1
