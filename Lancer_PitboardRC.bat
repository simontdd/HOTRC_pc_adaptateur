@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
title HotRC Driver - PitboardRC

echo ============================================================
echo   HotRC -^> PitboardRC Driver (Windows)
echo ============================================================
echo.

set "PY_CMD="
where py >nul 2>&1
if %errorlevel%==0 (
    py -3 --version >nul 2>&1
    if %errorlevel%==0 set "PY_CMD=py -3"
)
if "%PY_CMD%"=="" (
    where python >nul 2>&1
    if %errorlevel%==0 (
        python --version >nul 2>&1
        if %errorlevel%==0 set "PY_CMD=python"
    )
)

if "%PY_CMD%"=="" (
    echo [ERREUR] Python 3 n'est pas installe sur ce PC.
    echo.
    echo Deux options :
    echo   1. Mode SANS Python : utilisez "USB Direct" directement dans
    echo      la pastille HotRC de l'extension sur https://pitboardrc.com/podium/
    echo   2. Ou installez Python 3 depuis https://www.python.org/downloads/
    echo      (cochez "Add Python to PATH") puis relancez ce fichier.
    echo.
    pause
    exit /b 1
)

%PY_CMD% -c "import serial" >nul 2>&1
if not %errorlevel%==0 (
    echo Installation automatique de pyserial...
    %PY_CMD% -m pip install --user pyserial
    if not %errorlevel%==0 (
        echo [ERREUR] Impossible d'installer pyserial automatiquement.
        pause
        exit /b 1
    )
)

echo Demarrage du driver HotRC (fermez cette fenetre ou faites Ctrl+C pour quitter)...
echo.
%PY_CMD% tools\pitboard_driver.py %*
if not %errorlevel%==0 (
    echo.
    echo Le driver s'est arrete avec une erreur.
    pause
)
