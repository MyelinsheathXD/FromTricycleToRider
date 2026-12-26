@echo off
rem Drag your .bin recording onto this file, or copy it to models\trajectory.bin and double-click.
set "BIN=%~f1"
if "%~1"=="" set "BIN=%~dp0models\trajectory.bin"
cd /d "%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -File convert_trajectory.ps1 -BinFile "%BIN%" -XmlFile models\bikeDyMATarBreak.xml
if errorlevel 1 (pause & exit /b 1)
start "" index.html
pause
