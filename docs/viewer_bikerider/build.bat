@echo off
cd /d "%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -File convert_trajectory.ps1 -BinFile models\trajectory.bin -XmlFile models\trackbikeDyMA.xml
if errorlevel 1 (pause & exit /b 1)
start "" index.html
