@echo off
setlocal
rem Package the repository sketch for Arduino App Lab on Windows.
set "root=%~dp0.."
if not exist "%root%\build" mkdir "%root%\build" || exit /b 1
tar -a -c -f "%root%\build\radar-app.zip" -C "%root%\firmware\radar_app" app.yaml sketch python
if errorlevel 1 exit /b 1
echo %root%\build\radar-app.zip
