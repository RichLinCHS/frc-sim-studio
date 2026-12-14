@echo off
"%~dp0..\..\work\frc-env\Scripts\python.exe" "%~dp0web_server.py" %*
if errorlevel 1 pause
