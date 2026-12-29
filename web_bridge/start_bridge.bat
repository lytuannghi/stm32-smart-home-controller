@echo off
setlocal
set "PORT=%~1"
if "%PORT%"=="" set "PORT=COM7"
python -u "%~dp0bridge_server.py" --port "%PORT%" --baud 9600 --web-port 8081
endlocal
