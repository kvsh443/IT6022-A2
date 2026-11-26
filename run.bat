@echo off
docker info >nul 2>&1
if %errorlevel%==0 goto run
echo Starting Docker Desktop
start "" "C:\Program Files\Docker\Docker\Docker Desktop.exe"
set /a tries=0
:wait
timeout /t 5 /nobreak >nul
docker info >nul 2>&1
if %errorlevel%==0 goto run
set /a tries+=1
if %tries% lss 36 goto wait
echo Docker did not start within 3 minutes
exit /b 1
:run
powershell -ExecutionPolicy Bypass -File "%~dp0tb3_nav_eval\scripts\demo.ps1" -World topo -Patrol false -Extra "start_node:=5 goal_node:=18"
