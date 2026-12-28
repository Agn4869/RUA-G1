@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo Connecting to G1...
"C:\ProgramData\anaconda3\python.exe" -B -X utf8 "agent\live_agent.py" --host G1
pause
