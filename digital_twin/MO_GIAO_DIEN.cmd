@echo off
rem Opens the robot6dof digital twin from this laptop (needed for USB control in Chrome / Edge).
rem Keep this window open while you use the interface; close it to stop.
cd /d "%~dp0"
start "" http://127.0.0.1:8765/
python -m http.server 8765 --bind 127.0.0.1
