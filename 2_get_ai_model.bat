@echo off
rem Downloads the pretrained TinyCast weights and creates tinycast_weights.h
cd /d "%~dp0"
where py >nul 2>nul && (py -3 tools\get_tinycast.py) || (python tools\get_tinycast.py)
pause
