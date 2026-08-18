@echo off
cd /d "%~dp0"
python -m pc.plot_generator_code.plot_generator_gui
if errorlevel 1 pause
