@echo off
cd /d "%~dp0"
py -3.12 -m unittest discover -s pc\tests -v
if errorlevel 1 goto :fail
py -3.12 pc\static_check.py
if errorlevel 1 goto :fail
echo.
echo ALL LOCAL CHECKS PASSED
pause
exit /b 0
:fail
echo.
echo LOCAL CHECKS FAILED
pause
exit /b 1
