@echo off
setlocal
python "%~dp0scripts\usv_cli.py" %*
exit /b %ERRORLEVEL%
