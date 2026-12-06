@echo off
chcp 65001 >nul
rem 解释器与浏览器打开逻辑统一交给 start_webui.ps1，避免两处重复维护
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_webui.ps1" %*
if errorlevel 1 pause
