@echo off
cd /d "%~dp0"
where node >nul 2>nul
if errorlevel 1 (
  echo Node.js was not found. Install it or run SerialWeb.html in a browser that permits file writing.
  pause
  exit /b 1
)
node SerialWebLogger.js
if errorlevel 1 pause
