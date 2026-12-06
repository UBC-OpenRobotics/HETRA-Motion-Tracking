@echo off
powershell.exe -NoLogo -NoProfile -NoExit -ExecutionPolicy Bypass -File "%~dp0RunTrackingValidation.ps1" %*
