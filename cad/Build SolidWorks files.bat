@echo off
rem Builds the workcell parts and the assembly in SOLIDWORKS. Save your open work in SOLIDWORKS first.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_solidworks.ps1"
pause
