@echo off
rem Builds the camera, its stand and a second workcell assembly with them in SOLIDWORKS. Save your open work in SOLIDWORKS first.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_solidworks.ps1" -Data solidworks_camera_data.txt -Assembly CS113_Workcell_Camera_Assembly
pause
