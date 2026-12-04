@echo off
if "%~1"=="" (
    echo Usage: _run_package.bat ^<MapName^>
    echo Example: _run_package.bat Moajjem_v1
    exit /b 1
)
echo === Setting up Visual Studio 2019 x64 environment ===
call "C:\Program Files (x86)\Microsoft Visual Studio\2019\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 (
    echo ERROR: vcvars64.bat failed
    exit /b 1
)
set UE4_ROOT=C:\Users\28984\Desktop\Project\carla_ori_code\CarlaUE\CarlaUE4
cd /d C:\Users\28984\Desktop\Project\carla_ori_code\carla-0.9.15-src
echo === Packaging "%~1" ===
make package ARGS="--packages=%~1"
echo === make package exit code: %ERRORLEVEL% ===
