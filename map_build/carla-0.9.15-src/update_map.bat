@echo off
setlocal
REM =====================================================================
REM  update_map.bat  <MapName>
REM
REM  One-shot pipeline: RoadRunner export -> map selectable in launcher.
REM
REM  Steps:
REM    0) pull <MapName>.fbx/.xodr/... from the RoadRunner Exports folder
REM       into Import\<MapName>\   (only when the export is newer)
REM    1) import   (fbx + xodr -> editor assets)
REM    2) place ALL buildings into the level
REM       + fix see-through RoadRunner sign faces / leaves (fix_rr_materials.py)
REM       + subdivided collision for terrain with ~1 km long triangles, which
REM         PhysX collides with inaccurately (fix_terrain_collision.py, Blender)
REM       + LODs / cull distances / no small-prop shadows for instanced props
REM         (RRInstances_ HISM actors only, optimize_instances.py)
REM    3) cook     (make package; old zip kept as *.prev backup)
REM    4) deploy into WindowsNoEditor -> experiment_launcher.py sees it
REM
REM  Example:   update_map.bat Map_v1
REM             update_map.bat Map_v1 deploy   (only step 4, latest cooked zip)
REM             update_map.bat Map_v1 recook   (no re-import: steps 2b, 2c, 2d, 3, 4)
REM  set NO_DEPLOY=1 to stop after the cook (deploy later with the deploy mode).
REM  set KEEP_CARLA=1 first to leave a running CARLA server alone; the deploy
REM  step always stops (without killing anything) if CARLA is still running.
REM =====================================================================
if "%~1"=="" (
  echo Usage: update_map.bat ^<MapName^>
  echo    e.g. update_map.bat Map_v1
  exit /b 1
)
set "MAP=%~1"
set "SRC=C:\Users\28984\Desktop\Project\carla_ori_code\carla-0.9.15-src"
set "UE4_ROOT=C:\Users\28984\Desktop\Project\carla_ori_code\CarlaUE\CarlaUE4"
set "CONDA_PY=C:\Users\28984\anaconda3\envs\simulator_3.9\python.exe"
set "TARGET=C:\Users\28984\Desktop\Project\aggressive_driving\carla_0.9.15\WindowsNoEditor"
set "RR_EXPORTS=C:\Users\28984\Desktop\Project\aggressive_driving\Experiment_v2_maps\New RoadRunner Project\Exports"
set "UE4EDITOR=%UE4_ROOT%\Engine\Binaries\Win64\UE4Editor.exe"
set "UPROJECT=%SRC%\Unreal\CarlaUE4\CarlaUE4.uproject"
set "BUILDDIR=%SRC%\Build\UE4Carla"
if /I "%~2"=="deploy" goto :deploy_only

echo ============================================================
echo  UPDATE MAP: %MAP%
echo ============================================================

echo.
echo [0/4] Syncing RoadRunner export into Import\%MAP% (only if newer) ...
if exist "%RR_EXPORTS%\%MAP%.fbx" (
  if not exist "%SRC%\Import\%MAP%" mkdir "%SRC%\Import\%MAP%"
  for %%E in (fbx xodr rrdata.xml geojson) do (
    if exist "%RR_EXPORTS%\%MAP%.%%E" xcopy /D /Y "%RR_EXPORTS%\%MAP%.%%E" "%SRC%\Import\%MAP%\" >nul
  )
) else (
  echo     [note] no %MAP%.fbx in "%RR_EXPORTS%"
  echo            skipping auto-sync, using whatever is already in Import\%MAP%\
)
if not exist "%SRC%\Import\%MAP%\%MAP%.fbx" (
  echo [ERROR] %SRC%\Import\%MAP%\%MAP%.fbx not found.
  echo         Export from RoadRunner ^(File ^> Export ^> CARLA^) first.
  exit /b 1
)
for %%F in ("%SRC%\Import\%MAP%\%MAP%.fbx") do echo     using %%~nxF  [%%~tF]

REM --- Visual Studio env (needed by make package) ---
call "C:\Program Files (x86)\Microsoft Visual Studio\2019\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 ( echo [ERROR] vcvars64 failed & exit /b 1 )

REM --- free any editor/server locks (only editors of THIS project) ---
call :stop_carla_editors
if defined KEEP_CARLA (
  echo     KEEP_CARLA set: leaving any running CARLA server alone
) else (
  taskkill /F /IM CarlaUE4.exe  >nul 2>&1
)
if /I "%~2"=="recook" goto :recook

REM --- clean stale Import JSONs so auto-detection picks up THIS map ---
for %%F in ("%SRC%\Import\*.json") do (
  if /I not "%%~nxF"=="roadpainter_decals.json" del /F /Q "%%F"
)

REM --- a leftover editor copy blocks ImportAssets ("already a map file
REM     with this name"); buildings are re-placed in step 2 -> safe to drop
if exist "%SRC%\Unreal\CarlaUE4\Content\%MAP%" (
  echo     removing previous editor assets Content\%MAP% ...
  rmdir /S /Q "%SRC%\Unreal\CarlaUE4\Content\%MAP%"
)
cd /d "%SRC%"

echo.
echo [1/4] Importing %MAP% (fbx + xodr -> editor assets) ...
REM --- ISOLATE the target map. CARLA's Import.py imports EVERY map folder it
REM     finds under Import\ (regardless of --package) and merges them ALL into
REM     this one package -- e.g. cooking Highway_v1 was also pulling in Map_v1,
REM     doubling the assets and re-adding Map_v1's deleted roads/bridge.
REM     Stash the other map folders out so ONLY %MAP% gets imported.
set "STASH=%SRC%\_import_stash"
if exist "%STASH%" rmdir /S /Q "%STASH%"
mkdir "%STASH%"
for /D %%D in ("%SRC%\Import\*") do (
  if /I not "%%~nxD"=="%MAP%" move "%%D" "%STASH%\" >nul 2>&1
)
"%CONDA_PY%" "%SRC%\Util\BuildTools\Import.py" --package=%MAP%
set "IMPORT_RC=%ERRORLEVEL%"
REM --- restore the stashed maps no matter what happened ---
for /D %%D in ("%STASH%\*") do move "%%D" "%SRC%\Import\" >nul 2>&1
rmdir /S /Q "%STASH%" 2>nul
if not "%IMPORT_RC%"=="0" ( echo [ERROR] import failed & exit /b 1 )

echo.
echo [2/4] Placing ALL buildings into the level ...
set "CARLA_MAP_NAME=%MAP%"
"%UE4EDITOR%" "%UPROJECT%" -run=pythonscript -script="%SRC%\place_buildings.py" -unattended -nosplash -nopause
REM commandlet exit code is unreliable; cook below will surface real problems.
call :stop_carla_editors

:recook
set "CARLA_MAP_NAME=%MAP%"
echo.
echo [2b/4] Fixing RoadRunner materials, thin-mesh distance fields, missing assets ...
"%UE4EDITOR%" "%UPROJECT%" -run=pythonscript -script="%SRC%\fix_rr_materials.py" -unattended -nosplash -nopause
call :stop_carla_editors

echo.
echo [2c/4] Subdivided collision for long-triangle terrain (start-ramp bump) ...
set "CARLA_SRC=%SRC%"
if not defined BLENDER_EXE set "BLENDER_EXE=C:\Program Files\Blender Foundation\Blender 5.2\blender.exe"
if not exist "%BLENDER_EXE%" echo     [WARN] Blender not found at "%BLENDER_EXE%" - terrain collision NOT fixed
"%UE4EDITOR%" "%UPROJECT%" -run=pythonscript -script="%SRC%\fix_terrain_collision.py" -unattended -nosplash -nopause
call :stop_carla_editors

echo.
echo [2d/4] LODs, cull distances and shadow flags for instanced props (HISM) ...
"%UE4EDITOR%" "%UPROJECT%" -run=pythonscript -script="%SRC%\optimize_instances.py" -unattended -nosplash -nopause
call :stop_carla_editors

echo.
echo [3/4] Cooking %MAP% ...
REM Back up the previous zip AND make sure any zip found after the cook is
REM freshly built -- never silently deploy a stale one.
for %%Z in ("%BUILDDIR%\%MAP%_*.zip") do move /Y "%%Z" "%%Z.prev" >nul
cd /d "%SRC%"
make package ARGS="--packages=%MAP%"
if errorlevel 1 ( echo [ERROR] cook failed & exit /b 1 )
set "ZIP="
for /f "delims=" %%Z in ('dir /b /od "%BUILDDIR%\%MAP%_*.zip" 2^>nul') do set "ZIP=%BUILDDIR%\%%Z"
if not defined ZIP (
  echo [ERROR] cook reported success but produced no %MAP%_*.zip in %BUILDDIR%
  exit /b 1
)
echo     cooked: %ZIP%
if defined NO_DEPLOY (
  echo     NO_DEPLOY set: nothing deployed. Later run:  update_map.bat %MAP% deploy
  exit /b 0
)
goto :deploy

:deploy_only
set "ZIP="
for /f "delims=" %%Z in ('dir /b /od "%BUILDDIR%\%MAP%_*.zip" 2^>nul') do set "ZIP=%BUILDDIR%\%%Z"
if not defined ZIP ( echo [ERROR] no cooked %MAP%_*.zip in %BUILDDIR% & exit /b 1 )
echo     deploy only: %ZIP%

:deploy
echo.
echo [4/4] Deploying %MAP% to WindowsNoEditor ...
tasklist /FI "IMAGENAME eq CarlaUE4-Win64-Shipping.exe" /FO CSV /NH 2>nul | "%SystemRoot%\System32\find.exe" /I "CarlaUE4-Win64-Shipping.exe" >nul
if not errorlevel 1 (
  echo [STOP] CARLA is running and locks the map files. Nothing was deployed.
  echo        Cooked zip is ready: %ZIP%
  echo        Close CARLA, then run:  update_map.bat %MAP% deploy
  exit /b 2
)
if exist "%TARGET%\CarlaUE4\Content\%MAP%" rmdir /S /Q "%TARGET%\CarlaUE4\Content\%MAP%"
if exist "%TARGET%\CarlaUE4\Content\Carla\Maps\%MAP%" rmdir /S /Q "%TARGET%\CarlaUE4\Content\Carla\Maps\%MAP%"
tar -xzf "%ZIP%" -C "%TARGET%" "CarlaUE4/"
if errorlevel 1 ( echo [ERROR] deploy extract failed & exit /b 1 )
if not exist "%TARGET%\CarlaUE4\Content\%MAP%\Maps\%MAP%\%MAP%.umap" (
  echo [ERROR] extracted, but %MAP%.umap missing under %TARGET%\CarlaUE4\Content\%MAP%\Maps\%MAP%\
  exit /b 1
)

echo.
echo ============================================================
echo  DONE: %MAP% synced, imported, buildings placed, cooked, deployed.
echo  Start CARLA, open experiment_launcher.py, pick "%MAP%".
echo ============================================================
endlocal
goto :eof

:stop_carla_editors
REM Stop UE4 editors/commandlets that have CarlaUE4.uproject open. A plain
REM "taskkill /IM UE4Editor.exe" would also close unrelated UE4 projects.
powershell -NoProfile -Command "Get-CimInstance Win32_Process | Where-Object { $_.Name -like 'UE4Editor*' -and $_.CommandLine -like '*CarlaUE4.uproject*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }" >nul 2>&1
exit /b 0
