$ErrorActionPreference='Stop'
$src=(Get-Location).Path
$map='Combined_Scene'
$toolsDir=Join-Path $src 'Build\Combined_Scene_tools'
$env:UE4_ROOT=(Resolve-Path '..\CarlaUE\CarlaUE4').Path
$env:CARLA_MAP_NAME=$map
$env:CARLA_SRC=$src
$env:PYTHONUNBUFFERED='1'
Set-Item Env:UE-LocalDataCachePath (Join-Path $toolsDir 'DDC')
$python='C:\Users\28984\anaconda3\envs\simulator_3.9\python.exe'
& $python (Join-Path $toolsDir 'import_target.py') > (Join-Path $toolsDir 'import_verified.log') 2>&1
if($LASTEXITCODE -ne 0){throw 'Target import failed'}
$project=(Resolve-Path 'Unreal\CarlaUE4\CarlaUE4.uproject').Path
$script=Join-Path $toolsDir 'finish_map.py'
$log=Join-Path $toolsDir 'finish.log'
$p=Start-Process -FilePath (Join-Path $env:UE4_ROOT 'Engine\Binaries\Win64\UE4Editor.exe') -WorkingDirectory $src -ArgumentList @($project,'/Game/Combined_Scene/Maps/Combined_Scene/Combined_Scene',"-ExecutePythonScript=$script","-abslog=$log",'-unattended','-nosplash','-nopause','-RenderOffScreen','-NoSound','-NoRestoreOpenAssetTabs') -WindowStyle Hidden -PassThru
$p.WaitForExit()
if(!(Test-Path (Join-Path $toolsDir 'placement_verified.json'))){throw 'Placement verification failed'}
if(Test-Path (Join-Path $toolsDir 'Combined_Scene.bin')){
  $nav=Join-Path $src 'Unreal\CarlaUE4\Content\Combined_Scene\Maps\Combined_Scene\Nav'
  New-Item -Path $nav -ItemType Directory -Force | Out-Null
  Copy-Item -LiteralPath (Join-Path $toolsDir 'Combined_Scene.bin') -Destination $nav -Force
}
& cmd /d /c '_run_package.bat Combined_Scene > Build\Combined_Scene_tools\cook.log 2>&1'
$zip=Get-ChildItem Build\UE4Carla -Filter 'Combined_Scene_*.zip'
if(!$zip){throw 'Cook did not produce a zip'}
$zip | Select-Object Name,Length
