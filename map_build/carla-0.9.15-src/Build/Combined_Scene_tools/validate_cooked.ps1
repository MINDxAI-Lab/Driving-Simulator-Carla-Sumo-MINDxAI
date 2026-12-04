$ErrorActionPreference='Stop'
$td=$PSScriptRoot
$src=Split-Path (Split-Path $td)
$py='C:\Users\28984\anaconda3\envs\simulator_3.9\python.exe'
Set-Location $src
$map='Combined_Scene'
$rt=Join-Path $src 'Build\Combined_Scene_Runtime\WindowsNoEditor'
$zip=Join-Path $src 'Build\UE4Carla\Combined_Scene_0.9.15-dirty.zip'
$cook=Join-Path $td 'cook.log'
while (!(Test-Path -LiteralPath $zip) -or !(Test-Path -LiteralPath $cook) -or !((Get-Content $cook -Tail 12) -match 'ZIP created at|Compress carla project exported')) { Start-Sleep -Seconds 5 }
Add-Type -AssemblyName System.IO.Compression.FileSystem
$navPath='CarlaUE4/Content/Combined_Scene/Maps/Combined_Scene/Nav/Combined_Scene.bin'
$z=[IO.Compression.ZipFile]::OpenRead($zip)
$hasNav=$null -ne $z.GetEntry($navPath)
$z.Dispose()
if(!$hasNav){
  $nav=Join-Path $src 'Unreal\CarlaUE4\Content\Combined_Scene\Maps\Combined_Scene\Nav\Combined_Scene.bin'
  while (!(Test-Path -LiteralPath $nav)){Start-Sleep -Seconds 5}
  $pd=Join-Path $src 'Build\UE4Carla\Combined_Scene_0.9.15-dirty'
  $dest=Join-Path $pd $navPath
  New-Item -ItemType Directory -Force -Path (Split-Path $dest) | Out-Null
  Copy-Item -LiteralPath $nav -Destination $dest
  Push-Location $pd
  try { & 'C:\Program Files\7-Zip\7z.exe' a -tzip $zip $navPath > $null; if($LASTEXITCODE){throw 'Adding navigation to ZIP failed'} } finally { Pop-Location }
}
& $py (Join-Path $td 'deploy_check.py')
if($LASTEXITCODE){throw 'Cooked archive failed validation'}
if([Net.NetworkInformation.IPGlobalProperties]::GetIPGlobalProperties().GetActiveTcpListeners() | Where-Object Port -In 2650,2651,2652){throw 'Test port occupied'}
$exe=Join-Path $rt 'CarlaUE4\Binaries\Win64\CarlaUE4-Win64-Shipping.exe'
$p=Start-Process -FilePath $exe -WorkingDirectory $rt -ArgumentList @('-carla-rpc-port=2650','-quality-level=Low','-RenderOffScreen','-nosound','-unattended','-nosplash') -WindowStyle Hidden -PassThru
try{
 & $py -u (Join-Path $td 'verify_runtime.py') > (Join-Path $td 'driving.log') 2>&1
 if($LASTEXITCODE){throw 'Runtime verification failed'}
}finally{
  if(!$p.HasExited -and $p.Path -eq $exe){Stop-Process -Id $p.Id}
}
Get-Content (Join-Path $td 'runtime_verified.json')
