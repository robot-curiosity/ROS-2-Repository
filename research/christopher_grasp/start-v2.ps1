param([string]$Run='runs/v2-bounded', [double]$Hours=8, [string]$EndTime='', [switch]$Resume)
$ErrorActionPreference='Stop'
$taskRoot=$PSScriptRoot
$taskPython=Join-Path $taskRoot '.venv/Scripts/python.exe'
$taskRun=Join-Path $taskRoot $Run
if ((Test-Path (Join-Path $taskRun 'manifest.json')) -and -not $Resume) {
    throw 'Existing run requires explicit -Resume; logs and live training will not be overwritten.'
}
New-Item -ItemType Directory -Force -Path $taskRun | Out-Null
$taskArgs=@('-u','-m','so101_rl_v2.supervise','--run',$Run,'--hours',$Hours,'--eval-reserve','1500')
if ($EndTime) { $taskArgs+=@('--end-time',$EndTime) }
if ($Resume) { $taskArgs+='--resume' }
$taskProcess=Start-Process -FilePath $taskPython -ArgumentList $taskArgs -WorkingDirectory $taskRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $taskRun 'supervisor.out.log') -RedirectStandardError (Join-Path $taskRun 'supervisor.err.log') -PassThru
Write-Output "V2 supervisor launcher PID: $($taskProcess.Id); run: $taskRun"
