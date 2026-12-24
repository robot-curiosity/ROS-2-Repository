param(
    [string]$Run = 'runs/overnight',
    [double]$Hours = 8,
    [string]$EndTime = '2026-12-06T22:00:00-08:00',
    [switch]$Resume
)
$ErrorActionPreference = 'Stop'
$taskRoot = $PSScriptRoot
$taskPython = Join-Path $taskRoot '.venv/Scripts/python.exe'
$taskRunPath = [System.IO.Path]::GetFullPath((Join-Path $taskRoot $Run))
if (Test-Path (Join-Path $taskRunPath 'REWARD_AUDIT_HOLD')) {
    throw 'Run paused for confirmed reward bug. Preserve v1 artifacts; use a separately versioned experiment with fresh replay.'
}
New-Item -ItemType Directory -Force -Path $taskRunPath | Out-Null
$taskArguments = @('-u', 'supervise.py', '--run', $Run, '--hours', $Hours, '--end-time', $EndTime)
if ($Resume) { $taskArguments += '--resume' }
$taskProcess = Start-Process -FilePath $taskPython -ArgumentList $taskArguments -WorkingDirectory $taskRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $taskRunPath 'supervisor.out.log') -RedirectStandardError (Join-Path $taskRunPath 'supervisor.err.log') -PassThru
Write-Output "Supervisor PID: $($taskProcess.Id); run: $taskRunPath"
# The supervisor writes its lock after importing its dependencies. The awake
# helper can also be started separately for an already healthy run.
for ($taskAttempt = 0; $taskAttempt -lt 20; $taskAttempt++) {
    if (Test-Path (Join-Path $taskRunPath 'supervisor.lock')) {
        Start-Process -FilePath $taskPython -ArgumentList @('keep_awake.py', $Run) -WorkingDirectory $taskRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $taskRunPath 'awake.out.log') -RedirectStandardError (Join-Path $taskRunPath 'awake.err.log') | Out-Null
        for ($taskManifestAttempt = 0; $taskManifestAttempt -lt 20; $taskManifestAttempt++) {
            if (Test-Path (Join-Path $taskRunPath 'manifest.json')) {
                Start-Process -FilePath $taskPython -ArgumentList @('finalize.py', '--run', $Run, '--watch') -WorkingDirectory $taskRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $taskRunPath 'finalizer.out.log') -RedirectStandardError (Join-Path $taskRunPath 'finalizer.err.log') | Out-Null
                break
            }
            Start-Sleep -Seconds 1
        }
        break
    }
    Start-Sleep -Seconds 1
}
