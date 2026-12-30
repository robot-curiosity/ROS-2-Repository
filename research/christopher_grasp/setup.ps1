$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
if (-not (Test-Path '.venv/Scripts/python.exe')) {
    python -m venv --system-site-packages .venv
}
& .venv/Scripts/python.exe -m pip install --no-cache-dir -r requirements.txt
if ($LASTEXITCODE -ne 0) { throw 'Dependency installation failed' }
if (-not (Test-Path 'vendor/SO-ARM100/.git')) {
    git -c http.sslBackend=openssl clone --filter=blob:none --sparse https://github.com/TheRobotStudio/SO-ARM100.git vendor/SO-ARM100
}
git -C vendor/SO-ARM100 -c http.sslBackend=openssl fetch origin 141aea7bcac2744d92998e30268c413202a56f96
git -C vendor/SO-ARM100 checkout --detach 141aea7bcac2744d92998e30268c413202a56f96
git -C vendor/SO-ARM100 -c http.sslBackend=openssl sparse-checkout set Simulation/SO101
if ($LASTEXITCODE -ne 0) { throw 'Pinned model checkout failed' }
