[CmdletBinding()]
param([switch]$Native, [string]$Distribution = 'Ubuntu', [string]$LinuxUser = 'root')
$ErrorActionPreference = 'Stop'
if ($Native) {
    & python (Join-Path (Split-Path -Parent $PSScriptRoot) 'tools/dev_environment.py') setup
    if ($LASTEXITCODE -ne 0) { throw 'Native Arduino dependency setup failed.' }
    & python (Join-Path (Split-Path -Parent $PSScriptRoot) 'tools/dev_environment.py') setup-host
    if ($LASTEXITCODE -ne 0) { throw 'Native host compiler setup failed.' }
    & python (Join-Path (Split-Path -Parent $PSScriptRoot) 'tools/dev_environment.py') verify
    if ($LASTEXITCODE -ne 0) { throw 'Native environment verification failed.' }
    Write-Host 'Native Windows Arduino and sanitizer host environments verified.'
    return
}
# WSL2 must already be enabled. Install/register Ubuntu only when absent.
$installed = (& wsl.exe --list --quiet) -replace "`0", ''
if ($LASTEXITCODE -ne 0 -or -not ($installed | Where-Object { $_.Trim() -eq $Distribution })) {
    if ($Distribution -ne 'Ubuntu') { throw 'Install the requested WSL distribution first.' }
    & wsl.exe --install --distribution Ubuntu --no-launch
    if ($LASTEXITCODE -ne 0) { throw 'Ubuntu installation failed; WSL2 may require a Windows restart.' }
    $launcher = Join-Path $env:LOCALAPPDATA 'Microsoft\WindowsApps\ubuntu.exe'
    if (-not (Test-Path -LiteralPath $launcher)) { throw 'Ubuntu launcher not found after installation.' }
    & $launcher install --root
    if ($LASTEXITCODE -ne 0) { throw 'Ubuntu registration failed.' }
    & wsl.exe --distribution $Distribution --user root --exec true
    if ($LASTEXITCODE -ne 0) { throw 'Ubuntu registered but cannot start. Repair WSL before continuing.' }
}
& (Join-Path $PSScriptRoot 'Invoke-DevTool.ps1') -Action setup -Distribution $Distribution -LinuxUser $LinuxUser
Write-Host 'DEV dependencies installed and verified.'
