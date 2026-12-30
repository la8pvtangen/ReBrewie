[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('setup', 'verify', 'build', 'test', 'simulate')]
    [string]$Action,
    [string]$Distribution = 'Ubuntu',
    [string]$LinuxUser = 'root'
)
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) {
    throw 'WSL2 is required. Install WSL2 and restart Windows before running setup.'
}
& wsl.exe --distribution $Distribution --user $LinuxUser --cd $repoRoot --exec python3 tools/dev_environment.py $Action
if ($LASTEXITCODE -ne 0) {
    throw "DEV operation '$Action' failed with exit code $LASTEXITCODE. See the preceding output and .dev logs."
}
