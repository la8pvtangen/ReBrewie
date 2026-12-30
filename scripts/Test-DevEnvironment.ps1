[CmdletBinding()]
param([switch]$Native, [string]$Distribution = 'Ubuntu', [string]$LinuxUser = 'root')
$ErrorActionPreference = 'Stop'
if ($Native) {
    & python (Join-Path (Split-Path -Parent $PSScriptRoot) 'tools/dev_environment.py') verify-host
    if ($LASTEXITCODE -ne 0) { throw 'Native environment verification failed.' }
    Write-Host 'Native environment and sanitizer runtimes verified.'
    return
}
& (Join-Path $PSScriptRoot 'Invoke-DevTool.ps1') -Action verify -Distribution $Distribution -LinuxUser $LinuxUser
Write-Host 'DEV environment verified.'
