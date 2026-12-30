[CmdletBinding()]
param([switch]$Native, [string]$Distribution = 'Ubuntu', [string]$LinuxUser = 'root')
$ErrorActionPreference = 'Stop'
if ($Native) {
    & python (Join-Path (Split-Path -Parent $PSScriptRoot) 'tools/dev_environment.py') build
    if ($LASTEXITCODE -ne 0) { throw 'Native DEV build failed.' }
    Write-Host 'DEV firmware checked: .dev/native/artifacts. Unqualified for physical installation.'
    return
}
& (Join-Path $PSScriptRoot 'Invoke-DevTool.ps1') -Action build -Distribution $Distribution -LinuxUser $LinuxUser
Write-Host 'DEV firmware compiled and checked. Artifacts: .dev/artifacts. Unqualified for physical installation.'
