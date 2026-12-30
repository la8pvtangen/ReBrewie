[CmdletBinding()]
param([switch]$Native, [switch]$SimulationOnly, [string]$Distribution = 'Ubuntu', [string]$LinuxUser = 'root')
$ErrorActionPreference = 'Stop'
$action = 'test'
if ($SimulationOnly) { $action = 'simulate' }
if ($Native) {
    & python (Join-Path (Split-Path -Parent $PSScriptRoot) 'tools/dev_environment.py') $action
    if ($LASTEXITCODE -ne 0) { throw 'Native regression testing failed; inspect .dev/native/test-results.' }
    Write-Host 'All requested native regression commands passed. Evidence: .dev/native/test-results.'
    return
}
& (Join-Path $PSScriptRoot 'Invoke-DevTool.ps1') -Action $action -Distribution $Distribution -LinuxUser $LinuxUser
Write-Host 'All requested regression commands passed. Evidence: .dev/test-results.'
