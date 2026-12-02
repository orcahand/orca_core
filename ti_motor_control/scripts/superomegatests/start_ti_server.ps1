[CmdletBinding()]
param(
    [string]$Ccxml,
    [string]$CcsRoot = 'C:\ti\ccs1281\ccs',
    [string]$RuntimeDirectory = (Join-Path $PSScriptRoot '..\..\build\ti-session'),
    [ValidateRange(1024, 65534)][int]$Port = 4444,
    [ValidateRange(25, 300)][int]$StartupTimeoutSeconds = 120,
    [switch]$PrepareOnly,
    [switch]$Stop
)

$ErrorActionPreference = 'Stop'
$RuntimeDirectory = [System.IO.Path]::GetFullPath($RuntimeDirectory)
$pidFile = Join-Path $RuntimeDirectory 'server.pid'
if ($Stop) {
    if (-not (Test-Path -LiteralPath $pidFile)) { return }
    $launcherId = [int](Get-Content -LiteralPath $pidFile)
    $processes = @(Get-CimInstance Win32_Process)
    $launcher = $processes | Where-Object {
        $_.ProcessId -eq $launcherId -and $_.Name -eq 'cmd.exe' -and
        $_.CommandLine.Contains($RuntimeDirectory)
    }
    if ($launcher) {
        foreach ($child in @($processes | Where-Object {
            $_.ParentProcessId -eq $launcherId -and $_.Name -eq 'eclipsec.exe' -and
            $_.CommandLine.Contains($RuntimeDirectory)
        })) { Stop-Process -Id $child.ProcessId -ErrorAction SilentlyContinue }
        Stop-Process -Id $launcherId -ErrorAction SilentlyContinue
    }
    Write-Output 'Standalone TI server stopped.'
    return
}

if (-not $Ccxml) {
    $Ccxml = Join-Path $PSScriptRoot '..\..\build\ti-bringup\target-cjtag.ccxml'
    if (-not (Test-Path -LiteralPath $Ccxml)) {
        throw 'Supply -Ccxml with the F28P65x target configuration.'
    }
}
$Ccxml = (Resolve-Path -LiteralPath $Ccxml).Path
$dss = Join-Path $CcsRoot 'ccs_base\scripting\bin\dss.bat'
if (-not (Test-Path -LiteralPath $dss)) { throw "DSS launcher not found: $dss" }
New-Item -ItemType Directory -Path $RuntimeDirectory -Force | Out-Null
[xml]$configuration = Get-Content -LiteralPath $Ccxml
$connection = $configuration.SelectSingleNode('/configurations/configuration/connection')
if (-not $connection -or $connection.id -ne 'Texas Instruments XDS110 USB Debug Probe_0') {
    throw 'Expected an XDS110 connection named Texas Instruments XDS110 USB Debug Probe_0.'
}
foreach ($existing in @($connection.SelectNodes("property[@id='SWD Mode Settings']"))) {
    [void]$connection.RemoveChild($existing)
}
$mode = $configuration.CreateElement('property')
$mode.SetAttribute('Type', 'choicelist')
$mode.SetAttribute('Value', '4')
$mode.SetAttribute('id', 'SWD Mode Settings')
$choice = $configuration.CreateElement('choice')
$choice.SetAttribute('Name', 'cJTAG (1149.7) 2-pin advanced modes')
$choice.SetAttribute('value', 'enable')
$scan = $configuration.CreateElement('property')
$scan.SetAttribute('Type', 'choicelist')
$scan.SetAttribute('Value', '0')
$scan.SetAttribute('id', 'Target Scan Format')
[void]$choice.AppendChild($scan)
[void]$mode.AppendChild($choice)
[void]$connection.InsertBefore($mode, $connection.SelectSingleNode('platform'))
$runtimeConfig = Join-Path $RuntimeDirectory 'target-cjtag.ccxml'
$configuration.Save($runtimeConfig)
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'ti_server.js') -Destination $RuntimeDirectory -Force
if ($PrepareOnly) {
    Write-Output "Prepared two-pin cJTAG configuration: $runtimeConfig"
    return
}

if (Get-NetTCPConnection -LocalPort $Port,($Port + 1) -State Listen -ErrorAction SilentlyContinue) {
    throw "Port $Port or $($Port + 1) is already in use."
}
$env:SCRPITING_ROOT = Join-Path $CcsRoot 'ccs_base\scripting'
$serverScript = Join-Path $RuntimeDirectory 'ti_server.js'
$workspace = Join-Path $RuntimeDirectory 'workspace'
$trace = Join-Path $RuntimeDirectory 'server.xml'
$launchArgs = '/d /c ""' + $dss + '" -dss.workspace "' + $workspace + '" "' +
    $serverScript + '" "' + $runtimeConfig + '" ' + $Port + ' "' + $trace + '""'
$launcher = Start-Process -FilePath $env:ComSpec -ArgumentList $launchArgs -WindowStyle Hidden `
    -WorkingDirectory $RuntimeDirectory -RedirectStandardOutput (Join-Path $RuntimeDirectory 'server.stdout.log') `
    -RedirectStandardError (Join-Path $RuntimeDirectory 'server.stderr.log') -PassThru
$launcher.Id | Set-Content -LiteralPath $pidFile
$deadline = [DateTime]::UtcNow.AddSeconds($StartupTimeoutSeconds)
while ([DateTime]::UtcNow -lt $deadline) {
    if (Get-NetTCPConnection -LocalPort ($Port + 1) -State Listen -ErrorAction SilentlyContinue) {
        Write-Output "TI server ready: CPU1 on $Port, CPU2 on $($Port + 1). Firmware has not been resumed."
        return
    }
    if ($launcher.HasExited) { break }
    Start-Sleep -Milliseconds 500
}
throw "Server not ready. See the logs in $RuntimeDirectory; use -Stop to stop its launcher."
