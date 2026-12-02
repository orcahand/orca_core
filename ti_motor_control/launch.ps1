[CmdletBinding()]
param(
    [ValidateSet('menu', 'check', 'boot', 'operate', 'easy', 'stop')]
    [string]$Action = 'menu'
)

$ErrorActionPreference = 'Stop'
$packageRoot = $PSScriptRoot
$settings = Get-Content -LiteralPath (Join-Path $packageRoot 'settings.json') -Raw | ConvertFrom-Json
$ccsRoot = [string]$settings.CcsRoot
$port = [int]$settings.Port
if ($port -lt 1024 -or $port -gt 65534) { throw 'Port must be between 1024 and 65534.' }
$serverScript = Join-Path $packageRoot 'scripts\superomegatests\start_ti_server.ps1'
$benchScript = Join-Path $packageRoot 'scripts\superomegatests\ram_test\bench_ram.py'
$imageCheck = Join-Path $packageRoot 'scripts\superomegatests\ram_test\check_images.py'
$ccxml = Join-Path $packageRoot 'build\ti-bringup\target-cjtag.ccxml'
$pathHash = [System.Security.Cryptography.SHA256]::Create()
try {
    $hashBytes = $pathHash.ComputeHash([System.Text.Encoding]::UTF8.GetBytes($packageRoot.ToLowerInvariant()))
    $runtimeKey = ([System.BitConverter]::ToString($hashBytes)).Replace('-', '').Substring(0, 12)
} finally { $pathHash.Dispose() }
$runtime = Join-Path $env:TEMP ('orca-ti-control-' + $runtimeKey)
$pythonCommand = $null
$pythonArgs = @()

function Find-Python {
    if ($script:pythonCommand) { return }
    if ($settings.PythonExe) {
        $script:pythonCommand = (Get-Command -Name ([string]$settings.PythonExe) -ErrorAction Stop).Source
    } elseif (Get-Command py.exe -ErrorAction SilentlyContinue) {
        $script:pythonCommand = (Get-Command py.exe).Source
        $script:pythonArgs = @('-3')
    } elseif (Get-Command python.exe -ErrorAction SilentlyContinue) {
        $script:pythonCommand = (Get-Command python.exe).Source
    } else {
        throw 'Python was not found. Set PythonExe in settings.json to a Python 3.10+ executable.'
    }
    & $script:pythonCommand @script:pythonArgs -c 'import sys; print(sys.version); sys.exit(0 if sys.version_info >= (3,10) else 1)'
    if ($LASTEXITCODE -ne 0) {
        $script:pythonCommand = $null
        throw 'Python 3.10+ is required. Set PythonExe in settings.json to the installed executable.'
    }
}

function Test-Setup {
    Find-Python
    $dss = Join-Path $ccsRoot 'ccs_base\scripting\bin\dss.bat'
    if (-not (Test-Path -LiteralPath $dss -PathType Leaf)) {
        throw "DSS was not found at $dss. Update CcsRoot in settings.json."
    }
    & $script:pythonCommand @script:pythonArgs -u $imageCheck
    if ($LASTEXITCODE -ne 0) { throw 'RAM image validation failed.' }
    & $serverScript -Ccxml $ccxml -CcsRoot $ccsRoot -Port $port -RuntimeDirectory $runtime -PrepareOnly
    Write-Host "Runtime logs: $runtime"
    Write-Host 'Files, Python, CCS, and the target configuration are ready.'
}

function Stop-Server {
    & $serverScript -Stop -RuntimeDirectory $runtime
}

function Start-ControlSession([string]$Mode) {
    Find-Python
    Write-Host 'Initialization briefly enables PWM on all six channels for current-offset calibration.'
    Write-Host 'Use the documented Leadshine setup and 0.3 A M1 profile.'
    try {
        & $script:pythonCommand @script:pythonArgs -u $benchScript $Mode --port $port
        if ($LASTEXITCODE -ne 0) {
            throw 'Control session failed. If communication was lost, switch off motor supply power and follow README.md.'
        }
    } finally {
        Stop-Server
    }
    Write-Host 'Control session ended. Use Boot RAM again for the next session.'
}

function Invoke-Operation([string]$SelectedAction) {
    switch ($SelectedAction) {
        'check' { Test-Setup }
        'boot' {
            Test-Setup
            Write-Host 'Boot requires an idle board with logic power and XDS110 connected.'
            Write-Host 'CPU1 will run to its RAM staging gate. Both cores finish halted.'
            & $serverScript -Ccxml $ccxml -CcsRoot $ccsRoot -Port $port -RuntimeDirectory $runtime
            try {
                & $script:pythonCommand @script:pythonArgs -u $benchScript stage --port $port
                if ($LASTEXITCODE -ne 0) { throw 'RAM staging failed. See the runtime logs and README.md.' }
            } catch {
                Stop-Server
                throw
            }
            Write-Host 'RAM staging passed. Choose 6 for Easy Controls or 3 for the command prompt.'
        }
        'operate' { Start-ControlSession 'controls' }
        'easy' { Start-ControlSession 'easy' }
        'stop' {
            Write-Host 'Finish motor control with exit before stopping the server. Use the bench supply stop if communication is lost.'
            Stop-Server
        }
    }
}

try {
    if ($Action -ne 'menu') {
        Invoke-Operation $Action
        exit 0
    }
    while ($true) {
        Write-Host ''
        Write-Host 'TI motor control'
        Write-Host '1  Check files and software'
        Write-Host '2  Boot RAM and verify both cores'
        Write-Host '3  Operate M1'
        Write-Host '4  Stop the server'
        Write-Host '5  Show operating instructions'
        Write-Host '6  Easy Controls for M1'
        Write-Host 'Q  Quit'
        $selection = Read-Host 'Select'
        if ($selection -eq 'q') {
            Stop-Server
            break
        }
        try {
            switch ($selection) {
                '1' { Invoke-Operation 'check' }
                '2' { Invoke-Operation 'boot' }
                '3' { Invoke-Operation 'operate' }
                '4' { Invoke-Operation 'stop' }
                '5' { Get-Content -LiteralPath (Join-Path $packageRoot 'README.md') }
                '6' { Invoke-Operation 'easy' }
                default { Write-Host 'Select 1 through 6 or Q.' }
            }
        } catch {
            Write-Host $_.Exception.Message -ForegroundColor Red
            Write-Host "Runtime logs: $runtime"
        }
    }
    Write-Host 'Launcher closed.'
} catch {
    Write-Error $_ -ErrorAction Continue
    exit 1
}
