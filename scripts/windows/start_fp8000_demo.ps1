# Experimental FP8000 intermediate demo — Windows service launcher.
# Uses sponsor-provided startup scripts without modifying them.
# Run in Windows PowerShell, not WSL.

$ErrorActionPreference = 'Stop'

$root = 'C:\Users\MIMah\Documents\FAU\EGN 495 - Engineering Design\Stryker\FROMSNEHAL AKA Stryker USB\Camera_software'

$services = @(
    @{
        Name = 'RTDF Base'
        Process = 'rtdf_base.exe'
        RelativeScript = 'rtdf-1.5.31\base\start_rtdf_base_master.bat'
        RelativeExe = 'rtdf-1.5.31\base\bin\rtdf_base.exe'
    },
    @{
        Name = 'Optical Localization Service'
        Process = 'optical_localization.exe'
        RelativeScript = 'ols_3_3-3.3\start_optical_localization_service.bat'
        RelativeExe = 'ols_3_3-3.3\optical_localization\bin\optical_localization.exe'
    },
    @{
        Name = 'Generic Localization Consumer'
        Process = 'genloc_consumer.exe'
        RelativeScript = 'ols_3_3-3.3\start_gen_loc_consumer.bat'
        RelativeExe = 'ols_3_3-3.3\genloc_consumer\bin\genloc_consumer.exe'
    }
)

function Find-ExpectedProcess {
    param([string]$ProcessName, [string]$ExpectedPath)

    $expected = [System.IO.Path]::GetFullPath($ExpectedPath)

    @(
        Get-CimInstance Win32_Process -Filter "Name='$ProcessName'" |
            Where-Object {
                $_.ExecutablePath -and
                [string]::Equals(
                    $_.ExecutablePath,
                    $expected,
                    [System.StringComparison]::OrdinalIgnoreCase
                )
            }
    )
}

foreach ($service in $services) {
    $script = Join-Path $root $service.RelativeScript
    $exe = Join-Path $root $service.RelativeExe

    if (-not (Test-Path -LiteralPath $script -PathType Leaf)) {
        throw "Missing sponsor startup script: $script"
    }

    $running = @(Find-ExpectedProcess $service.Process $exe)

    if ($running.Count -gt 0) {
        $pids = ($running | ForEach-Object { $_.ProcessId }) -join ', '
        Write-Host "[RUNNING] $($service.Name) (PID: $pids)"
        continue
    }

    Write-Host "[STARTING] $($service.Name)"

    # cmd.exe executes the original batch file, which launches its own process.
    $command = '""' + $script + '""'
    $batch = Start-Process -FilePath 'cmd.exe' `
        -ArgumentList @('/d', '/c', $command) `
        -WorkingDirectory (Split-Path -Parent $script) `
        -Wait -PassThru

    if ($batch.ExitCode -ne 0) {
        throw "$($service.Name) batch file exited with code $($batch.ExitCode)"
    }

    $found = $false

    for ($attempt = 0; $attempt -lt 10; $attempt++) {
        Start-Sleep -Seconds 1
        $running = @(Find-ExpectedProcess $service.Process $exe)

        if ($running.Count -gt 0) {
            $found = $true
            break
        }
    }

    if (-not $found) {
        throw "$($service.Name) did not appear within 10 seconds."
    }

    Write-Host "[RUNNING] $($service.Name) (PID: $($running[0].ProcessId))"
    Start-Sleep -Seconds 3
}

Write-Host ''
Write-Host 'Windows FP8000 processes are running.'
Write-Host 'IMPORTANT: Confirm OLS connects to the FP8000 camera.'
Write-Host 'IMPORTANT: In GLC, enable pose logging using Stream menu option 5.'
Write-Host 'IMPORTANT: Verify pose_log.txt is receiving fresh records.'
Write-Host 'Then start the ROS 2 demonstration in WSL.'
Write-Host ''
Write-Host 'Experimental demonstration only; not a clinical safety system.'
