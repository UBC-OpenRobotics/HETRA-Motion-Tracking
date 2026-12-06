param(
    [string]$Calibration,
    [string]$Marker1,
    [string]$Marker2,
    [string]$MarkerSizeM
)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot

try {
    if (-not $Calibration) {
        $Calibration = Read-Host 'Calibration JSON path (relative to the repository root or absolute)'
    }
    Push-Location -LiteralPath $repoRoot
    try {
        $calibrationFile = Get-Item -LiteralPath $Calibration.Trim('"')
        if ($calibrationFile.PSIsContainer) {
            throw 'The calibration path must point to a JSON file.'
        }
        $calibrationText = Get-Content -LiteralPath $calibrationFile.FullName -Raw -Encoding UTF8
        try {
            if ([string]::IsNullOrWhiteSpace($calibrationText)) {
                throw 'The file is empty.'
            }
            $null = ConvertFrom-Json -InputObject $calibrationText -ErrorAction Stop
        }
        catch {
            throw "Invalid camera calibration JSON: $($calibrationFile.FullName). Use the camera calibration file, not the marker-map YAML."
        }

        if (-not $Marker1) { $Marker1 = Read-Host 'First marker ID' }
        if (-not $Marker2) { $Marker2 = Read-Host 'Second marker ID' }
        if (-not $MarkerSizeM) { $MarkerSizeM = Read-Host 'Black-square side length in metres (e.g. 0.05)' }

        docker compose run --rm --no-deps --workdir /validation-workspace `
            --volume "${repoRoot}:/validation-workspace" `
            --volume "$($calibrationFile.FullName):/validation-calibration.json:ro" `
            ros python3 -B Validation/TrackingValidation.py `
            --calib-file /validation-calibration.json `
            --marker-ids $Marker1 $Marker2 --marker-size-m $MarkerSizeM
        if ($LASTEXITCODE -ne 0) {
            throw "Validation exited with status $LASTEXITCODE. See the messages above."
        }
    }
    finally {
        Pop-Location
    }
}
catch {
    Write-Host $_.Exception.Message -ForegroundColor Red
}
