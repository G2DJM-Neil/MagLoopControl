param(
    [string]$Port = "",
    [string]$Fqbn = "esp32:esp32:esp32",
    [switch]$Ota,
    [string]$HostName = "motorcontrol.local"
)

$ErrorActionPreference = "Stop"
$Sketch = Join-Path $PSScriptRoot "MagLoopControl"
$BuildDir = Join-Path $PSScriptRoot "build"

if (-not (Get-Command arduino-cli -ErrorAction SilentlyContinue)) {
    Write-Error "arduino-cli not found in PATH."
}

Write-Host "Compiling MagLoopControl ($Fqbn)..." -ForegroundColor Cyan
arduino-cli compile --fqbn $Fqbn --output-dir $BuildDir $Sketch

$BinFile = Join-Path $BuildDir "MagLoopControl.ino.bin"
if (-not (Test-Path $BinFile)) {
    Write-Error "Expected binary not found: $BinFile"
}

if ($Ota) {
    Write-Host "Uploading via OTA to http://$HostName/update ..." -ForegroundColor Yellow
    curl.exe -F "update=@$BinFile" "http://$HostName/update"
    Write-Host "`nOTA complete." -ForegroundColor Green
} elseif ($Port -ne "") {
    Write-Host "Uploading via USB to $Port ..." -ForegroundColor Yellow
    arduino-cli upload -p $Port --fqbn $Fqbn --input-dir $BuildDir $Sketch
    Write-Host "USB upload complete." -ForegroundColor Green
} else {
    Write-Host "Build complete: $BinFile" -ForegroundColor Green
    Write-Host "To upload via USB: .\build_upload.ps1 -Port COM3"
    Write-Host "To upload via OTA: .\build_upload.ps1 -Ota"
}
