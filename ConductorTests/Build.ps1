# Build a temporary ESP32-S3 sketch against the current production files.
param(
    [string]$Cli = 'C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe',
    [string]$Config = "$HOME\.arduinoIDE\arduino-cli.yaml"
)
$ErrorActionPreference = 'Stop'
$source = Join-Path $PSScriptRoot '../Software Components v2/conductor'
$stage = Join-Path ([IO.Path]::GetTempPath()) ("wand-" + [guid]::NewGuid() + "/ConductorTests")
New-Item -ItemType Directory -Path $stage -Force | Out-Null
Copy-Item "$PSScriptRoot/ConductorTests.ino","$PSScriptRoot/ConductorTests.cpp" $stage
Copy-Item "$source/*.h","$source/*.cpp" $stage
& $Cli compile --config-file $Config --fqbn esp32:esp32:esp32s3 --jobs 4 $stage
exit $LASTEXITCODE
