# Stage the current component sources because Arduino builds sketches in isolation.
param(
    [string]$Cli = 'C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe',
    [string]$Config = "$HOME\.arduinoIDE\arduino-cli.yaml"
)
$ErrorActionPreference = 'Stop'
$source = Join-Path $PSScriptRoot '../Software Components v2'
$stage = Join-Path ([IO.Path]::GetTempPath()) ("wand-" + [guid]::NewGuid() + "/EstimatorTests")
$target = New-Item -ItemType Directory -Path "$stage/src/estimator" -Force
Copy-Item "$PSScriptRoot/EstimatorTests.ino" $stage
Copy-Item "$source/IMUDriver.h","$source/IMUDriver.cpp" "$stage/src"
Copy-Item "$source/estimator/*.h","$source/estimator/Estimator.cpp" $target.FullName
& $Cli compile --config-file $Config --fqbn esp32:esp32:esp32s3 --jobs 4 $stage
exit $LASTEXITCODE
