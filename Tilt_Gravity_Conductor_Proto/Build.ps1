param(
    [string]$Cli = 'C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe',
    [string]$Config = "$HOME\.arduinoIDE\arduino-cli.yaml",
    [string]$Port
)
$ErrorActionPreference = 'Stop'
$source = Join-Path $PSScriptRoot '../..'
$stage = Join-Path ([IO.Path]::GetTempPath()) ("wand-" + [guid]::NewGuid() + "/Tilt_Gravity_Consuctor_Proto")
foreach ($component in 'estimator','conductor') {
    $target = New-Item -ItemType Directory -Path "$stage/src/$component" -Force
    Copy-Item "$source/$component/*.h","$source/$component/*.cpp" $target.FullName
}
Copy-Item "$source/IMUDriver.h","$source/IMUDriver.cpp" "$stage/src"
Copy-Item "$PSScriptRoot/Tilt_Gravity_Consuctor_Proto.ino" $stage
$upload = @()
if ($Port) { $upload = @('--upload','--port',$Port) }
& $Cli compile --config-file $Config --fqbn esp32:esp32:esp32s3 --jobs 4 @upload $stage
exit $LASTEXITCODE

