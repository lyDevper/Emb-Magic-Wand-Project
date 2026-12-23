param(
    [string]$Cli = 'C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe',
    [string]$Config = "$HOME\.arduinoIDE\arduino-cli.yaml",
    [string]$Port
)
$ErrorActionPreference = 'Stop'
$upload = @()
if ($Port) { $upload = @('--upload','--port',$Port) }
& $Cli compile --config-file $Config --fqbn esp32:esp32:lolin32-lite --jobs 4 @upload $PSScriptRoot
exit $LASTEXITCODE
