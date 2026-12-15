# 电脑通信回归入口，不入Keil、不烧录；Python只用标准库和现有上位机protocol.py。
param([string]$Gcc='C:\msys64\ucrt64\bin\gcc.exe', [string]$Python='python',
      [string]$Protocol='D:\桌面\smp\protocol.py')
$ErrorActionPreference='Stop'
$root=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
Push-Location -LiteralPath $root
try {
    $sources=@('tests/communication/communication_host_test.c','boards/chassis_protocol.c',
        'Device/Motor/StepMotor/stepmotor.c','Appliaction/Stepcontrol_task.c','Appliaction/PID_control.c',
        'Appliaction/Runmap_task.c','Algorithm/pid.c','Algorithm/trapezoid_profile.c',
        'Algorithm/chassis_odometry.c','Algorithm/qr_search.c','Algorithm/station_motion.c')
    & $Gcc -std=c99 -Wall -Wextra -Werror '-DRUNMAP_FIXED_POINT_TUNING=0' -Itests/runmap -IAppliaction -IAlgorithm -Iboards `
        -IDevice/Motor/StepMotor -IDevice/Hardware -include tests/communication/uart_mock.h `
        @sources -lm -o tests/communication/communication_host_test.exe
    if($LASTEXITCODE -ne 0){throw 'Communication test compilation failed'}
    $output=& '.\tests\communication\communication_host_test.exe'
    if($LASTEXITCODE -ne 0){$output;throw 'Communication regression failed'}
    $output | Select-Object -Last 1
    & $Python -B tests/communication/protocol_interop_test.py --protocol $Protocol
    if($LASTEXITCODE -ne 0){throw 'Python/C protocol interoperability failed'}
    & (Join-Path $PSScriptRoot 'uart_callback_test.ps1') -Gcc $Gcc
    & $Python -B tests/communication/station_upper_test.py ([IO.Path]::GetDirectoryName($Protocol))
    if($LASTEXITCODE -ne 0){throw 'Station upper-computer handshake tests failed'}
    Write-Output 'Communication computer-only tests passed; no real UART or flashing.'
}finally{Pop-Location}
