# 电脑回归入口，不加入Keil、不烧录；从任意工作目录调用均可。
param([string]$Gcc = 'C:\msys64\ucrt64\bin\gcc.exe')
$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))

# 成功只输出摘要，失败输出完整日志，避免正常测试刷屏。
function Invoke-TestExecutable([string]$Path) {
    $testOutput = & $Path
    if ($LASTEXITCODE -ne 0) {
        $testOutput | Write-Output
        throw "Regression failed: $Path"
    }
    $testOutput | Select-Object -Last 1
}

Push-Location -LiteralPath $projectRoot
try {
    $commonArgs = @('-std=c99','-Wall','-Wextra','-Werror','-Itests/runmap',
                    '-IAppliaction','-IAlgorithm','-IDevice/Motor/StepMotor','-IDevice/Hardware')
    $commonSources = @('Device/Motor/StepMotor/stepmotor.c','Appliaction/Stepcontrol_task.c',
                       'Appliaction/PID_control.c','Appliaction/Runmap_task.c',
                        'Algorithm/pid.c','Algorithm/trapezoid_profile.c',
                        'Algorithm/chassis_odometry.c')
    # 基础先生成OLED页，地图后追加，最后检查真实OLED驱动逐像素输出。
    foreach ($testName in @('chassis_config_host_test','speed_config_host_test','runmap_host_test','map_route_host_test','start1_route_host_test','control_faults_host_test','fixed_heading_host_test','fixed_points_host_test','standalone_route_host_test')) {
        & $Gcc @commonArgs ("tests/runmap/$testName.c") @commonSources -lm -o ("tests/runmap/$testName.exe")
        if ($LASTEXITCODE -ne 0) { throw "Compilation failed: $testName" }
        Invoke-TestExecutable (".\tests\runmap\$testName.exe")
    }
    & $Gcc -std=c99 -Wall -Wextra -Werror -IAlgorithm tests/runmap/trapezoid_profile_test.c Algorithm/trapezoid_profile.c -lm -o tests/runmap/trapezoid_profile_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Independent profile compilation failed' }
    Invoke-TestExecutable '.\tests\runmap\trapezoid_profile_test.exe'
    & $Gcc -std=c99 -Wall -Wextra -Werror -IAlgorithm tests/runmap/chassis_odometry_test.c Algorithm/chassis_odometry.c -lm -o tests/runmap/chassis_odometry_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Independent odometry compilation failed' }
    Invoke-TestExecutable '.\tests\runmap\chassis_odometry_test.exe'
    & $Gcc @commonArgs -DJY62_REAL_FEEDBACK_TEST -Wno-unused-parameter tests/runmap/imu_feedback_host_test.c Appliaction/IMU_task.c Appliaction/IMU_boot_cal.c Device/Hardware/hwt101.c -lm -o tests/runmap/imu_feedback_host_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Real IMU feedback compilation failed' }
    Invoke-TestExecutable '.\tests\runmap\imu_feedback_host_test.exe'
    & $Gcc -std=c99 -Wall -Wextra -Werror -Itests/oled -IDevice/Hardware tests/runmap/oled_pages_test.c Device/Hardware/oled.c -o tests/runmap/oled_pages_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'OLED compilation failed' }
    Invoke-TestExecutable '.\tests\runmap\oled_pages_test.exe'
    & $Gcc @commonArgs -DROSE_DEBUG_OLED=0 -fsyntax-only Appliaction/Runmap_task.c Appliaction/PID_control.c Algorithm/trapezoid_profile.c Algorithm/chassis_odometry.c
    if ($LASTEXITCODE -ne 0) { throw 'OLED-disabled syntax check failed' }
    & (Join-Path $PSScriptRoot 'event_paths_test.ps1') -Gcc $Gcc
    & $Gcc @commonArgs -Iboards tests/runmap/power_host_test.c boards/bsp_power.c Appliaction/Power_task.c -lm -o tests/runmap/power_host_test.exe
    if ($LASTEXITCODE -ne 0) { throw 'Power monitoring compilation failed' }
    Invoke-TestExecutable '.\tests\runmap\power_host_test.exe'
    Write-Output 'All computer-only regressions passed; hardware was not flashed or exercised.'
} finally {
    Pop-Location
}
