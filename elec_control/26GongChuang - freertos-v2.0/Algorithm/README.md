# 算法模块与调用方法

本目录放可复用的计算代码，任务负责提供输入和执行输出。新算法不直接包含`bsp.h`、HAL或FreeRTOS，不在算法里收发CAN、刷新OLED、等待或创建任务。已有PID模块暂时保留原组织方式，独立算法包括平移梯形规划和底盘里程计。

## 融合里程计 chassis_odometry.c / .h

用途：按已实测的四轮编码器符号换算车体前进/左移位移，再用JY62航向转换为地图X/Y。地图X向右、Y向上；车头朝上为0°，逆时针为正。这里的“融合”是轮编码器平移加IMU航向，不含视觉或地面位置观测，轮子打滑时X/Y仍会漂移。

`ChassisOdometry_Reset()`仅在KEY1从所选起点重新发车时调用一次，输入名义起点车心、起始车头朝向、当前JY62角度及同批四轮位置。`ChassisOdometry_Update()`每收到一批新的完整四轮位置调用一次，包括停车和原地转弯期间；不要每段重新Reset。`ChassisOdometry_TargetError()`把地图目标点误差投影到计划车头的前/左方向，供跑图任务计算基础平移与另一轴的小幅位置修正。

```c
ChassisOdometry odom = {0};
ChassisOdometry_Reset(&odom, 2250.0f, 150.0f, 0.0f, yaw, first_batch.position);
/* 后续仅在新完整批次到来时调用，不在20ms任务的每一拍重复积分。 */
ChassisOdometry_Update(&odom, next_batch.position, yaw, wheel_diameter_mm, counts_per_turn);
float forward_error, left_error;
ChassisOdometry_TargetError(&odom, goal_x, goal_y, planned_heading,
                            &forward_error, &left_error);
```

实际接入点为`Appliaction/Runmap_task.c`；轮径和每圈位置计数只在`Appliaction/chassis_config.h`修改。固定坐标唯一入口为`runmap_points[]`，两张路线表引用目标点编号，发车时计算点间名义距离并保存目标快照，不再累计段距离生成后续坐标。`tests/runmap/chassis_odometry_test.c`覆盖前进、左移、转角和±180°跨越；完整电脑回归使用`tests/runmap/run_all_tests.ps1`，其中固定点用例检查单点修改、两批进出距离和返回起点。估算坐标和停轮结果仍须同场地实测核对。

## 梯形速度规划 trapezoid_profile.c / .h

用途：根据剩余距离计算基础RPM，并限制加减速斜率。前进、后退、左右横移共用一个算法，方向和航向修正在外部处理。

### 对象与参数

每个独立运动对象各持有一个`TrapezoidProfile`。当前底盘由唯一Runmap任务使用一个`move_profile`，不要让其它任务同时控制它。模块内部没有单例或隐藏全局状态。

`TrapezoidProfileConfig` 的配置字段

| 字段 | 本项目当前值 | 含义 |
| --- | --- | --- |
| accel_mm_s2 | 250 | 加速度mm/s²，必须大于0；越小起步越缓 |
| decel_mm_s2 | 250 | 减速度mm/s²，必须大于0；越小越早、更缓减速 |
| approach_rpm | 5 | 末端收尾RPM，不小于0，内部还会限制为不超过本段最大RPM |
| arrival_mm | 8 或 20 | 到点容差，单位 mm。跑图按目标类型选择 |
| brake_delay_s | 0.12 | 制动响应预留，单位秒。规划速度时先留出响应期间的行驶距离 |

底盘参数统一改 `Appliaction/chassis_config.h`。Runmap 通过 `move_profile_config` 传入这些参数。轮径只改`CHASSIS_WHEEL_DIAMETER_MM`，计程与规划共用；每段最大基础RPM取所选路线表第三项，起点2为`runmap_route[]`，起点1为`runmap_route_start1[]`。算法接收显式配置，不包含底盘配置头文件、不内置路线参数；下方示例是通用用法，不是第二份调参入口。实际数值以配置头文件为准。

### 两个接口

`TrapezoidProfile_Reset(&profile, now_ms)`：每段开始、停车或反馈暂停时调用，速度归零，保存传入时刻。它不清除编码器原点或航向，也不会替调用者给电机发零速。

`TrapezoidProfile_Update(&profile, &config, remaining_mm, max_rpm, wheel_diameter_mm, now_ms)`：未到点时每个控制周期调用一次。返回本周期的非负基础RPM；剩余距离单位mm，最大RPM和轮径必须为正，指针必须有效。当前项目传`HAL_GetTick()`，电脑可直接传模拟毫秒数，同一个对象须使用同一时基。初始化/新段先Reset，不要每次Update前都Reset，否则无法累计加速。

### 最小使用示例

```c
#include "trapezoid_profile.h"

static TrapezoidProfile profile;
static const TrapezoidProfileConfig config = {200.0f, 200.0f, 5.0f, 5.0f, 0.12f};

// 一段开始时调用一次：
TrapezoidProfile_Reset(&profile, HAL_GetTick());

// 随后在运动任务每20ms调用；remaining来自编码器计程，而不是时间积分：
float remaining = target_mm - estimated_mm;
if (remaining <= config.arrival_mm) {
    // 由任务请求停轮、检查发送结果，再决定下一步；算法不处理这些业务。
    TrapezoidProfile_Reset(&profile, HAL_GetTick());
} else {
    float rpm = TrapezoidProfile_Update(&profile, &config, remaining,
                                        maximum_rpm, wheel_diameter_mm, HAL_GetTick());
    // 加上方向符号，再与航向输出合成四轮速度，最后只发一组四轮指令。
}
```

上例是算法调用片段，不是第二个电机任务。当前实际接入点为Runmap内部`Runmap_RunToPoint()`：读取固定地图目标、按剩余误差调用规划器，再合成四轮速度。原`Motor_MoveDistance()`、`Motor_ShiftDistance()`包装已移除；其他任务只调用`Runmap_RequestStartRoute()`/`Runmap_RequestStop()`，不能直接调用内部运动实现。

### 算法边界

内部先计算线速度制动上限`sqrt(2*decel*(remaining-arrival))`，再施加本段最大速度、末端收尾速度和每周期加减速斜率。长段可有匀速段，短段形成三角主曲线；保留末端收尾RPM，故不是理想全程连续降到零的梯形。

计时回绕用uint32差值处理；单次斜率步长仍最多50ms，避免偶发调度延后引起速度大跳变，不限制总运动时长。算法没有运动超时、报警或自动结束状态，位置到达、KEY2、反馈有效性和CAN发送结果由原任务处理。

本次是行为保持的封装，不改PID、路线、到点阈值、减速参数或停车流程。编码器估算距离仍不能当作对地精度保证。

### 电脑独立验证

在项目根目录执行，不加入Keil、不下载到板子：

```powershell
gcc -std=c99 -Wall -Wextra -Werror -IAlgorithm tests/runmap/trapezoid_profile_test.c Algorithm/trapezoid_profile.c -lm -o tests/runmap/trapezoid_profile_test.exe
.\tests\runmap\trapezoid_profile_test.exe
```

该测试直接链接算法，不需要HAL或RTOS替身；对照拆分前公式逐步比对，并验证多实例、重置、末端收尾、dt步长和毫秒回绕。完整跑图测试也必须链接`Algorithm/trapezoid_profile.c`，Keil的Algorithm分组已添加该源文件。

## 原地转弯说明

原地转弯由`Appliaction/PID_control.c`调用本目录已有`PID_calc()`，积分固定为0。地图目标由Runmap传给`Motor_TurnTo()`。未到位且输出过小时按角差方向补到`TURN_MIN_RPM`，进入`RUNMAP_SETTLE_YAW_DEG`后优先发0。Runmap再用新反馈复核，必要时低速补角。参数统一在`Appliaction/chassis_config.h`，具体接口及调试方法见项目根目录《转弯调参说明.md》。
