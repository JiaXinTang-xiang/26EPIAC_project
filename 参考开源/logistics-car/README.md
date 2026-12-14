# 基于 STM32H723 与 FreeRTOS 的物流小车

面向物流搬运任务的整车控制工程：电脑上位机规划并上传路线，STM32 负责定位、导航与机械动作，MaixCamPro 提供二维码、物料和圆环识别结果。

**核心技术：** `C11` · `Cortex-M7` · `FreeRTOS 10.5.1` · `UART / DMA` · `FDCAN` · `状态机` · `Python / Tkinter` · `MaixPy / OpenCV`

**架构重点：** 周期控制与事件收发分离，队列交接完整消息，单任务维护业务状态，独立监控任务检查运行进度。

[系统与环境](#系统与环境) · [FreeRTOS 架构](#freertos-架构) · [目录结构](#目录结构) · [构建与启动](#构建与启动) · [参数与维护](#参数与维护)

## 系统与环境

| 组成 | 硬件 / 环境 | 主要职责 |
| --- | --- | --- |
| 主控下位机 | **STM32H723VGT6 / Cortex-M7**；C11、STM32 HAL/LL、FreeRTOS | 收发调度、定位导航、路线与机械状态机、健康监控 |
| 电脑上位机 | PC；Python 3.10+、Tkinter、pyserial | 地图与路径规划、路线上传、点位标定、串口诊断 |
| 视觉端 | **MaixCamPro**；MaixPy、OpenCV / NumPy | 二维码、物料颜色、圆环识别及结果反馈 |
| 执行机构 | EMM 电机、达妙电机、PWM 舵机等 | 底盘移动、升降 / 伸缩、夹取与转移 |
| 定位与姿态 | 四轮电机反馈、HWT101、BMI088 | 当前导航使用轮反馈与 HWT101；BMI088 独立更新姿态 |
| 配套设备 | 串口屏、STM32F407 转盘 | 人机交互与配套机构；分别使用 HMI 编辑器、Keil |

主控接口分工：

| 接口 | 连接对象 | 数据内容 |
| --- | --- | --- |
| **USART1 · 460800 / 8N1** | 电脑上位机 | 文本命令、路线协议、ACK / STATUS、日志 |
| UART7 | MaixCamPro | 视觉控制与识别反馈 |
| UART8 / UART9 | EMM 电机 | 电机命令与反馈 |
| USART10 | 串口屏 | 屏幕交互 |
| FDCAN3 / FDCAN1 | 达妙电机 / 雷达 | 电机控制 / 雷达接收 |

当前默认视觉链为 MaixCamPro；K230 目录保留实验代码，H723 的 K230 I²C 接入停用。雷达保留初始化与接收，当前未启用雷达在线避障。

## FreeRTOS 架构

### 1. 任务分工与调度

采用**抢占式调度，Tick = 1 kHz**。周期任务通过 `vTaskDelayUntil()` 保持调度节拍，收发任务通过直接任务通知唤醒。

| 任务 | 级别 | 触发方式 | 原理与职责 |
| --- | ---: | --- | --- |
| **HealthTask** | 7 | 50 ms 周期 | 检查关键任务的完成进度；请求局部 RX 恢复，锁存故障并管理 IWDG |
| **ImuTask** | 6 | 1 ms 周期 | 独立推进 BMI088 姿态更新，并上报完成进度 |
| **RxTask** | 5 | RX 中断通知 | 分串口取字节、组帧和校验，将完整消息放入队列；空闲时阻塞等待 |
| **ControlTask** | 4 | 2 ms 周期 | 应用完整消息，推进定位、导航、区域任务与机械状态机；统一维护业务状态 |
| **DebugTask / TxService** | 3 | 消息提交、TX 完成 / 错误通知 | USART1 统一发送；协议优先，以完整消息为单位启动 DMA |
| **StartTask** | 1 | 启动时执行一次 | 创建运行任务、完成启动编排，随后删除自身 |

任务优先级数值越大越高。RxTask 通过处理预算和阻塞等待让出 CPU，ControlTask 按周期推进业务；DebugTask 专注发送。

> 表中周期是配置节拍。实际控制耗时、抖动和超周期次数需上板测量。

### 2. 接收、控制与发送如何衔接

以下接收链路覆盖 USART1、UART7、UART8 与 UART9；统一发送服务管理 USART1。

```mermaid
flowchart TB
    RX["UART RX DMA / IDLE、TC 中断"] -->|"字节进入环形缓冲，通知任务"| R["RxTask：组帧与校验"]
    R -->|"各串口独立的完整帧队列"| C["ControlTask：应用消息、执行业务"]
    C -->|"完整回复复制入池"| P["协议队列"]
    L["业务任务：printf 日志"] -->|"按行聚合、复制入池"| Q["日志队列"]
    P --> T["DebugTask / TxService：协议优先"]
    Q --> T
    T --> D["USART1 TX DMA"]
    D -->|"完成 / 错误中断通知"| T
```

| 机制 | 在工程中的应用 |
| --- | --- |
| **中断与任务解耦** | ISR 搬运字节、记录错误并调用 `xTaskNotifyFromISR()`；组帧、业务处理和发送调度放在任务中 |
| **队列承载数据，通知负责唤醒** | RX 队列复制完整帧；TX 队列保存固定缓冲池的槽索引，消息提交时先复制内容，不持有调用者临时指针 |
| **接收预算与有界队列** | 各串口独立排队；RxTask 限制每轮解析量，持续积压时短暂阻塞，让控制任务获得运行机会 |
| **DMA 异步发送** | DebugTask 启动 DMA 后等待完成 / 错误通知；业务任务提交消息时不等待串口线速发送 |
| **协议与日志仲裁** | 两类消息独立容量；消息边界优先选协议，帧内不插入日志；日志拥塞时整行丢弃并计数 |
| **周期状态机** | 机械与区域任务采用“发起 → 周期检查 → 完成 / 失败 / 取消”，避免在控制周期内等待整个动作结束 |

**返回值语义：** 入队成功 ≠ UART 发送完成 ≠ 对端确认。协议提交会区分队列满、超长、无效和服务不可用；异步发送失败与超时通过统计记录。

### 3. 健康监控与故障处理

| 关注点 | 实现方式 |
| --- | --- |
| 任务是否继续推进 | Control / Rx / Imu 上报有效完成进度；空闲 RxTask 通过低频通知探测，阶段标记用于定位停滞位置 |
| 局部通信故障 | 中断记录异常，HealthTask 请求恢复，ControlTask 执行局部 RX 恢复；USART1 TX 错误按方向处理 |
| 致命故障 | 锁存首错；控制任务可运行时尽力停机，停止喂 IWDG；复位后不自动续跑 |
| 故障留存 | SRAM4 保留记录用于暖复位诊断，不保证断电保存 |
| 内存与栈保护 | `heap_4`，内核堆 75 KiB；检查任务创建结果，启用断言与栈溢出钩子 |

HealthTask 不打印、不等待发送；异常记录和 IWDG 不依赖 DebugTask。启动期只允许受限的同步日志，TX 服务初始化后统一走异步路径。

**代码入口：** [任务创建与控制周期](User/Application/Start_task.c) · [RX 服务](User/Application/rx_service.c) · [TX 服务](User/Application/tx_service.c) · [健康监控](User/Application/health_monitor.c)

## 目录结构

```text
logistics-car/
├─ Core/                         # 芯片启动、时钟、外设、中断与 HAL 回调
├─ User/                         # H723 应用与业务源码
│  ├─ Application/               # 初始化、任务、RX/TX 服务、健康监控
│  ├─ Control/                   # 控制算法与业务状态机
│  │  ├─ Actuator/               # 执行机构协调与周期服务
│  │  ├─ Chassis/ Arm/ Steer/    # 底盘、机械臂、舵机
│  │  ├─ Command/                # 上位机命令与机械动作
│  │  ├─ Localization/           # 里程计、航向、定位基准
│  │  ├─ Navigation/             # 路径跟踪、转向与速度修正
│  │  └─ Mission/                # 路线协议、区域流程与任务状态机
│  ├─ Device/                    # 电机、IMU、相机、雷达、屏幕等驱动
│  ├─ Config/                    # 分类参数与 FreeRTOS 配置
│  └─ CMakeLists.txt             # User 源码构建清单
├─ FreeRTOS/                     # 内核、Cortex-M7 移植层、heap_4
├─ Drivers/                      # CMSIS、STM32 HAL/LL
├─ Middlewares/ USB_DEVICE/      # 中间件与 USB 支持
├─ Others/
│  ├─ 上位机/
│  │  ├─ 路径规划/               # main.py + path_planner/，桌面主程序
│  │  └─ 点位测试/               # point_test.py，手动联调与标定
│  ├─ Maixcampro摄像头/          # main.py + comm/，正式视觉程序
│  ├─ K230摄像头/                # 视觉实验
│  ├─ 转盘/ 串口屏/              # 独立 F407 Keil / HMI 工程
│  ├─ 工创板子PCB原理图/         # 硬件源文件
│  └─ 文档/                      # 下位机、上位机、摄像头维护准则
├─ cmake/                        # ARM 工具链与 CubeMX 构建配置
├─ logistics-car.ioc             # CubeMX 硬件配置
├─ STM32H723XG_FLASH.ld           # Flash / RAM 与 DMA 缓冲布局
├─ CMakeLists.txt / CMakePresets.json
└─ build/Debug/、build/Release/   # 生成的 ELF / HEX / BIN / MAP
```

**阅读顺序：** [main.c](Core/Src/main.c) → [app_init.c](User/Application/app_init.c) → [Start_task.c](User/Application/Start_task.c) → `User/Control/` 中对应业务模块。

根 CMake 仅构建 H723 固件；上位机、摄像头、转盘与屏幕工程使用各自环境。

## 构建与启动

### 1. H723 固件

| 工具 | 用途 |
| --- | --- |
| ARM GNU Toolchain、CMake ≥ 3.22、Ninja | 编译与链接，命令需在 PATH 中可用 |
| VS Code（可选） | 通过工程任务执行构建与检查 |
| DAPLink / CMSIS-DAP + OpenOCD | 使用仓库预设任务下载、调试硬件 |
| STM32CubeMX（修改外设时使用） | 维护 `.ioc` 与外设生成代码 |

在工程根目录执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
```

- 输出位于 `build/Debug/`、`build/Release/`。
- VS Code 的 `Project: Run Checks` 执行 Debug / Release 构建与 Python 语法检查。
- `DAPLink: Flash` 是独立烧录任务；构建与检查不会自动烧录。
- 工程迁移路径后重新配置构建缓存。

### 2. 电脑上位机

```powershell
python -m pip install -r "Others/上位机/requirements.txt"

# 路径规划与路线上传
python -B "Others/上位机/路径规划/main.py"

# 点位联调与标定，按需单独启动
python -B "Others/上位机/点位测试/point_test.py"
```

需要 Python 3.10+ 和可用的 Tkinter；两个程序不能同时占用同一串口。

### 3. 视觉与整车联调

1. 将 `Others/Maixcampro摄像头/main.py` 与 `comm/` 部署到 MaixCamPro，按[摄像头准则](Others/文档/摄像头开发与维护准则.txt)准备环境与模型。
2. 连接上位机串口，查询状态；在屏幕选择起点，核对定位基准。
3. 生成并上传路线，等待**匹配的 COMMIT 成功 ACK**。
4. 独立发送 START，进入导航与区域任务流程。

选起点、BASE、路线提交与 START 是独立事件；上传不会自动运行。普通 OK 或单块 ACK 不代表整条路线提交成功。

## 参数与维护

### 参数入口

下位机可调参数集中在 **`User/Config/`**，当前值以配置文件为准。

| 调整内容 | 配置文件 |
| --- | --- |
| 任务周期 / 优先级 / 栈、RX 预算 | [runtime_config.h](User/Config/runtime_config.h) |
| 内核调度 / 堆 / 钩子 | [FreeRTOSConfig.h](User/Config/FreeRTOSConfig.h) |
| 健康门槛 / 恢复 / IWDG | [health_config.h](User/Config/health_config.h) |
| USART1 发送容量 / 超时 | [tx_config.h](User/Config/tx_config.h) |
| 其他通信 / 日志开关与限频 | [communication_config.h](User/Config/communication_config.h)、[debug_config.h](User/Config/debug_config.h) |
| 底盘 / 定位 / 导航 | [chassis_config.h](User/Config/chassis_config.h)、[localization_config.h](User/Config/localization_config.h)、[navigation_config.h](User/Config/navigation_config.h) |
| 机械动作 / 达妙 / 舵机 / 区域任务 | [action_config.h](User/Config/action_config.h)、[arm_config.h](User/Config/arm_config.h)、[motor_config.h](User/Config/motor_config.h)、[steer_config.h](User/Config/steer_config.h)、[mission_config.h](User/Config/mission_config.h) |
| 上位机点位 / 地图 | [planner_config.py](Others/上位机/路径规划/path_planner/planner_config.py)、[map_config.py](Others/上位机/路径规划/path_planner/map_config.py) |
| 相机识别 / 通信 | [视觉入口 main.py](Others/Maixcampro摄像头/main.py)、[comm/](Others/Maixcampro摄像头/comm/) |

### 诊断与维护文档

USART1 文本查询以换行结束；完整命令说明见 [Command_control.c](User/Control/Command/Command_control.c)。

| 只读查询 | 查看内容 |
| --- | --- |
| `POSE?` | 当前位姿与有效性 |
| `HEALTH?` | 启动信息、任务进度、故障上下文与链路状态 |
| `TX?` | 队列峰值、日志丢弃、协议提交失败、发送错误 / 超时、最大排队时间 |

- [下位机开发与维护准则](Others/文档/下位机开发与维护准则.txt)：控制权、状态机、DMA / 内存布局、发送返回值、恢复策略与上板验证。
- [上位机开发与维护准则](Others/文档/上位机开发与维护准则.txt)：地图、点位、标定、上传事务与跨端联动。
- [摄像头开发与维护准则](Others/文档/摄像头开发与维护准则.txt)：板端部署、识别参数、批次协议与视觉验证。

维护时同步 `User/CMakeLists.txt` 的新增源码；CubeMX 重新生成后检查 USER CODE、USART1 DMA 中断分流、printf 链接包装与链接段。临时测试夹具、报告放工程外。

第三方组件保留各自许可证与版权声明；本工程自有代码尚未选定统一开源许可证。
