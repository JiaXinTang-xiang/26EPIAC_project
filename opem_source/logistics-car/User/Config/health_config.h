#ifndef CAR_HEALTH_CONFIG_H
#define CAR_HEALTH_CONFIG_H

/*============================== 软件任务健康：完成有效处理后才更新进度 ==============================*/
#define HEALTH_TASK_STACK                      768U       // StackType_t 字，当前每字 4 byte
#define HEALTH_TASK_PRIORITY                   7U         // 高于业务任务；监控自身不得阻塞发送、访问设备或打印
#define HEALTH_TASK_PERIOD_MS                  50U        // 监测周期，单位 ms
#define HEALTH_STARTUP_GRACE_MS                10000U     // 创建任务后允许启动的宽限，单位 ms
#define HEALTH_CONTROL_WARN_MS                 3000U      // 控制循环长期未完成的告警，兼容原有阻塞发送，单位 ms
#define HEALTH_CONTROL_FAULT_MS                15000U     // 控制循环长期无完成进度才锁存软件故障，单位 ms
#define HEALTH_IMU_WARN_MS                     1000U      // BMI088 更新任务执行停滞告警，单位 ms
#define HEALTH_IMU_FAULT_MS                    5000U      // 仅监测任务执行，不把一次采样失败当任务卡死，单位 ms
#define HEALTH_RX_PROBE_PERIOD_MS              500U       // 空闲 RxTask 的低频响应检查；正常仍阻塞等待，单位 ms
#define HEALTH_RX_WARN_MS                      2000U      // 多次探测仍无接收处理进度时告警，单位 ms
#define HEALTH_RX_FAULT_MS                     8000U      // 接收任务持续无响应才锁存软件故障，单位 ms
#define HEALTH_CONTEXT_PERIOD_MS               100U       // 控制任务发布一致业务现场的周期，单位 ms
#define HEALTH_SLOW_CYCLE_MS                    100U       // 只统计慢控制周期，不因此停车，单位 ms

/*============================== 设备通信：无目标不等于断连，业务超时仍由原状态机负责 ==============================*/
#define HEALTH_LINK_STALE_MS                   5000U      // 当前确实需要设备且无有效回包时请求局部 RX 恢复，单位 ms
#define HEALTH_LINK_RETRY_MS                   5000U      // 健康监控请求同一端口 RX 恢复的最小间隔，单位 ms
#define HEALTH_EVENT_LOG_INTERVAL_MS           2000U      // 控制任务打印健康事件的最小间隔，单位 ms

/*============================== 独立硬件看门狗：仅系统任务失去响应时停止喂狗 ==============================*/
#define HEALTH_IWDG_ENABLED                    1U         // 软件启动 IWDG1；不改选项字节；启动后本次上电不能关闭
#define HEALTH_IWDG_PRESCALER_CODE             6U         // PR=6，对应 LSI / 256
#define HEALTH_IWDG_RELOAD                     4095U      // 典型 32 kHz LSI 时约 32.8 s，实际随 LSI 偏差变化
#define HEALTH_IWDG_READY_TIMEOUT_MS           100U       // 等待寄存器同步的启动预算，单位 ms

#endif
