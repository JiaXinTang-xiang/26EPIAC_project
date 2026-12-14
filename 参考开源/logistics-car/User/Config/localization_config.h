#ifndef CAR_LOCALIZATION_CONFIG_H
#define CAR_LOCALIZATION_CONFIG_H

/*============================== 轮式里程计和 HWT101 航向融合 ==============================*/
#define LOCALIZATION_UPDATE_PERIOD_MS      18U                                          // 定位最小更新间隔，单位 ms；在控制任务中检查
#define LOCALIZATION_FEEDBACK_TIMEOUT_MS   300U                                         // 单轮反馈最大允许年龄，单位 ms；超时则定位无效
#define LOCALIZATION_COUNTS_PER_WHEEL_REV  EMM_POSITION_COUNTS_PER_REVOLUTION           // 每转反馈编码器计数，引用 EMM 协议常量；不是位置命令脉冲数
#define LOCALIZATION_SYNC_HISTORY_SAMPLES  12U                                          // 每轮带时间戳的位置历史长度，覆盖分时轮询及短时丢帧；不足以插值时等待真实反馈
#define LOCALIZATION_YAW_HISTORY_SAMPLES   24U                                          // IMU航向历史长度，覆盖反馈超时窗口；用于同一采样时刻的位移投影
#define LOCALIZATION_FORWARD_SCALE         0.9936f                                      // 里程计前后增量修正倍率，无量纲；实测距离/日志距离
#define LOCALIZATION_LATERAL_SCALE         1.0f                                         // 里程计横向增量修正倍率，无量纲；不修正横移航向摆动

#endif /* CAR_LOCALIZATION_CONFIG_H */
