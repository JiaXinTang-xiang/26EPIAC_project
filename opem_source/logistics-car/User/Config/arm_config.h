#ifndef CAR_ARM_CONFIG_H
#define CAR_ARM_CONFIG_H

/*============================== 升降和伸缩：电机地址、转向与行程 ==============================*/
#define ARM_EXTEND_MOTOR_ID                6U                                           // 伸缩电机地址，UART9 总线
#define ARM_LIFT_MOTOR_ID                  5U                                           // 升降电机地址，UART9 总线
#define ARM_DIR_CW                         0U                                           // 机构电机顺时针方向编码，协议固定值
#define ARM_DIR_CCW                        1U                                           // 机构电机逆时针方向编码，协议固定值
#define ARM_EXTEND_FORWARD_DIR             ARM_DIR_CCW                                  // 伸缩位置增大时的电机转向
#define ARM_LIFT_FORWARD_DIR               ARM_DIR_CCW                                  // 升降位置增大时的电机转向
#define ARM_EXTEND_MAX_PULSES              4800U                                        // 伸缩允许的最大绝对目标位置，单位 pulse
#define ARM_LIFT_MAX_PULSES                46000U                                       // 升降允许的最大绝对目标位置，单位 pulse
#define ARM_EXTEND_SPEED_RPM               200U                                         // 伸缩运动目标转速，单位 RPM；长行程提高上限，位置模式自动减速
#define ARM_LIFT_SPEED_RPM                 3000U                                        // 升降运动最高转速，单位 RPM
#define ARM_EXTEND_ACCELERATION            250U                                         // 伸缩位置模式加速度编码，取值 1~255；值越小加减速越平滑
#define ARM_DEFAULT_ACCELERATION           ARM_EXTEND_ACCELERATION                      // 兼容旧引用：机构默认加速度等同于伸缩轴加速度
#define ARM_LIFT_ACCELERATION              254U                                         // 升降加速度编码；每变化 1 RPM 用时 (256-编码)*50 us
#define ARM_LIFT_PROFILE_SETTLE_MS         50U                                          // 升降估算运动时间之外追加的稳定保护，单位 ms
#define ARM_EXTEND_PROFILE_SETTLE_MS       50U                                          // 伸缩估算运动时间之外追加的稳定保护，单位 ms
#define ARM_EXTEND_PULSES_PER_REVOLUTION   3200U                                        // 伸缩位置命令每转脉冲数，单位 pulse/rev；需匹配驱动细分
#define ARM_POSITION_MODE_RELATIVE_TARGET  0U                                           // 相对于目标位置的 EMM 相对运动模式编码，协议固定值
#define ARM_LIFT_PULSES_PER_REVOLUTION     3200U                                        // 升降位置命令每转脉冲数，单位 pulse/rev；不是 65536 编码器计数
#define ARM_LIFT_CONFIRM_TIMEOUT_MS        60000U                                        // 反馈确认升降接口的最长等待时间，单位 ms；非所有动作都使用此接口

#endif /* CAR_ARM_CONFIG_H */
