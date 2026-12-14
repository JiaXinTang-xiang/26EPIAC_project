#ifndef CAR_CHASSIS_CONFIG_H
#define CAR_CHASSIS_CONFIG_H

/*============================== 底盘电机地址和安装方向 ==============================*/
#define CHASSIS_MOTOR_FL_ID                    1U                                       // 前左轮电机地址，需与驱动器地址一致
#define CHASSIS_MOTOR_FR_ID                    2U                                       // 前右轮电机地址，需与驱动器地址一致
#define CHASSIS_MOTOR_BL_ID                    4U                                       // 后左轮电机地址，当前接线地址为 4
#define CHASSIS_MOTOR_BR_ID                    3U                                       // 后右轮电机地址，当前接线地址为 3
#define CHASSIS_BROADCAST_ID                   0U                                       // 同步启动使用的广播地址，协议固定值
#define CHASSIS_DIR_CW                         0U                                       // 驱动器顺时针方向编码，协议固定值
#define CHASSIS_DIR_CCW                        1U                                       // 驱动器逆时针方向编码，协议固定值
#define CHASSIS_FL_FORWARD_DIR                 CHASSIS_DIR_CW                           // 前左轮使车体前进时的电机转向
#define CHASSIS_FR_FORWARD_DIR                 CHASSIS_DIR_CCW                          // 前右轮使车体前进时的电机转向
#define CHASSIS_BL_FORWARD_DIR                 CHASSIS_DIR_CW                           // 后左轮使车体前进时的电机转向
#define CHASSIS_BR_FORWARD_DIR                 CHASSIS_DIR_CCW                          // 后右轮使车体前进时的电机转向

/*============================== 底盘几何、速度和位置命令 ==============================*/
#define CHASSIS_WHEEL_DIAMETER_MM              76.2f                                    // 车轮直径，单位 mm；影响输出换算和里程计
#define CHASSIS_TRACK_WIDTH_MM                 210.4f                                   // 左右轮中心距离，单位 mm；参与旋转速度和位移换算
#define CHASSIS_WHEEL_BASE_MM                  184.0f                                   // 前后轮中心距离，单位 mm；参与旋转速度和位移换算
#define CHASSIS_BODY_LENGTH_MM                 270.0f                                   // 车体实体纵向外廓，单位 mm；接近试验弯的外廓保护，须与上位机地图一致
#define CHASSIS_BODY_WIDTH_MM                  260.0f                                   // 车体实体横向外廓，单位 mm；接近试验弯的外廓保护，须与上位机地图一致
#define CHASSIS_PULSES_PER_REVOLUTION          3200.0f                                  // 位置命令每转脉冲数，单位 pulse/rev；不是反馈编码器计数
#define CHASSIS_PI                             3.14159265358979323846f                  // 圆周率常量，用于轮周长和角度换算
#define CHASSIS_MAX_SPEED_RPM                  3000U                                    // 底盘单轮允许的最大指令转速，单位 RPM
#define CHASSIS_VELOCITY_EPSILON_MM_S          0.01f                                    // 平移零速判断阈值，单位 mm/s
#define CHASSIS_UART_COMMAND_GAP_MS            2U                                       // 底盘连续电机命令之间的发送间隔，单位 ms
#define CHASSIS_UART_READY_TIMEOUT_MS          100U                                     // 底盘等待串口可发送的最长时间，单位 ms
#define CHASSIS_POSITION_MODE_RELATIVE         2U                                       // 相对于电机实时位置的运动模式编码，协议固定值
#define CHASSIS_DEFAULT_SPEED_RPM              400U                                     // 位置运动默认转速，单位 RPM；导航速度另见 navigation_config.h
#define CHASSIS_DEFAULT_ACCELERATION           160U                                      // 底盘默认加速度编码，取值 0~255；不是物理加速度
#define CHASSIS_ROTATION_SPEED_RPM             900U                                     // 固定角度旋转转速，单位 RPM；仅用于 CW/CCW 位置旋转
#define CHASSIS_ROTATION_ACCELERATION          140U                                     // 固定角度旋转加速度编码，取值 0~255；仅用于 CW/CCW 位置旋转

/*============================== 底盘输出标定：修正下发距离和速度 ==============================*/
#define CHASSIS_FORWARD_CALIBRATION            1.000f*1000/1022                         // 前后输出倍率，无量纲；不等于里程计 LOCALIZATION_FORWARD_SCALE
#define CHASSIS_LATERAL_CALIBRATION            1.000f*1000/1011                                   // 横移输出倍率，无量纲
#define CHASSIS_ROTATION_CALIBRATION           1.000f*90/93                             // 旋转角度及角速度输出倍率，无量纲
#define CHASSIS_FL_CALIBRATION                 1.000f                                   // 前左轮输出独立补偿倍率，无量纲
#define CHASSIS_FR_CALIBRATION                 1.000f                                   // 前右轮输出独立补偿倍率，无量纲
#define CHASSIS_BL_CALIBRATION                 1.000f                                   // 后左轮输出独立补偿倍率，无量纲
#define CHASSIS_BR_CALIBRATION                 1.000f                                   // 后右轮输出独立补偿倍率，无量纲

/*============================== 视觉对中位置步进：不用于全场导航速度闭环 ==============================*/
#define CHASSIS_VISUAL_STOP_DEADBAND_MM        20.0f                                    // 视觉某方向误差不超过此值时停止步进，单位 mm
#define CHASSIS_VISUAL_RESTART_DEADBAND_MM     20.0f                                    // 已停止方向重新开始步进的误差阈值，单位 mm
#define CHASSIS_VISUAL_SPEED_RPM               80U                                      // 视觉位置步进临时使用的电机转速，单位 RPM
#define CHASSIS_VISUAL_STEP_BASE_MS            15U                                      // 视觉位置步进最小发送间隔，单位 ms
#define CHASSIS_VISUAL_YAW_MIN_INTERVAL_MS     100U                                     // 视觉相对航向步进最小发送间隔，单位 ms
#define CHASSIS_VISUAL_YAW_REVERSAL_SETTLE_MS  160U                                     // 视觉航向换向前的停车稳定时间，单位 ms
#define CHASSIS_VISUAL_GRADIENT_NEAR_MM        60.0f                                    // 近距离误差分段上限，单位 mm
#define CHASSIS_VISUAL_GRADIENT_MID_MM         180.0f                                   // 中距离误差分段上限，单位 mm
#define CHASSIS_VISUAL_GRADIENT_NEAR_STEP_MM   1.0f                                     // 近距离单次位置步长，单位 mm
#define CHASSIS_VISUAL_GRADIENT_MID_STEP_MM    2.5f                                     // 中距离单次位置步长，单位 mm
#define CHASSIS_VISUAL_GRADIENT_FAR_STEP_MM    4.0f                                     // 远距离单次位置步长，单位 mm

#endif /* CAR_CHASSIS_CONFIG_H */
