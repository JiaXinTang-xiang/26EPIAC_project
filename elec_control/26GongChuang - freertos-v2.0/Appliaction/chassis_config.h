/**
 * @file chassis_config.h
 * @brief 底盘通用调参入口；固定坐标改Runmap_task.c的runmap_points[]，速度/转角/停留改两张路线表。
 * @note 集中通用参数；路线表设定每段速度与停留。
 *       修改本文件后重新编译、下载；PID参数在PID_Ctrl_Init()首次调用时装入控制器。
 *       例如：改TURN_KP调原地转弯，改HEADING_HOLD_KP同时调直行和横移航向。
 */
#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* 一、机械与反馈换算。轮子与电机直连；编码器计数不是200步/圈或16细分。 */
#define CHASSIS_WHEEL_DIAMETER_MM          80.0f    // 外轮径mm；计程与RPM/线速度换算共用，勿两处修改
#define CHASSIS_ENCODER_COUNTS_PER_TURN 51200.0f    // 电机转一圈的位置反馈计数；实测约51197，采用51200

/* 二、原地转弯PD：输出是轮速RPM；首次停车角差见RUNMAP_SETTLE_YAW_DEG。 */
#define TURN_KP                            (-1.5f) // P：原值-1.0；提高主转弯轮速，90度首拍约135RPM；绝对值过大可能过冲
#define TURN_KD                           (-12.0f) // D：相邻周期角差变化项，不是直接用陀螺仪角速度；非越大越好
#define TURN_MAX_RPM                       200.0f   // 当前原地转弯试验上限RPM；仅限制转弯轮速，不限制路线平移速度
#define TURN_MIN_RPM                        10.0f   // 未到位时的小输出补到此轮速；范围0~TURN_MAX_RPM，0停用；过大可能过冲/摆动

/* 三、直行/横移共用航向PD：U正为顺时针修正，U负为逆时针修正。 */
#define HEADING_HOLD_KP                    (-2.0f) // P：增大绝对值通常加强航向纠偏；不改变本段基础RPM设定
#define HEADING_HOLD_KD                     0.0f   // D：纯P对比测试暂设0，原值为12
#define HEADING_HOLD_MAX_TURN_RPM          50.0f   // 航向修正量U的固定上限RPM，不限制路线的基础RPM
#define HEADING_HOLD_CORRECTION_RATIO       0.5f   // 取0~1；U上限=min(上项,基础平移RPM*本比例)，合成后只限幅一次
#define HEADING_HOLD_DEADBAND_DEG           0.1f   // |航向角差|<=此值令U=0；单位度，不是横向位置精度保证

/* 四、平移梯形规划：前后/左右共用；每段巡航上限仍取路线表第三项。 */
#define RUNMAP_ACCEL_MM_S2                300.0f   // 加速度mm/s^2，必须>0；减小则起步更缓
#define RUNMAP_DECEL_MM_S2                500.0f   // 减速度mm/s^2，必须>0；减小则更早、更缓减速
#define RUNMAP_APPROACH_RPM                 5.0f   // 末端收尾RPM，>=0；过小可能不易起动，过大可能增大停车滑行
#define RUNMAP_ARM_PREPARE_MAX_MM_S 50.0f  // 仅串口联调的原料工位预转门槛，使用新里程计估速
#define RUNMAP_ARRIVAL_MM                   5.0f   // 估算车心距地图目标点<=此值停轮；不是地面实测误差保证
#define RUNMAP_BRAKE_DELAY_S                 0.12f // 反馈、发送和驱动响应的制动预留时间，实车测后可调整

/* 地图X/Y点位修正：只修正编码器+HWT101估算的横向误差；滑轮打滑时不能保证真实坐标。 */
#define RUNMAP_XY_KP_RPM_PER_MM              0.8f   // 每偏离目标1mm，增加的横向修正RPM；起步先低速验证符号
#define RUNMAP_XY_MAX_RPM                   50.0f   // 横向修正最高RPM；末端二维收尾仍使用RUNMAP_APPROACH_RPM

/* 五、停轮后复核。中心、工位和归位的二维容差由此单独设置。 */
#define RUNMAP_PRECISE_ARRIVAL_MM            8.0f   // 中心、工位和HOME容差mm；当前为8mm，普通路点为5mm
#define RUNMAP_SETTLE_YAW_DEG               0.8f   // 转弯接口和跑图共用首次停轮角差；平移复核也用此值，单位度
#define RUNMAP_TURN_FINAL_YAW_DEG           0.4f   // 原地转弯停稳后的最终角差容差，单位度
#define RUNMAP_TURN_TRIM_RPM                 4.0f   // 停稳后补角轮速，单位RPM
#define RUNMAP_TURN_TRIM_MAX_MS             400U    // 单次补角的持续时间上限，单位ms
#define RUNMAP_SETTLE_SAMPLES               3U     // 停轮后连续满足速度门槛的新样本数
#define RUNMAP_SETTLE_MAX_MM_S             20.0f   // 车心估算速度门槛mm/s
#define RUNMAP_SETTLE_MAX_DEG_S             3.0f   // 航向变化及可用陀螺仪的速度门槛度/s
#define RUNMAP_SETTLE_MAX_CORRECTIONS       3U     // 单个到位阶段的最大补位/补角次数

/* 六、周期与反馈有效性。 */
#define RUNMAP_CONTROL_PERIOD_MS           20U    // 运动任务周期ms；D项未除以dt，改周期后需重新核对PID
#define RUNMAP_POST_TURN_PAUSE_MS          100U    // 发零速后的最短观察时间，主动停车计程也共用此值
#define HEADING_HOLD_IMU_TIMEOUT_MS        200U    // 已有角度数据最大帧龄ms；不是转弯/行驶总时长限制
#define RUNMAP_POSITION_FRESH_MS           100U    // 已有四轮位置批次最大帧龄ms；暂旧零速等待，恢复后续走本段
#define RUNMAP_NUDGE_TRANSLATION_RPM        10.0f  // 键盘和视觉前后/横移最大轮速
#define RUNMAP_NUDGE_ROTATION_RPM           12.0f  // 键盘和视觉短步原地转向轮速
#define RUNMAP_DRIVE_LEASE_MS                250U  // 连续调试速度失效时间
#define RUNMAP_DRIVE_SCALE                   100   // 轮速百分比满量程
#define RUNMAP_NUDGE_TICK_MS                 40U    // 台架点动协议单位，ms；不影响地图路线
#define RUNMAP_NUDGE_MAX_TICKS                8U    // 台架单次点动最多 320 ms；与板间命令范围一致

/* 七、上电校准。只调整启动验收，不改变转弯或行驶容差。 */
#define IMU_BOOT_ACQUIRE_MS               20000U   // HWT101静止采集零偏的时长
#define IMU_BOOT_VERIFY_MS                10000U   // 退出采集后静止观察的时长
#define IMU_BOOT_MAX_SPAN_DEG               0.20f   // 观察期航向最大值与最小值允许的差，单位度

#endif /* CHASSIS_CONFIG_H */
