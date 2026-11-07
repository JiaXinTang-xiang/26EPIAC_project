/**
 * @file trapezoid_profile.h
 * @brief 独立梯形/三角速度规划：按时间限制加减速，按剩余距离决定制动速度。
 * @note 只计算转速，不读取编码器、不发CAN、不等待、不创建任务。
 *       不依赖STM32 HAL或FreeRTOS，当前时刻由调用者传入，电脑测试也可复用。
 */
#ifndef TRAPEZOID_PROFILE_H
#define TRAPEZOID_PROFILE_H

#include <stdint.h>

/* 参数由使用该算法的功能模块配置；算法文件不保存某条比赛路线的专用参数。 */
typedef struct {
    float accel_mm_s2;   // 加速度mm/s^2，必须>0；减小则起步更缓
    float decel_mm_s2;   // 减速度mm/s^2，必须>0；减小则更早、更缓减速
    float approach_rpm;  // 末端收尾RPM，必须>=0；实际不超过本次最大RPM
    float arrival_mm;    // 到点阈值mm，必须>=0；与调用者的停车判定使用同一值
    float brake_delay_s; // 反馈和驱动的预留响应时间，秒，0沿用纯制动距离
} TrapezoidProfileConfig;

/* 每个独立运动对象持有一份状态；不要让不同任务同时修改同一份状态。 */
typedef struct {
    float speed_mm_s;     // 当前规划线速度绝对值，不是电机实测速度
    uint32_t last_tick_ms; // 上次更新时刻，毫秒；支持uint32_t计时回绕
} TrapezoidProfile;

/**
 * @brief 新运动段/停车/暂停时重置规划，使下次从零速缓起步。
 * @param profile 独立规划状态，传入有效指针
 * @param now_ms 当前毫秒时刻；上板可传HAL_GetTick()，不必先初始化其它对象
 * @note 不清除调用者的编码器起点、航向目标，不发送停轮命令。
 */
void TrapezoidProfile_Reset(TrapezoidProfile *profile, uint32_t now_ms);

/**
 * @brief 每个控制周期调用一次，返回本周期基础转速绝对值，单位RPM。
 * @param profile 已调用Reset的状态，有效指针
 * @param config 加减速、末端转速和到点阈值，有效指针，参数取值见上方结构体
 * @param remaining_mm 目标行程减去编码器估算行程，单位mm
 * @param max_rpm 当前运动段最大基础转速，必须>0，不是四轮合成后的转速限制
 * @param wheel_diameter_mm 轮子直径mm，必须>0，用于RPM/线速度换算
 * @param now_ms 当前毫秒时刻，与Reset使用同一时基
 * @return 非负RPM；前后/左右方向、航向修正由调用者处理
 * @note 必须先由调用者判断remaining_mm<=config->arrival_mm并停车。
 *       本函数末端保留approach_rpm，不自动停车、不判断比赛任务完成。
 *       原有单次dt上限50ms仅限制速度突变，不是运动超时；本模块无报警或超时退出。
 * @用法
 *   static TrapezoidProfile profile;
 *   static const TrapezoidProfileConfig config = {200.0f, 200.0f, 5.0f, 5.0f, 0.12f};
 *   // 开始一段时只调用一次：
 *   TrapezoidProfile_Reset(&profile, HAL_GetTick());
 *   // 随后每20ms：先判到点；未到点则规划，再叠加航向输出并发送电机指令。
 *   float rpm = TrapezoidProfile_Update(&profile, &config, remaining, 70.0f, 80.0f, HAL_GetTick());
 */
float TrapezoidProfile_Update(TrapezoidProfile *profile, const TrapezoidProfileConfig *config,
                              float remaining_mm, float max_rpm,
                              float wheel_diameter_mm, uint32_t now_ms);

#endif
