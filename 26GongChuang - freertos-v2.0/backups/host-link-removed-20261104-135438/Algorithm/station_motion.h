#ifndef STATION_MOTION_H
#define STATION_MOTION_H

#include "trapezoid_profile.h"

/* 工位小步平移与返回到站位置的纯计算状态，不读串口、不发CAN。
 * 地图X向右、Y向上，车头向上为0度、逆时针为正。
 * 前后位移前进为正，横向位移左移为正，单位mm；速度单位RPM。
 * 到站调用SaveAnchor一次，每次小步调用BeginMove；每个运动周期调用Update。
 * 返回时调用BeginReturn，不重置地图里程计，也不重新记录到站位置。 */
typedef struct {
    float anchor_x_mm, anchor_y_mm, heading_deg;
    float target_x_mm, target_y_mm;
    float direction_x, direction_y, max_rpm;
    uint8_t valid, constant_speed; // 连续搜索直接给设定RPM；小步与返回保留梯形规划
    TrapezoidProfile profile;
} StationMotion;

typedef struct {
    float forward_rpm, left_rpm;
    uint8_t moving;
} StationMotionOutput;

void StationMotion_SaveAnchor(StationMotion *motion, float x_mm, float y_mm,
                              float heading_deg);
void StationMotion_BeginMove(StationMotion *motion, float x_mm, float y_mm,
                             float forward_mm, float left_mm, float max_rpm,
                             uint32_t now_ms);
void StationMotion_BeginReturn(StationMotion *motion, float x_mm, float y_mm,
                               float max_rpm, uint32_t now_ms);
/* 连续左移搜索：max_left_mm是相对最初到站基准的左移边界，不是每次新增距离。
 * 暂停后用同一边界再次调用，只走剩余距离；前后位置保持当前值。
 * 已达到或越过边界时不倒退，Update直接返回完成。 */
void StationMotion_BeginSearchLeft(StationMotion *motion, float x_mm, float y_mm,
                                   float max_left_mm, float max_rpm, uint32_t now_ms);
/* 沿本小段方向达到或越过目标即完成，不另加距离误差参数。
 * config的arrival_mm填0；停轮提交、航向保持和完成应答由唯一运动任务处理。 */
StationMotionOutput StationMotion_Update(StationMotion *motion,
                                         const TrapezoidProfileConfig *config,
                                         float x_mm, float y_mm, float wheel_mm,
                                         uint32_t now_ms);

#endif
