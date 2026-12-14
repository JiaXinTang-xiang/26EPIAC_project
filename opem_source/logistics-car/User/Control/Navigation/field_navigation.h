#ifndef FIELD_NAVIGATION_H
#define FIELD_NAVIGATION_H

#include "Chassis_control.h"
#include "localization.h"
#include "stm32h7xx_hal.h"

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

typedef enum
{
    FIELD_NAV_IDLE = 0,
    FIELD_NAV_ACTIVE,
    FIELD_NAV_DONE,
    FIELD_NAV_FAULT
} FieldNavigationState_t;

/* 导航进入 FIELD_NAV_FAULT 时的具体原因。 */
typedef enum
{
    FIELD_NAV_FAULT_NONE = 0,
    FIELD_NAV_FAULT_TIMEOUT,
    FIELD_NAV_FAULT_POSE_INVALID,
    FIELD_NAV_FAULT_CHASSIS_COMMAND,
    FIELD_NAV_FAULT_TURN_VERIFY,
    FIELD_NAV_FAULT_CORNER_TRACK     // 连续圆角实体越界、严重脱轨或航向异常；保留原故障编号5
} FieldNavigationFault_t;

/* 调试任务使用的导航运行快照；只读，不参与控制决策。 */
typedef struct
{
    FieldNavigationState_t state;
    FieldNavigationFault_t fault;
    uint32_t process_count;
    uint32_t successful_command_count;
    uint32_t command_fail_count;
    uint32_t pose_invalid_count;
    uint32_t pose_invalid_streak;
    uint32_t settle_count;
    uint32_t last_update_tick;
    uint32_t deadline_tick;
    uint32_t last_command_tick;
    uint8_t last_pose_valid;
    /* Frozen when FAULT is raised, not when the route observes it next cycle. */
    uint8_t fault_snapshot_valid;
    uint32_t fault_tick;
    LocalizationDiagnostics_t fault_localization;
} FieldNavigationDiagnostics_t;

/* 最近一次目标的阶段时间；只读快照，不改变串口 STATUS 的既有布局。 */
typedef struct
{
    uint32_t sequence;                // 目标序号，每次接收新导航目标递增
    uint32_t target_tick;             // 接收目标时间，单位 HAL tick/ms
    uint32_t turn_command_tick;       // 位置旋转成功下发时间，仅 turn_command_valid 为真时有效
    uint32_t trim_tick;               // 首次进入 IMU 末段微调时间，仅 trim_valid 为真时有效
    uint32_t settle_tick;             // 首次进入到位稳定检查时间，仅 settle_valid 为真时有效
    uint32_t completion_tick;         // 导航完成时间，仅 completion_valid 为真时有效
    uint32_t first_translation_tick;  // 首次成功下发非零平移时间，仅 first_translation_valid 为真时有效
    uint32_t turn_gap_ms;             // 上一次转向完成到本次首次平移的间隔，单位 ms
    float continuation_mm;           // 当前点之后可连续贯通的直线长度，单位 mm；0 表示在本点收敛
    uint8_t turn_command_valid;       // 已成功下发位置旋转命令
    uint8_t trim_valid;               // 已进入微调阶段
    uint8_t settle_valid;             // 已进入稳定检查阶段
    uint8_t completion_valid;         // 目标已完成；取消和故障不伪造完成
    uint8_t first_translation_valid;  // 已成功下发本目标首次非零平移
    uint8_t turn_gap_valid;           // 本目标紧接正常完成的转向，turn_gap_ms 有效
} FieldNavigationTiming_t;

/* 获取最近目标的耗时信息；不消费事件、不发送命令，NULL 返回 false。 */
bool FieldNavigation_GetTiming(FieldNavigationTiming_t *timing);

/* 正式路线专用：沿用绝对导航校验，continuation_mm 为同向同航向普通经过点
 * 之后的连续距离；必须由路线层检查动作/转向边界。停靠目标必须传入 0。 */
bool FieldNavigation_SetRouteTarget(float x_mm, float y_mm, float yaw_deg,
                                    uint32_t timeout_ms, uint16_t acceptance_mm,
                                    bool stop_at_target, float yaw_tolerance_deg,
                                    float continuation_mm);

/* 路线适配器提供的几何/转向逼近约束；不是串口协议结构体。 */
typedef struct
{
    float direction_x;       // 名义当前航段的世界坐标 X 单位分量；两分量均为 0 时用实际起点
    float direction_y;       // 名义当前航段的世界坐标 Y 单位分量；与 X 同时指定
    float continuation_mm;   // 经过点之后的同向直线距离，单位 mm；停靠/转向边界必须为 0
    bool stop_profile;       // 精确停车目标显式启用制动/起步曲线；独立于全局速度规划开关
    bool turn_approach;      // 本平移段紧接同坐标转向，按径向 acceptance 到位后交接
    float entry_speed_mm_s; // 连续入口/圆角后合流的非零交接末速，单位 mm/s；0采用原直线控制
    bool corner_merge;      // 只对圆角后的短合流启用合流角门槛，不改变普通直线/入弯前瞻走廊
} FieldNavigationRouteProfile_t;

/* 启动带名义航段约束的正式导航；几何约束不受速度规划开关影响。
 * 返回 true 仅表示接收成功，不能授权转向完成。 */
bool FieldNavigation_SetRouteTargetWithProfile(
    float x_mm, float y_mm, float yaw_deg, uint32_t timeout_ms,
    uint16_t acceptance_mm, bool stop_at_target, float yaw_tolerance_deg,
    const FieldNavigationRouteProfile_t *profile);

typedef struct
{
    uint8_t active;
    uint8_t group;
    uint8_t segment;
    uint8_t completed;
} FieldNavigationSquareTestStatus_t;

bool FieldNavigation_Init(void);
bool FieldNavigation_SetRelativeTarget(float dx_mm,
                                       float dy_mm,
                                       float dyaw_deg,
                                       uint32_t timeout_ms);
bool FieldNavigation_SetAbsoluteTarget(float x_mm,
                                       float y_mm,
                                       float yaw_deg,
                                       uint32_t timeout_ms);
/* 启动点位测试专用的慢速绝对导航；只降低平移速度，不改变正式路线配置或旋转控制。 */
bool FieldNavigation_SetPointTestTarget(float x_mm,
                                        float y_mm,
                                        float yaw_deg,
                                        uint32_t timeout_ms);
bool FieldNavigation_SetAbsoluteTargetEx(float x_mm,
                                         float y_mm,
                                         float yaw_deg,
                                         uint32_t timeout_ms,
                                         uint16_t acceptance_mm,
                                         bool stop_at_target);
/* A wider yaw tolerance applies only after reaching the XY acceptance area.
 * Existing absolute/relative targets and explicit turns retain 2-degree yaw. */
bool FieldNavigation_SetAbsoluteTargetWithYawTolerance(float x_mm,
                                                       float y_mm,
                                                       float yaw_deg,
                                                       uint32_t timeout_ms,
                                                       uint16_t acceptance_mm,
                                                       bool stop_at_target,
                                                       float yaw_tolerance_deg);
/* 启动固定角度原地转向：大角度发送一次 CW/CCW 位置命令，预算后用 IMU
 * 校验/低速微调；新鲜定位连续稳定且停车成功后才报告完成。 */
bool FieldNavigation_SetTurnInPlaceTarget(float x_mm,
                                          float y_mm,
                                          float yaw_deg,
                                          uint32_t timeout_ms,
                                          uint16_t acceptance_mm);
/* 兼容旧入口；allow_motion_handoff 当前保留但不启用。旋转仍需严格完成，
 * 不在位置动作执行期间用下一段速度命令覆盖它。 */
bool FieldNavigation_SetTurnInPlaceTargetEx(float x_mm,
                                            float y_mm,
                                            float yaw_deg,
                                            uint32_t timeout_ms,
                                            uint16_t acceptance_mm,
                                            bool allow_motion_handoff);
/* 兼容旧公开入口：接收稳定扫码N到E圆角；正式v4路线调用通用SetCornerTarget。
 * 半径及通道偏移见navigation_config.h，不再等待10mm入口到位或固定右后轮瞬心。
 * true 只表示启动成功；异常停车、超时、定位失效均由现有导航故障链处理。 */
bool FieldNavigation_SetQrPivotTarget(float exit_x_mm, float exit_y_mm,
                                      float yaw_deg, uint32_t timeout_ms);
/* 通用90度连续圆角：出口坐标/车头航向、半径及CCW为正的转角。
 * reverse表示倒车沿切线行驶；true仅表示接收，完成仍需航向/反馈角速度/横偏及成功发送。 */
bool FieldNavigation_SetCornerTarget(float exit_x_mm, float exit_y_mm, float exit_yaw_deg,
                                      float radius_mm, float sweep_deg, bool reverse,
                                      uint32_t timeout_ms);
/* v5入口移动旋转：名义直线起终点和车头角增量分别表达；完成后再启动机械预备。
 * 使用与圆角相同的非阻塞上下文、实体检查和故障链，不能携带业务动作。 */
bool FieldNavigation_SetEntryRotationTarget(float start_x_mm, float start_y_mm,
    float end_x_mm, float end_y_mm, float exit_yaw_deg, float sweep_deg, uint32_t timeout_ms);
void FieldNavigation_Cancel(void);
void FieldNavigation_Process(void);
bool FieldNavigation_IsActive(void);
FieldNavigationState_t FieldNavigation_GetState(void);
bool FieldNavigation_Get_Diagnostics(FieldNavigationDiagnostics_t *diagnostics);
bool FieldNavigation_StartSquareTest(void);
bool FieldNavigation_GetSquareTestStatus(
    FieldNavigationSquareTestStatus_t *status);

#endif
