#ifndef MISSION_AREA_INTERNAL_H
#define MISSION_AREA_INTERNAL_H

/* 区域实现私有头：路线层只使用 mission_area_action_runner.h。
 * 上下文由统一入口持有，各区域显式传入；参数仍在 User/Config。 */
#include "mission_area_action_runner.h"
#include "Camera_revice.h"
#include "mission_area_actions.h"
#include <stddef.h>

/*============================== 区域运行状态：不是可调参数 ==============================*/
typedef struct
{
    MissionAreaActionStatus_t status;                            // 区域执行结果；停止发送失败单独保留为 STOP_FAILED
    uint32_t deadline_tick;                                      // 当前阶段等待或重试截止时刻，单位 ms
    uint32_t timeout_ms;                                         // 当前区域或单件圆环作业预算，单位 ms
    uint32_t target_deadline_tick;                               // 单目标/协议确认总截止时刻，单位 ms；0 表示未启用
    uint8_t target_index;                                        // 当前物料/圆环下标，0..2；3 表示本批结束
    uint8_t raw_batch;                                           // 原料批次参数，取第一批或第二批的配置编号
    uint16_t raw_session;                                        // 当前原料协议会话；0 表示无活动会话
    uint16_t raw_session_counter;                                // 跨批次递增的会话计数；初始化/取消不额外清零
    uint8_t result_index;                                        // 待发送抓取结果所属的物料下标，0..2
    bool raw_final_cleanup;                                      // 最后一件已释放，正在并行处理相机结束和机械收尾
    uint32_t raw_final_deadline_tick;                            // 并行机械收尾的截止时刻，单位 ms
    bool raw_anchor_valid;                                      // 整批共用，不随颜色/重试重建
    float raw_anchor_x_mm;
    float raw_anchor_y_mm;
    bool raw_boundary_hold;
    bool raw_feedback_hold;                                     // 定位/车轮短时失效只停车，保留灯光及批会话等待恢复
    uint32_t raw_feedback_hold_tick;                            // 连续失效起点；换目标/重复失效帧不刷新
    uint32_t raw_guard_log_tick;                                // 等待恢复诊断限频，不作为运动授权
    bool raw_stop_sample_seen;
    uint32_t raw_stop_pose_tick;
    uint32_t raw_stop_stable_tick;
    int64_t raw_stop_wheel_counts[4];
    uint32_t raw_stop_wheel_stable_tick;
    uint32_t raw_stop_start_tick;
    uint32_t position_retry_tick;                                // 允许再次重发视觉恢复请求的时刻，单位 ms
    uint8_t ring_batch;                                          // 粗加工/暂存批次参数，决定二维码位置和堆叠规则
    uint8_t ring_action;                                         // 当前圆环区域动作；NONE 表示不在圆环流程
    bool anchor_required;                                        // 进入区域后是否仍需进行首次圆环 2 视觉锚定
    bool anchor_only;                                            // 当前圆环步骤是否只用于首次视觉锚定
    bool debug_ready_only;                                       // 调试 READY：姿态稳定后保持，不进入区域动作
    uint8_t debug_ring;                                          // 调试 READY 选择的圆环号，1..3
    float heading_lock_yaw_deg;                                  // 进入区域时锁定的实测航向，单位 deg
    bool heading_lock_valid;                                     // 航向锁定是否有效；不是电机到位反馈
    uint8_t qr_mode_retry_count;                                 // 扫码结束后切换跟踪模式的重试次数
    float qr_dm_target;                                          // 扫码姿态的达妙目标，单位 rad；由起点选择覆盖
    bool qr_preparing;                                          // QR机构准备已启动；到点授权与准备完成分别确认
    bool qr_posture_ready;                                      // QR稳定窗口已在行驶期间完成，不能到点后重新计时
    uint32_t qr_prepare_tick;                                   // 扫码准备开始时刻，单位ms
    bool position_retry_sent;
    bool chassis_control_granted;                                // 固定导航到位后授权区域视觉接管底盘
    Camera_Revice_QrTask_t qr_task;                              // 扫码得到的两批颜色和圆环位置，跨区域共用
    bool qr_task_valid;                                          // 二维码任务缓存是否已通过解析并被接收
    MissionAreaActionPhase_t phase;                              // 当前执行阶段；数值顺序保持与拆分前一致
} MissionAreaContext_t;

/*============================== 区域内部接口：ctx 必须指向有效上下文 ==============================*/
bool MissionAreaQr_Start(MissionAreaContext_t *ctx, uint8_t action_arg, uint32_t timeout_ms);
bool MissionAreaRough_Start(MissionAreaContext_t *ctx,
                            uint8_t action,
                            uint8_t action_arg,
                            uint32_t timeout_ms);
bool MissionAreaStorage_Start(MissionAreaContext_t *ctx,
                              uint8_t action,
                              uint8_t action_arg,
                              uint32_t timeout_ms);
bool MissionAreaRaw_Start(MissionAreaContext_t *ctx, uint8_t action, uint8_t action_arg);
bool MissionAreaRaw_Anchor(MissionAreaContext_t *ctx);
bool MissionAreaRaw_StartDebugReady(MissionAreaContext_t *ctx, uint8_t batch);
bool MissionAreaQr_Process(MissionAreaContext_t *ctx, uint32_t now);
void MissionAreaRaw_Process(MissionAreaContext_t *ctx, uint32_t now);
void MissionAreaAction_LightOn(void);
void MissionAreaAction_LightOff(void);
bool MissionAreaAction_TimeReached(uint32_t now, uint32_t deadline);
bool MissionAreaAction_LockHeading(MissionAreaContext_t *ctx);
void MissionAreaAction_RecordFault(MissionAreaContext_t *ctx, uint8_t kind);
void MissionAreaAction_Fault(MissionAreaContext_t *ctx);
bool MissionAreaAction_ApplyPosition(MissionAreaContext_t *ctx,
                                     const Camera_Revice_Position_t *position);
bool MissionAreaAction_RingPositionAligned(MissionAreaContext_t *ctx,
                                           const Camera_Revice_Position_t *position,
                                           bool storage);
bool MissionAreaAction_RebaseRoughAnchor(MissionAreaContext_t *ctx);
bool MissionAreaAction_RebaseStorageAnchor(MissionAreaContext_t *ctx);
uint8_t MissionAreaAction_GetRoughRingOrderAt(MissionAreaContext_t *ctx, uint8_t index);
uint8_t MissionAreaAction_GetRoughRingOrder(MissionAreaContext_t *ctx);
bool MissionAreaAction_StartGrPick(MissionAreaContext_t *ctx, uint8_t ring, uint8_t target_slot);
uint8_t MissionAreaAction_GetStorageRingOrder(MissionAreaContext_t *ctx);
uint8_t MissionAreaAction_GetStorageSourceSlot(MissionAreaContext_t *ctx);
void MissionAreaAction_ProcessRingAction(MissionAreaContext_t *ctx, uint32_t now, bool storage);
void MissionAreaRough_Process(MissionAreaContext_t *ctx, uint32_t now);
void MissionAreaStorage_Process(MissionAreaContext_t *ctx, uint32_t now);

#endif /* MISSION_AREA_INTERNAL_H */
