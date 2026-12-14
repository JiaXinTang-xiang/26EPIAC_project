#ifndef MISSION_AREA_ACTION_RUNNER_H
#define MISSION_AREA_ACTION_RUNNER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    MISSION_AREA_ACTION_STATUS_IDLE = 0U,
    MISSION_AREA_ACTION_STATUS_ACTIVE = 1U,
    MISSION_AREA_ACTION_STATUS_HANDOFF_READY = 5U,                         // 已满足离开区域安全条件，机械收尾仍在后台执行
    MISSION_AREA_ACTION_STATUS_DONE = 2U,
    MISSION_AREA_ACTION_STATUS_FAULT = 3U,
    MISSION_AREA_ACTION_STATUS_STOP_FAILED = 4U
} MissionAreaActionStatus_t;

/*============================== 区域执行阶段：保留原枚举数值 ==============================*/
typedef enum
{
    MISSION_AREA_ACTION_PHASE_IDLE = 0U,                                   // 空闲或区域结束
    MISSION_AREA_ACTION_PHASE_QR_WAIT_POSTURE_DM,                          // 等待扫码姿态达妙斜坡结束；升降与其并行后再进入稳定等待
    MISSION_AREA_ACTION_PHASE_POSTURE,                                     // 等待扫码升降运动预算及姿态稳定
    MISSION_AREA_ACTION_PHASE_QR_WAIT_MODE_ACK,                            // 等待扫码模式 1 确认；允许持续重试
    MISSION_AREA_ACTION_PHASE_WAIT_QR,                                     // 等待有效二维码任务；超时重新请求扫码
    MISSION_AREA_ACTION_PHASE_QR_RETURN_LIFT,                              // 下发扫码后的升降安全高度
    MISSION_AREA_ACTION_PHASE_QR_RETURN_DM,                                // 启动扫码后的达妙回转
    MISSION_AREA_ACTION_PHASE_QR_WAIT_RETURN_DM,                           // 等待回转软件斜坡结束
    MISSION_AREA_ACTION_PHASE_QR_RETURN_DM_SETTLE,                         // 等待回转稳定后切跟踪模式 2
    MISSION_AREA_ACTION_PHASE_QR_WAIT_RETURN_LIFT,                         // 等待升降运动预算及稳定时间
    MISSION_AREA_ACTION_PHASE_QR_WAIT_TRACK_ACK,                           // 等待跟踪模式确认后允许离开扫码区
    MISSION_AREA_ACTION_PHASE_RAW_POSTURE,                                 // 等待原料识别达妙软件斜坡结束
    MISSION_AREA_ACTION_PHASE_RAW_POSTURE_SETTLE,                          // 等待原料识别伸出姿态稳定
    MISSION_AREA_ACTION_PHASE_RAW_SEND_BATCH,                              // 发送原料批次启动及颜色顺序
    MISSION_AREA_ACTION_PHASE_RAW_WAIT_BATCH_ACK,                          // 等待相机确认原料批次
    MISSION_AREA_ACTION_PHASE_RAW_TRACK_BLOCK,                             // 选择当前目标并准备观察
    MISSION_AREA_ACTION_PHASE_RAW_WAIT_GRAB_READY,                         // 等待新鲜匹配位置及抓取许可
    MISSION_AREA_ACTION_PHASE_RAW_START_GRAB,                              // 新鲜定位确认短时停稳后启动当前物料抓放动作
    MISSION_AREA_ACTION_PHASE_RAW_WAIT_GRAB,                               // 等待抓放结果或最后一件释放事件
    MISSION_AREA_ACTION_PHASE_RAW_WAIT_REARM_EXTEND,                       // 等待恢复下一件识别伸出姿态
    MISSION_AREA_ACTION_PHASE_RAW_SEND_RESULT,                             // 上报当前物料抓取结果
    MISSION_AREA_ACTION_PHASE_RAW_WAIT_RESULT_ACK,                         // 等待结果确认后才推进下标
    MISSION_AREA_ACTION_PHASE_RAW_SEND_IDLE,                               // 请求相机结束批次
    MISSION_AREA_ACTION_PHASE_RAW_WAIT_IDLE_ACK,                           // 等待相机批次结束确认
    MISSION_AREA_ACTION_PHASE_RAW_WAIT_DEPARTURE,                          // 等待机械安全收尾后允许离开
    MISSION_AREA_ACTION_PHASE_ROUGH_POSTURE,                               // 等待区域识别达妙软件斜坡结束
    MISSION_AREA_ACTION_PHASE_ROUGH_POSTURE_SETTLE,                        // 等待视觉识别伸出姿态稳定
    MISSION_AREA_ACTION_PHASE_ROUGH_MOVE,                                  // 准备圆环锚点或直接进入下一件动作
    MISSION_AREA_ACTION_PHASE_ROUGH_MOVE_SETTLE,                           // 开启圆环视觉并装载对中预算
    MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_ALIGN,                            // 等待圆环视觉对中
    MISSION_AREA_ACTION_PHASE_ROUGH_START_PLACE,                           // 启动粗加工放置
    MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_PLACE,                            // 等待粗加工放置完成
    MISSION_AREA_ACTION_PHASE_ROUGH_STOP_CAMERA,                           // 原枚举保留阶段；当前无独立处理分支
    MISSION_AREA_ACTION_PHASE_ROUGH_START_GR_PICK,                         // 启动粗加工圆环回收
    MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_GR_PICK,                          // 等待粗加工回收完成
    MISSION_AREA_ACTION_PHASE_ROUGH_RETURN_DM,                             // 保留的达妙行驶目标与转盘回位步骤
    MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_RETURN_DM,                        // 等待回位软件斜坡结束
    MISSION_AREA_ACTION_PHASE_ROUGH_RETURN_DM_SETTLE,                      // 等待回位稳定后结束区域
    MISSION_AREA_ACTION_PHASE_STORAGE_POSTURE,                             // 等待区域识别达妙软件斜坡结束
    MISSION_AREA_ACTION_PHASE_STORAGE_POSTURE_SETTLE,                      // 等待视觉识别伸出姿态稳定
    MISSION_AREA_ACTION_PHASE_STORAGE_MOVE,                                // 准备圆环锚点或直接进入下一件动作
    MISSION_AREA_ACTION_PHASE_STORAGE_MOVE_SETTLE,                         // 开启圆环视觉并装载对中预算
    MISSION_AREA_ACTION_PHASE_STORAGE_WAIT_ALIGN,                          // 等待圆环视觉对中
    MISSION_AREA_ACTION_PHASE_STORAGE_START_GRAB,                          // 启动暂存放置或颜色匹配堆叠
    MISSION_AREA_ACTION_PHASE_STORAGE_WAIT_GRAB,                           // 等待暂存放置/堆叠完成
    MISSION_AREA_ACTION_PHASE_STORAGE_STOP_CAMERA,                         // 原枚举保留阶段；当前无独立处理分支
    MISSION_AREA_ACTION_PHASE_STORAGE_RETURN_DM,                           // 保留的达妙行驶目标与转盘回位步骤
    MISSION_AREA_ACTION_PHASE_STORAGE_WAIT_RETURN_DM,                      // 等待回位软件斜坡结束
    MISSION_AREA_ACTION_PHASE_STORAGE_RETURN_DM_SETTLE,                     // 等待回位稳定后结束区域
    MISSION_AREA_ACTION_PHASE_RAW_WAIT_APPROACH                             // 达妙/伸缩已启动，等待底盘到达原料逼近点
} MissionAreaActionPhase_t;

/*============================== 只读诊断：等待码与快照 ==============================*/
typedef enum
{
    MISSION_AREA_ACTION_WAIT_NONE = 0U,             // 无等待
    MISSION_AREA_ACTION_WAIT_DM_RAMP,               // 等待软件斜坡；不是编码器反馈
    MISSION_AREA_ACTION_WAIT_BUDGET,                // 等待动作预算或稳定时间
    MISSION_AREA_ACTION_WAIT_CAMERA_SEND,           // 等待发送相机请求
    MISSION_AREA_ACTION_WAIT_CAMERA_ACK,            // 等待相机 ACK；重试不重置计时
    MISSION_AREA_ACTION_WAIT_QR_RESULT,             // 等待二维码结果
    MISSION_AREA_ACTION_WAIT_POSITION,              // 等待新鲜匹配位置
    MISSION_AREA_ACTION_WAIT_GRAB_READY,            // 等待一次性抓取许可
    MISSION_AREA_ACTION_WAIT_MECHANICAL,            // 等待机械动作完成
    MISSION_AREA_ACTION_WAIT_RING_ALIGN,            // 等待圆环视觉对中
    MISSION_AREA_ACTION_WAIT_DISPATCH               // 等待动作下发
} MissionAreaActionWaitReason_t;

typedef struct
{
    uint8_t action;                  // 当前区域动作
    uint8_t action_arg;              // 当前区域参数
    uint8_t status;                  // 区域执行状态
    uint8_t phase;                   // 区域执行阶段
    uint8_t wait_reason;             // 当前等待原因
    uint8_t target_index;            // 目标下标；255 表示无目标
    uint8_t target_color;            // 目标颜色；0 表示未知
    uint8_t target_ring;             // 目标圆环；0 表示未知
    uint16_t session;                // 原料协议会话
    uint8_t mechanical_result;       // 清理前机械动作结果
    uint8_t mechanical_busy;         // 机械忙碌状态
    uint8_t camera_error;            // 相机最近错误码
    uint8_t flags;                   // bit0 二维码有效；bit1 并行收尾
    uint8_t retry_count;             // 跟踪模式重试计数
    uint8_t fault_kind;              // 0 无；1 区域失败；2 取消停机失败
    uint32_t action_elapsed_ms;      // 区域经过时间
    uint32_t phase_elapsed_ms;       // 阶段经过时间
    uint32_t wait_elapsed_ms;        // 当前等待经过时间
    uint32_t tick;                   // 快照时刻
} MissionAreaActionDiagnostics_t;

void MissionAreaAction_GetDiagnostics(MissionAreaActionDiagnostics_t *diagnostics);
/* 无首次故障时返回 false；NULL 仅查询有效标志，不写输出。 */
bool MissionAreaAction_GetFirstFault(MissionAreaActionDiagnostics_t *diagnostics);

void MissionAreaAction_Init(void);
bool MissionAreaAction_Start(uint8_t action,
                             uint8_t action_arg,
                             uint32_t timeout_ms);
/* 调试接口：只把粗加工/暂存机械臂带到识别前工作姿态，不启动放置/堆叠。 */
bool MissionAreaAction_StartDebugReady(uint8_t action,
                                       uint8_t ring,
                                       uint8_t batch);
/* 调试接口：接收一次待取二维码缓存后执行真实区域动作；正式路线不走此入口。 */
bool MissionAreaAction_StartDebugAction(uint8_t action,
                                        uint8_t ring,
                                        uint8_t batch);
void MissionAreaAction_Process(void);
MissionAreaActionStatus_t MissionAreaAction_GetStatus(void);
void MissionAreaAction_Cancel(void);
/* 固定导航确认到点后授权区域；扫码只授权启动相机，不重启途中姿态准备。 */
void MissionAreaAction_GrantChassisControl(void);

#endif /* MISSION_AREA_ACTION_RUNNER_H */
