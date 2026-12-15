#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H

#include "can_driver.h"
#include "arm_config.h"

/* 开启达妙通信及运动任务，1、2号回零任务由启动文件独立创建。 */
#if (GIMBAL_CAN_ID < 1) || (GIMBAL_CAN_ID > 15)
#error "GIMBAL_CAN_ID must be 1..15"
#endif
/* 可选读取波特率代码；不修改波特率，发送固定使用现有 CAN1。 */
#define GIMBAL_CAN_NO_RID 0xFFU

/* 初始无应答、当前有应答、已有应答但过期。反馈另有独立标志。 */
typedef enum {
    GIMBAL_CAN_NO_RESPONSE = 0,
    GIMBAL_CAN_RESPONDING = 1,
    GIMBAL_CAN_EXPIRED = 2
} Gimbal_CanLink_t;

/* 仅接收中断写。读取多个字段时，序号应为同一偶数，或短暂屏蔽接收中断。
 * 参数掩码位序：MST、ESC、模式、软件版本、PMAX、VMAX、TMAX、波特率。
 * 范围掩码低三位分别表示三个范围为有限正数。原始量一直保留。 */
typedef struct {
    uint32_t sequence;
    uint32_t parameter_count;
    uint32_t feedback_count;
    uint32_t last_rx_tick;
    uint32_t last_parameter_tick;
    uint32_t last_feedback_tick;
    uint32_t parameter_request;
    uint32_t feedback_request;
    uint32_t mst_id;
    uint32_t esc_id;
    uint32_t mode;
    uint32_t software_version;
    uint32_t baud_code;
    float pmax;
    float vmax;
    float tmax;
    uint16_t position_raw;
    uint16_t velocity_raw;
    uint16_t torque_raw;
    uint8_t status;
    uint8_t mos_temperature;
    uint8_t rotor_temperature;
    uint8_t master_known;
    uint8_t parameter_mask;
    uint8_t range_mask;
    uint8_t last_rid;
} Gimbal_CanRx_t;

/* 仅任务写；总线发送成功不等于电机应答。所有时间单位为毫秒。
 * physical_valid=1 才可使用位置/速度/扭矩；温度及原始量不依赖范围。
 * 调试器可直接读取；业务任务复制整组数据须用短 PRIMASK 屏蔽中断。
 * taskENTER_CRITICAL 不能屏蔽本工程优先级为 0 的 CAN 接收中断。 */
typedef struct {
    uint32_t tx_attempt;
    uint32_t tx_success;
    uint32_t tx_failure;
    uint32_t timeout_count;
    uint32_t parameter_timeout_count;
    uint32_t feedback_timeout_count;
    uint32_t last_tx_tick;
    uint32_t last_hal_status;
    uint32_t last_can_error;
    uint32_t last_can_esr;
    uint32_t pending_parameter_tick;
    uint32_t pending_feedback_tick;
    float position;
    float velocity;
    float torque;
    uint8_t pending_rid;
    uint8_t feedback_pending;
    uint8_t link_state;
    uint8_t has_response;
    uint8_t has_feedback;
    uint8_t response_stale;
    uint8_t feedback_stale;
    uint8_t physical_valid;
} Gimbal_CanTaskState_t;

typedef struct {
    Gimbal_CanRx_t rx;
    Gimbal_CanTaskState_t task;
} Gimbal_CanState_t;

extern volatile Gimbal_CanState_t g_gimbal_can;

/* 云台启动、通信、角度和速度参数统一见arm_config.h。 */

/* 运动状态：写1保留原相对角度往返测试，写2停止并失能；
 * 写3由云台绝对角度接口使用，到位后持续保持。内部位置单位为原生弧度。
 * 原生正方向为逆时针，云台任务接口另做顺时针为正的转换。 */
typedef enum {
    GIMBAL_MOTION_IDLE = 0, GIMBAL_MOTION_ENABLE = 1,
    GIMBAL_MOTION_OUT = 2, GIMBAL_MOTION_HOLD = 3,
    GIMBAL_MOTION_RETURN = 4, GIMBAL_MOTION_STOP = 5,
    GIMBAL_MOTION_DONE = 6, GIMBAL_MOTION_ERROR = 7,
    GIMBAL_MOTION_PRECHECK = 8, GIMBAL_MOTION_READ_DETA = 9,
    GIMBAL_MOTION_READ_START = 10, GIMBAL_MOTION_WRITE_MODE = 11,
    GIMBAL_MOTION_READ_MODE = 12, GIMBAL_MOTION_READ_ACTUAL = 13,
    GIMBAL_MOTION_KEEP_POSITION = 14,
    GIMBAL_MOTION_READ_TIMEOUT = 15, GIMBAL_MOTION_WRITE_TIMEOUT = 16,
    GIMBAL_MOTION_VERIFY_TIMEOUT = 17
} Gimbal_MotionPhase_t;
typedef enum {
    GIMBAL_MOTION_OK = 0, GIMBAL_MOTION_ABORT = 1,
    GIMBAL_MOTION_FEEDBACK = 2, GIMBAL_MOTION_STATUS = 3,
    GIMBAL_MOTION_CONFIG = 4, GIMBAL_MOTION_CAN = 5,
    GIMBAL_MOTION_SEND = 6, GIMBAL_MOTION_ENVELOPE = 7,
    GIMBAL_MOTION_ENABLE_TIMEOUT = 8, GIMBAL_MOTION_TIMEOUT = 9,
    GIMBAL_MOTION_DISABLE = 10, GIMBAL_MOTION_REGISTER = 11,
    GIMBAL_MOTION_NO_PROGRESS = 12, GIMBAL_MOTION_OVERSPEED = 13
} Gimbal_MotionError_t;
/* 恰好七个32位字段，28字节；仅任务写，elapsed单位ms，send_count含FC/FD。 */
typedef struct {
    uint32_t phase;
    uint32_t error;
    float start_pos;
    float target_pos;
    float actual_pos;
    uint32_t elapsed;
    uint32_t send_count;
} Gimbal_MotionState_t;
extern volatile uint32_t g_gimbal_motion_request;
extern volatile Gimbal_MotionState_t g_gimbal_motion;

/* 保存本次启动后第一次触发云台CAN故障时的原始值，供烧录器只读查看。 */
typedef struct {
    uint32_t valid, tick_ms, phase, hal_error, esr;
} Gimbal_MotionCanFault_t;
extern volatile Gimbal_MotionCanFault_t g_gimbal_motion_can_fault;

/* ISR单写的寄存器回复邮箱；任务在短PRIMASK区复制，sequence为偶数时完整。
 * request为本机pending序号；CAN协议无事务号，无法识别同RID极晚的旧回复。 */
typedef struct {
    uint32_t sequence, request, tick, raw;
    uint8_t command, rid;
    uint16_t reserved;
} Gimbal_MotionRegReply_t;
extern volatile Gimbal_MotionRegReply_t g_gimbal_motion_regreply;

/* 任务单写，只读诊断；角度/速度请求使用deg、deg/s，其余位置为rad。 */
typedef struct {
    float angle_deg, speed_deg_s, deta, before_mode_pos, after_mode_pos;
    uint32_t mode_readback;
    uint8_t return_to_start, mode_ack;
    uint16_t reserved;
    uint32_t disable_confirmed;
} Gimbal_MotionConfig_t;
extern volatile Gimbal_MotionConfig_t g_gimbal_motion_config;

/* 普通任务调用：成功排队返回1；忙/终态/已有mailbox请求/非法参数返回0。
 * 相对入口角度边界仍为0<|angle|<=60；速度上限见GIMBAL_SPEED_LIMIT_DEG_S，return_to_start只能0或1。
 * 参数及mailbox在同一短PRIMASK区发布，不可在ISR调用。不自动解锁终态。 */
uint8_t Gimbal_RelativeMoveRequest(float angle_deg, float speed_deg_s, uint8_t return_to_start);

/* 云台任务调用：相对已标定物理零点的绝对角度，顺时针为正。
 * angle_deg允许±GIMBAL_MAX_TARGET_DEG，速度允许(0,GIMBAL_SPEED_LIMIT_DEG_S]，均见arm_config.h；就近转到目标。
 * 自动回零完成后可重复调用，每次须等到位保持后再发下一条。
 * 返回1代表请求已排队，0代表忙、故障或参数非法；运动完成看phase=14。
 * 此函数不改零点；只有单圈角度含义，不记录电线绕了多少圈。
 */
uint8_t Gimbal_MoveTo(float angle_deg, float speed_deg_s);

/* 返回先前保存的驱动器目标位置（g_gimbal_motion.target_pos，单位rad）。
 * 保留原目标圈数，避免重复抓放时逐批向同一方向多转一圈。 */
uint8_t Gimbal_MoveToRecordedPosition(float position_rad, float speed_deg_s);
uint8_t Gimbal_TrackPosition(float position_rad, float speed_deg_s);

/* 运动中的新鲜位置反馈进入给定角度范围时返回1，供其他轴提前接力。 */
uint8_t Gimbal_IsApproachingTarget(float tolerance_deg);
/* 丢弃排队的目标或中止正在执行的旋转，由云台任务负责失能。 */
void Gimbal_RequestMotionStop(void);

/* phase：0等通信，1正在回零，4正转到初始45度，2已在初始位置保持，3故障。
 * zero_reached=1表示本次上电已完成回零；随后自动顺时针到45度。
 * READY说明上电整套定位已完成，后续任务动作状态请检查g_gimbal_motion。
 * current_angle_deg为原生反馈取反后的角度，可能包含连续圈数。
 */
typedef struct {
    uint32_t phase;
    uint32_t error;
    uint32_t elapsed;
    float current_angle_deg;
    uint32_t zero_reached;
} Gimbal_HomeState_t;
extern volatile Gimbal_HomeState_t g_gimbal_home;

/* TIMEOUT为驱动器计数值；只有读回正确后才允许进入使能阶段。
 * 每次启动临时配置，不发送Flash保存，不影响已经保存的机械零点。
 */
typedef struct {
    uint32_t before_counts;
    uint32_t readback_counts;
    uint32_t write_ack;
    uint32_t configured;
} Gimbal_TimeoutState_t;
extern volatile Gimbal_TimeoutState_t g_gimbal_timeout;

/* 零点标定与试动共用同一任务，不在上电时自动写入零点。
 * request=1只读取当前位置；request=0x5A45524F执行一次保存零点。
 * phase：0待机，1确认静止，2读取原位置，3等待保存，4核对零位，
 * 5完成，6失败，7读取模式，8核对失能。单位均为输出轴弧度。
 * 完成后仍失能，不自动运动；断电保持能力必须另做实机验证。
 */
typedef struct {
    uint32_t phase;
    uint32_t error;
    uint32_t mode;
    uint32_t save_count;
    float before_pos;
    float after_pos;
    uint32_t elapsed;
} Gimbal_ZeroState_t;
extern volatile uint32_t g_gimbal_zero_request;
extern volatile Gimbal_ZeroState_t g_gimbal_zero;

/* 只创建一个任务。由主工程完成 CAN1 初始化、任务创建及标准帧分发。
 * 接收入口由CAN1中断串行调用，两个FIFO中断必须同优先级，不能互相抢占。
 * 不从任务并发调用接收入口，不自行注册回调。
 * 模块不初始化总线、不接管回调、不操作 OLED；回零和试动时临时写CTRL_MODE=2。
 * 启用AUTO_HOME时上电自动回零并保持；写2停止。重新标定前先关闭AUTO_HOME。 */
void Gimbal_ControlTask(void *argument);
void Gimbal_CanReceive(const CAN_Message_t *msg);

#endif
