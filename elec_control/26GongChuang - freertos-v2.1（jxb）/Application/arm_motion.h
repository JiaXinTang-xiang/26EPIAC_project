#ifndef ARM_MOTION_H
#define ARM_MOTION_H

#include "bsp.h"
#include "arm_config.h"
#include <stdbool.h>

/* 上电自动回零：先升降轴到顶并确认清零，再伸缩轴缩回并确认清零。
 * 一次上电只执行一次；任何失败均锁定，不重试、不接受手动回零请求。 */

typedef enum {
    ARM_HOME_WAITING = 0, /* 等待本次上电后的新速度、位置且速度为零。 */
    ARM_HOME_AXIS1,
    ARM_HOME_AXIS2,
    ARM_HOME_DONE,       /* 两轴完成、停稳、清零确认均通过，才允许建立毫米参考。 */
    ARM_HOME_FAILED      /* 本次上电锁定失败，禁止毫米运动。 */
} Arm_HomeStatus;

typedef enum {
    ARM_HOME_ERROR_NONE = 0,
    ARM_HOME_ERROR_READY_TIMEOUT,
    ARM_HOME_ERROR_SEND,
    ARM_HOME_ERROR_PROFILE,
    ARM_HOME_ERROR_DRIVER,
    ARM_HOME_ERROR_TIMEOUT,
    ARM_HOME_ERROR_FEEDBACK,
    ARM_HOME_ERROR_STOP,
    ARM_HOME_ERROR_ZERO
} Arm_HomeError;

/* 仅保存各轴的必要结果；第二轴失败不会覆盖第一轴的结果。
 * zero_confirmed 仅表示该轴清零通过，放行毫米运动必须检查整体 DONE。 */
typedef struct {
    uint32_t error;
    uint32_t send_result;
    uint32_t stop_result;
    uint32_t zero_result;
    uint32_t saw_running;
    uint32_t home_completed;
    uint32_t stopped;
    uint32_t zero_confirmed;
} Arm_HomeAxisResult;

extern volatile Arm_HomeStatus arm_home_status;
extern volatile Arm_HomeError arm_home_error;
extern volatile Arm_HomeAxisResult arm_home_axis_result[2];
Arm_HomeStatus Arm_GetHomeStatus(void);
bool Arm_HomingIsActive(void);
bool Arm_HomingSucceeded(void);
bool Arm_HomingFailed(void);
bool Arm_HomingAxisZeroConfirmed(uint8_t addr);
/* 由 Arm_MotionTask 单独调用，回零期间建议每5ms调用。
 * 活跃期间独占两轴CAN查询，其他任务保留接收解析，暂停主动查询和运动。
 * 内部按1号20ms、2号5ms限速；清零沿用最多1000ms阻塞确认。
 * DONE/FAILED 后不再发查询；后台运动反馈由 Stepcontrol 任务负责。 */
void Arm_HomingPoll(void);

/* 运动坐标：最高点/完全缩回端为0，向下/向外为负计数。 */


typedef enum {
    ARM_MOTION_WAIT_HOME = 0,
    ARM_MOTION_IDLE,
    ARM_MOTION_PENDING,
    ARM_MOTION_CLEARANCE,
    ARM_MOTION_MOVING,
    ARM_MOTION_DONE,
    ARM_MOTION_ERROR,
    ARM_MOTION_MOVING_BOTH
} ArmMotionState;

typedef enum {
    ARM_MOTION_ERROR_NONE = 0,
    ARM_MOTION_ERROR_HOME_FAILED,
    ARM_MOTION_ERROR_LIMIT,
    ARM_MOTION_ERROR_COLLISION_GUARD,
    ARM_MOTION_ERROR_FEEDBACK_LOST,
    ARM_MOTION_ERROR_NO_PROGRESS,
    ARM_MOTION_ERROR_MOVE_TIMEOUT,
    ARM_MOTION_ERROR_SEND,
    ARM_MOTION_ERROR_STOP,
    ARM_MOTION_ERROR_HANDOFF_TIMEOUT,
    ARM_MOTION_ERROR_NOT_SETTLED,
    ARM_MOTION_ERROR_ABORTED
} ArmMotionError;

/* 只读状态；错误锁存。固定抓取回观察位可以恢复已停稳的部分故障。
 * DONE只表示本次毫米请求完成；IDLE仅表示回零后尚无运动请求。
 * STOP错误表示停机指令发送失败，不能据此认为实机已停止。 */
extern volatile ArmMotionState arm_motion_state;
extern volatile ArmMotionError arm_motion_error;
void Arm_MotionTask(void *pvParameters);

/* 下列接口仅供普通任务调用。毫米均为相对回零点的绝对坐标，向下/向外为正。
 * 1号毫米范围由丝杆导程和计数限位确定，2号在0～158毫米内按实测表分段插值。 */
HAL_StatusTypeDef Arm_MmToCounts(uint8_t addr, float distance_mm, int32_t *counts);
/* 检查指定伸出量能否下降到目标位置，无需额外伸出避让。 */
uint8_t Arm_PositionValid(float out_mm, float down_mm);

/* 仅ARM_HOME_DONE且新反馈交接完成后允许接收，一次一条，忙时HAL_BUSY。
 * home已DONE但motion仍WAIT_HOME时返回HAL_BUSY，交接上限1000ms。
 * HAL_OK仅表示请求已接收，不代表到位；无调用不产生普通位置运动。
 * 两段避让共用忙状态；每段保留600ms无进展、99s运动超时。
 * 等待IsBusy为0后，检查state为DONE且error为NONE确认成功。 */
HAL_StatusTypeDef Arm_LiftToMm(float down_mm, uint16_t speed_rpm);
/* 保持伸缩，运动任务以最新反馈复查防撞，拒绝需要避让的下降。 */
HAL_StatusTypeDef Arm_LiftOnlyToMm(float down_mm, uint16_t speed_rpm);
HAL_StatusTypeDef Arm_ExtendToMm(float out_mm, uint16_t speed_rpm);
/* 视觉跟随专用。运行中覆盖2号目标，运动任务负责限位、防撞和发送。 */
HAL_StatusTypeDef Arm_TrackExtendToMm(float out_mm);
/* 两轴共用一条请求。普通高度同时运动，下降进入低位时先伸出，低位缩回前先抬升。 */
HAL_StatusTypeDef Arm_MoveBothToMm(float down_mm, float out_mm,
                                  uint16_t lift_rpm, uint16_t extend_rpm);
uint8_t Arm_IsBusy(void);
/* 由运动任务撤销待执行动作或停止当前两轴运动，供协同动作故障时调用。 */
void Arm_RequestMotionStop(void);

/* 已回零且两轴有停机后的新反馈时，解除可恢复的运动锁存。 */
uint8_t Arm_TryRecoverStoppedMotion(void);

/* 要求回零DONE；新鲜度沿用驱动300ms，过期/未收到返回HAL_BUSY。
 * 非法地址、空指针、未回零或超出标定范围返回HAL_ERROR，失败时不修改输出。 */
HAL_StatusTypeDef Arm_GetPositionMm(uint8_t addr, float *distance_mm);

#endif  // ARM_MOTION_H
