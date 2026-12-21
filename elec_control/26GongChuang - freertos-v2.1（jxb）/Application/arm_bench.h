#ifndef ARM_BENCH_H
#define ARM_BENCH_H

#include "vision_link.h"

enum {
    ARM_BENCH_OFF, ARM_BENCH_ARMED, ARM_BENCH_PREPARING, ARM_BENCH_READY,
    ARM_BENCH_FOLLOW, ARM_BENCH_ALIGNED, ARM_BENCH_STOPPED, ARM_BENCH_FAULT,
    ARM_BENCH_DESCENDING, ARM_BENCH_AT_DEPTH, ARM_BENCH_RAISING, ARM_BENCH_PICK_DONE,
    ARM_BENCH_RELEASING, ARM_BENCH_Z_HELD, ARM_BENCH_Z_RESET_WAIT
};
enum {
    ARM_BENCH_NO_REASON, ARM_BENCH_NOT_READY, ARM_BENCH_LOST,
    ARM_BENCH_LIMIT, ARM_BENCH_MOTION_FAULT, ARM_BENCH_TIMEOUT,
    ARM_BENCH_Z_RANGE, ARM_BENCH_Z_CLEARANCE, ARM_BENCH_CLAW_CLOSED,
    ARM_BENCH_PICK_TIMEOUT, ARM_BENCH_SETUP_TIMEOUT
};
enum { ARM_BENCH_XY, ARM_BENCH_EXTEND_ONLY, ARM_BENCH_YAW_ONLY };

typedef struct {
    VisionTrackSample vision;
    float yaw_deg, out_mm, down_mm;
    uint8_t state, reason, aligned_frames, pose_valid, pick_pending, z_error, z_held;
} ArmBenchStatus;

uint8_t ArmBench_Active(void);
uint8_t ArmBench_Tracking(void);
uint8_t ArmBench_Arm(void);
uint8_t ArmBench_Prepare(void);
uint8_t ArmBench_Start(uint8_t axes, uint32_t now);
uint8_t ArmBench_RequestZ(float down_mm, uint8_t grab, uint32_t now);
/* 结束低位调试，Z 回试降之前的高度，XY 保持。 */
uint8_t ArmBench_ResetZ(uint32_t now);
uint8_t ArmBench_Release(uint32_t now);
void ArmBench_Heartbeat(uint32_t now);
void ArmBench_Stop(uint8_t reason);
/* sample为空时通知本地接收异常，不更新串口收帧时间。 */
void ArmBench_Sample(const VisionTrackSample *sample, uint32_t now);
void ArmBench_Poll(uint32_t now);
const ArmBenchStatus *ArmBench_GetStatus(void);

/* 放置台架，同一通信任务调用。角度为度，伸出及从回零位下降为毫米。
 * 例如 SETUP_PLACE 使用指定水平点和放置下降量，抬起后报告 SETUP_DONE。 */
uint8_t ArmBench_SetupReady(void);
/* SETUP_PARK_VIEW 完成后，检查实测三轴是否仍保持该次对车姿态。同一通信任务调用。 */
uint8_t ArmBench_AtParkingView(void);
typedef struct {
    float yaw, out, down;
} ArmBenchPose;
/* 执行台架点位。托盘动作传 1~3 号仓，其余动作传 0。now 使用 HAL 毫秒计时。 */
uint8_t ArmBench_SetupStart(uint8_t action, float yaw, float out, float down,
                           const ArmBenchPose *custom, uint8_t tray_slot, uint32_t now);
uint8_t ArmBench_SetClaw(uint8_t open);
uint8_t ArmBench_SetupStatus(void);
uint8_t ArmBench_FixedLoad(void);
void ArmBench_SetupStop(void);

#endif
