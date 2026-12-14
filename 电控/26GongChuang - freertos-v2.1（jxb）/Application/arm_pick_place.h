#ifndef ARM_PICK_PLACE_H
#define ARM_PICK_PLACE_H

#include "stm32f4xx_hal.h"

typedef enum {
    ARM_PICK_PLACE_IDLE,
    ARM_PICK_PLACE_OBSERVING,
    ARM_PICK_PLACE_OBSERVED,
    ARM_PICK_PLACE_RUNNING,
    ARM_PICK_PLACE_DONE,
    ARM_PICK_PLACE_STOWING,
    ARM_PICK_PLACE_STOWED,
    ARM_PICK_PLACE_FAULT
} ArmPickPlaceState;

/* 由同一通信任务调用。伸出量从全缩回处向外量，下降量从最高点向下量。
 * 云台角度以标定零点为基准，顺时针为正。HAL_OK 表示接收指令。 */
HAL_StatusTypeDef ArmPickPlace_Observe(float out_mm, float down_mm, float angle_deg);
HAL_StatusTypeDef ArmPickPlace_Execute(float pick_down_mm, float place_angle_deg,
                                      float place_out_mm, float place_down_mm);
/* 放置并回到观测位后，收到离站请求再抬升、缩回。 */
HAL_StatusTypeDef ArmPickPlace_Stow(void);
ArmPickPlaceState ArmPickPlace_GetState(void);

/* KEY2启动连续抓放3件，使用 arm_config.h 的预设，完成后回上电初始位。 */
HAL_StatusTypeDef ArmPickPlace_StartKey2Cycle(void);
const char *ArmPickPlace_Key2Status(void);

/* 每个通信周期调用。作业许可失效时停止派发后续动作，保持夹爪目标。 */
void ArmPickPlace_Poll(uint8_t motion_allowed);

#endif
