#ifndef _ARM_CONTROL_H_
#define _ARM_CONTROL_H_

#include "arm_config.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "Emm_V5.h"

typedef enum {
  ARM_LIFT_PENDING,
  ARM_LIFT_SUCCEEDED,
  ARM_LIFT_FAILED
} Arm_Lift_Result_t;

bool Arm_Lift_Start_Confirmed(uint32_t target_pulses);
Arm_Lift_Result_t Arm_Lift_Poll_Confirmed(void);

bool Arm_Control_Init(void);

bool Arm_Extend_Move(int32_t pulse_delta);
bool Arm_Lift_Move(int32_t pulse_delta);

bool Arm_Extend_To(uint32_t target_pulses);
bool Arm_Lift_To(uint32_t target_pulses);

bool Arm_Lift_Is_Motion_Pending(void);

bool Arm_Extend_Is_Motion_Pending(void);

/* 立即停止伸缩和升降电机；急停后需重新初始化/归零才能继续定位。 */
bool Arm_Emergency_Stop(void);

#endif
