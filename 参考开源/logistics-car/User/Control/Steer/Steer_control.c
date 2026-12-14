#include "Steer_control.h"

void Steer_Init(void)
{
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0U);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
}

/*=====================================================夹爪舵机====================================================*/
void Steer_Claw_Open(void)
{
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,CLAW_FULL_OPEN_PWM);
}

void Steer_Claw_Work_Open(void)
{
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,CLAW_WORK_OPEN_PWM);
}

void Steer_Claw_Close(void)
{
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,CLAW_CLOSE_PWM);
}
/*=====================================================转盘舵机====================================================*/
void Steer_Turntable_One(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, TURNTABLE_ONE);
}

void Steer_Turntable_Two(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, TURNTABLE_TWO);
}

void Steer_Turntable_Three(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, TURNTABLE_THREE);
}
/*=====================================================补光板====================================================*/
void Light_On(void)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, LIGHT_ON);
}

void Light_Close(void)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, LIGHT_CLOSE);
}
