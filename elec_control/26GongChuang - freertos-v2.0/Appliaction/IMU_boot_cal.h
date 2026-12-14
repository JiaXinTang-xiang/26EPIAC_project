#ifndef IMU_BOOT_CAL_H
#define IMU_BOOT_CAL_H

#include <stdint.h>

/* 只由IMU任务初始化一次。USART6回调只交付已校验的寄存器应答。 */
void IMU_BootCalibrate(void);
void IMU_BootCalAcceptReply(const uint8_t frame[11]);

/* 读取本次上电复核的累计峰峰值，单位千分之一度；结束后保留，未开始时返回UINT32_MAX。 */
uint32_t IMU_GetBootSpanMdeg(void);

#endif
