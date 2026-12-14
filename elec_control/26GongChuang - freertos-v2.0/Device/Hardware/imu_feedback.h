#ifndef IMU_FEEDBACK_H
#define IMU_FEEDBACK_H
#include <stdint.h>

/* 通用反馈：度、度/秒；逆时针为正的约定须由实际安装验证。
 * sequence为0表示尚无有效数据；角度和角速度分别记录到帧时刻，不假装同步。
 */
typedef struct {
    float yaw_deg, rate_deg_s;
    uint32_t angle_tick_ms, rate_tick_ms, angle_sequence, rate_sequence;
} IMUFeedback;

/* 任务内只读快照，非阻塞；不控制电机、不重置模块角度。 */
void IMU_GetFeedback(IMUFeedback *feedback);

/* 上电校准通过才允许开始路线。状态可由按键、跑图和串口任务读取。 */
typedef enum {
    IMU_BOOT_WAIT, IMU_BOOT_COLLECT, IMU_BOOT_VERIFY, IMU_BOOT_READY, IMU_BOOT_FAILED, IMU_BOOT_WAIT_ARM
} IMUBootCalState;
IMUBootCalState IMU_GetBootCalState(void);
#endif
