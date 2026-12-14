#ifndef JY62_FEEDBACK_H
#define JY62_FEEDBACK_H
#include "imu_feedback.h"

/* 旧模块/电脑测试的源码兼容入口；新代码统一使用IMU命名，不另建一份反馈。 */
typedef IMUFeedback JY62Feedback;
#define JY62_GetFeedback IMU_GetFeedback
#define JY62_AngleValid IMU_AngleValid
#define JY62_LastAngleTick IMU_LastAngleTick
#define jy62_overrun_count imu_overrun_count
#endif
