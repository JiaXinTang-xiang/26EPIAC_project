#ifndef FIELD_TRAJECTORY_TRACKER_H
#define FIELD_TRAJECTORY_TRACKER_H

#include <stdbool.h>

typedef enum
{
    FIELD_TRAJECTORY_TRACKER_IDLE = 0,
    FIELD_TRAJECTORY_TRACKER_HANDLED,
    FIELD_TRAJECTORY_TRACKER_DONE,
    FIELD_TRAJECTORY_TRACKER_FAULT
} FieldTrajectoryTrackerResult_t;

void FieldTrajectoryTracker_Init(void);
/* 轨迹流有效时独占底盘速度输出；返回 HANDLED/DONE 表示导航主循环应让出本周期。 */
FieldTrajectoryTrackerResult_t FieldTrajectoryTracker_Process(void);

#endif
