#ifndef CAR_HEALTH_CONTROL_H
#define CAR_HEALTH_CONTROL_H
#include <stdbool.h>
/* 仅由 ControlTask 调用；监控任务不能直接执行设备恢复或停机。 */
bool HealthControl_BeginCycle(void);
void HealthControl_EndCycle(void);
bool HealthControl_PrintStatus(void);
#endif
