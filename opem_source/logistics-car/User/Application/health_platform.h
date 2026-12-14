#ifndef CAR_HEALTH_PLATFORM_H
#define CAR_HEALTH_PLATFORM_H

#include <stdbool.h>
#include <stdint.h>

/* 固定布局，校验和及版本校验；仅尝试保留供电下的软件/看门狗复位记录，不保证断电。 */
typedef struct
{
    uint32_t magic, version, reason, subject, detail, tick;
    uint32_t control_stage, route_state, waypoint, route_stage;
    uint32_t phase, session, target_index, task_sequences[3];
    uint32_t cfsr, hfsr, bfar, mmfar, checksum;
} HealthRetainedRecord_t;

void HealthPlatform_EarlyInit(void);
bool HealthPlatform_StartWatchdog(void);
void HealthPlatform_RefreshWatchdog(void);
void HealthPlatform_SaveRecord(const HealthRetainedRecord_t *record);
bool HealthPlatform_GetBootRecord(uint32_t *reset_flags, HealthRetainedRecord_t *record);

#endif
