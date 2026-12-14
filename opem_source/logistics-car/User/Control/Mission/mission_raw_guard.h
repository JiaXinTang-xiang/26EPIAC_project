#ifndef MISSION_RAW_GUARD_H
#define MISSION_RAW_GUARD_H

#include "mission_config.h"
#include "chassis_config.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* 纯几何检查供正式状态机和主机回归共用；锚点只在每批视觉交接时建立。 */
static inline bool MissionRawGuard_Inside(float dx, float dy, float margin)
{
    return isfinite(dx) && isfinite(dy) && isfinite(margin) &&
        dx + margin <= MISSION_RAW_TOWARD_LIMIT_MM &&
        dx - margin >= -MISSION_RAW_AWAY_LIMIT_MM &&
        fabsf(dy) + margin <= MISSION_RAW_TANGENT_LIMIT_MM;
}

static inline bool MissionRawGuard_Step(float dx, float dy, float yaw_deg,
                                        float forward, float left, float turn_deg,
                                        float in_flight_mm)
{
    float angle = yaw_deg * 0.01745329252f;
    /* 转动时车体四角也会接近边界，不能只检查车心的平移。 */
    float margin = MISSION_RAW_MOTION_RESERVE_MM + in_flight_mm +
        hypotf(CHASSIS_BODY_LENGTH_MM, CHASSIS_BODY_WIDTH_MM) * 0.5f *
        fabsf(turn_deg) * 0.01745329252f;
    float next_x = dx + cosf(angle) * forward - sinf(angle) * left;
    float next_y = dy + sinf(angle) * forward + cosf(angle) * left;
    return isfinite(yaw_deg) && isfinite(turn_deg) &&
        MissionRawGuard_Inside(dx, dy, MISSION_RAW_MOTION_RESERVE_MM) &&
        MissionRawGuard_Inside(next_x, next_y, margin);
}

static inline bool MissionRawGuard_PoseFresh(uint32_t now, uint32_t tick,
                                             bool valid)
{
    return valid && (uint32_t)(now - tick) <= MISSION_RAW_POSE_MAX_AGE_MS;
}

#endif
