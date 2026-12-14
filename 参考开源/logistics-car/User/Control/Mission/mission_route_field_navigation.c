#include "navigation_config.h"
#include "debug_config.h"
#include "mission_route.h"
#include "mission_config.h"

#include <stdio.h>
#include <math.h>

#include "field_navigation.h"
#include "localization.h"

/* 适配器只读取公开路线查询接口，前瞻不会推进路线或授权区域离开。 */
static MissionRoute_t *field_navigation_bound_route;

static bool MissionRoute_FieldNavigation_Start(float x_mm,
                                               float y_mm,
                                               float yaw_deg,
                                               uint32_t timeout_ms,
                                               uint16_t acceptance_mm,
                                               uint8_t flags)
{
    /* 上位机旧路线可能只给短段很小的预算；正式路线统一提供较宽松
     * 的终止上限，不影响位置、速度、定位新鲜度或正常完成时机。 */
    if (timeout_ms < MISSION_ROUTE_NAV_MIN_TIMEOUT_MS)
        timeout_ms = MISSION_ROUTE_NAV_MIN_TIMEOUT_MS;
    bool pass_through = (flags & MISSION_ROUTE_FLAG_PASS_THROUGH) != 0U;
    MissionRoute_Waypoint_t current;
    bool qr_dock = MissionRoute_GetCurrent(field_navigation_bound_route, &current) &&
        current.action == MISSION_ROUTE_ACTION_SCAN_QR;
    if (qr_dock)
    {
        /* 兼容已上传的普通宽容差扫码点；先精确停车才允许开始相机流程。 */
        pass_through = false;
        if (acceptance_mm == 0U || acceptance_mm > MISSION_QR_DOCK_ACCEPTANCE_MM)
        {
            acceptance_mm = MISSION_QR_DOCK_ACCEPTANCE_MM;
        }
    }

    if ((flags & MISSION_ROUTE_FLAG_ENTRY_ROTATE)!=0U)
    {
        MissionRoute_Waypoint_t point,previous;
        MissionRoute_t *route=field_navigation_bound_route;
        if (!MissionRoute_GetCurrent(route,&point) || point.entry_length_mm<=0.0f || route->waypoint_index==0U) return false;
        previous=route->waypoints[route->waypoint_index-1U];
        return FieldNavigation_SetEntryRotationTarget(previous.x_mm,previous.y_mm,
            x_mm,y_mm,yaw_deg,point.corner_sweep_deg,timeout_ms);
    }

    if ((flags & MISSION_ROUTE_FLAG_PIVOT_BR_CW) != 0U)
    {
        MissionRoute_Waypoint_t point;
        if (!MissionRoute_GetCurrent(field_navigation_bound_route,&point)) return false;
        return FieldNavigation_SetCornerTarget(x_mm,y_mm,yaw_deg,point.corner_radius_mm,
            point.corner_sweep_deg,(flags & MISSION_ROUTE_FLAG_REVERSE)!=0U,timeout_ms);
    }

    if ((flags & MISSION_ROUTE_FLAG_IGNORE_YAW) != 0U)
    {
        field_pose_t pose;
        if (Localization_Get_Pose(&pose))
        {
            yaw_deg = pose.yaw_deg;
        }
    }

    /* A same-position turn must settle the chassis heading before the next
     * segment.  Never allow a TURN_IN_PLACE waypoint to pass through. */
    if ((flags & MISSION_ROUTE_FLAG_TURN_IN_PLACE) != 0U)
    {
        pass_through = false;
#if FIELD_NAV_DIAGNOSTIC_LOG
        printf("[ROUTE TURN] x=%.1f y=%.1f yaw=%.2f flags=0x%02X\r\n",
               (double)x_mm, (double)y_mm, (double)yaw_deg,
               (unsigned)flags);
#endif
        return FieldNavigation_SetTurnInPlaceTarget(
            x_mm, y_mm, yaw_deg, timeout_ms, acceptance_mm);
    }

    {
        field_pose_t pose;
        MissionRoute_NavigationProfile_t constraints;
        FieldNavigationRouteProfile_t profile = {0};
        profile.stop_profile = qr_dock; /* 扫码停靠始终连续制动，不依赖全局试验开关。 */
        if (Localization_Get_Pose(&pose) &&
            MissionRoute_GetNavigationProfile(field_navigation_bound_route,
                pose.x_mm, pose.y_mm, &constraints))
        {
            profile.direction_x = constraints.direction_x;
            profile.direction_y = constraints.direction_y;
            /* 横移即使来自旧路线经过点，也必须按本站停车，不跨点保速。 */
            float heading=yaw_deg*3.14159265f/180.0f;
            if (fabsf(-sinf(heading)*profile.direction_x+cosf(heading)*profile.direction_y)>=
                FIELD_NAV_ROUTE_LATERAL_RATIO) pass_through=false;
            MissionRoute_t *route=field_navigation_bound_route;
            if (route!=NULL && route->waypoint_index+1U<route->waypoint_count)
            {
                const MissionRoute_Waypoint_t *next=&route->waypoints[route->waypoint_index+1U];
                float nx=next->x_mm-x_mm,ny=next->y_mm-y_mm,n=hypotf(nx,ny);
                float next_heading=next->yaw_deg*3.14159265f/180.0f;
                if (n>0.001f && next->entry_length_mm==0.0f &&
                    (next->flags & (MISSION_ROUTE_FLAG_TURN_IN_PLACE|MISSION_ROUTE_FLAG_PIVOT_BR_CW))==0U &&
                    fabsf(-sinf(next_heading)*nx+cosf(next_heading)*ny)/n>=FIELD_NAV_ROUTE_LATERAL_RATIO)
                {
                    /* 旧路线也不能从高速直线直接切侧移；先在侧移起点完成停车。 */
                    pass_through=false;
                    if (acceptance_mm==0U || acceptance_mm>FIELD_NAV_ROUTE_LATERAL_ACCEPTANCE_MM)
                        acceptance_mm=FIELD_NAV_ROUTE_LATERAL_ACCEPTANCE_MM;
                }
            }
            if (pass_through)
            {
                profile.continuation_mm = constraints.continuation_mm;
                profile.entry_speed_mm_s = constraints.entry_speed_mm_s;
                profile.corner_merge = constraints.corner_merge;
                profile.turn_approach = constraints.turn_acceptance_mm > 0U;
                if (profile.turn_approach) acceptance_mm = constraints.turn_acceptance_mm;
            }
        }
        return FieldNavigation_SetRouteTargetWithProfile(
            x_mm, y_mm, yaw_deg, timeout_ms, acceptance_mm, !pass_through,
            qr_dock ? MISSION_QR_DOCK_YAW_TOLERANCE_DEG :
                !pass_through && (flags & MISSION_ROUTE_FLAG_STOP_ACTION) != 0U ?
                    MISSION_ROUTE_DOCK_YAW_TOLERANCE_DEG : FIELD_NAV_YAW_DEADBAND_DEG,
            &profile);
    }
}

static MissionRoute_NavigationStatus_t
MissionRoute_FieldNavigation_GetStatus(void)
{
    switch (FieldNavigation_GetState())
    {
    case FIELD_NAV_ACTIVE:
        return MISSION_ROUTE_NAV_ACTIVE;
    case FIELD_NAV_DONE:
        return MISSION_ROUTE_NAV_DONE;
    case FIELD_NAV_FAULT:
        return MISSION_ROUTE_NAV_FAULT;
    case FIELD_NAV_IDLE:
    default:
        return MISSION_ROUTE_NAV_IDLE;
    }
}

static void MissionRoute_FieldNavigation_Cancel(void)
{
    FieldNavigation_Cancel();
}

bool MissionRoute_BindFieldNavigation(MissionRoute_t *route)
{
    const MissionRoute_Callbacks_t callbacks = {
        MissionRoute_FieldNavigation_Start,
        MissionRoute_FieldNavigation_GetStatus,
        MissionRoute_FieldNavigation_Cancel,
    };

    if (!MissionRoute_SetCallbacks(route, &callbacks)) return false;
    field_navigation_bound_route = route;
    return true;
}
