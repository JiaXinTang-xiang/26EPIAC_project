#include "mission_route.h"
#include "mission_config.h"
#include "navigation_config.h"
#include "chassis_config.h"

#include <math.h>
#include <string.h>

static bool MissionRoute_HasCallbacks(const MissionRoute_t *route)
{
    return (route != NULL) &&
           (route->callbacks.start_navigation != NULL) &&
           (route->callbacks.get_navigation_status != NULL) &&
           (route->callbacks.cancel_navigation != NULL);
}

static bool MissionRoute_HasActionCallbacks(const MissionRoute_t *route)
{
    return (route != NULL) &&
           (route->action_callbacks.start_action != NULL) &&
           (route->action_callbacks.get_action_status != NULL) &&
           (route->action_callbacks.cancel_action != NULL);
}

/* 同一扫码阶段的首段导航即准备机械姿态；扫码授权仍等动作点导航完成。
 * 遇到其他业务动作或跨阶段即停止查找，不占用前一区域的机械上下文。 */
static const MissionRoute_Waypoint_t *MissionRoute_QrPreparationWaypoint(
    const MissionRoute_t *route)
{
    const MissionRoute_Waypoint_t *current = &route->waypoints[route->waypoint_index];
    for (unsigned index = route->waypoint_index; index < route->waypoint_count; index++)
    {
        const MissionRoute_Waypoint_t *candidate = &route->waypoints[index];
        if (current->stage_id != 0U && candidate->stage_id != 0U &&
            current->stage_id != candidate->stage_id) return NULL;
        if (candidate->action != MISSION_ROUTE_ACTION_NONE)
            return candidate->action == MISSION_ROUTE_ACTION_SCAN_QR ? candidate : NULL;
    }
    return NULL;
}

static bool MissionRoute_IsContinuousWaypoint(
    const MissionRoute_Waypoint_t *waypoint)
{
    if (waypoint == NULL)
    {
        return false;
    }

    return ((waypoint->flags & MISSION_ROUTE_FLAG_PASS_THROUGH) != 0U) &&
           ((waypoint->flags & MISSION_ROUTE_FLAG_STOP_ACTION) == 0U) &&
           ((waypoint->flags & MISSION_ROUTE_FLAG_TURN_IN_PLACE) == 0U);
}

/* 原料、粗加工和暂存动作点的最后视觉逼近由相机控制；若动作点前仍有
 * 转向后的固定平移段，先完成该段导航，再交接底盘控制权。 */
static bool MissionRoute_IsVisualActionWaypoint(
    const MissionRoute_Waypoint_t *waypoint)
{
    return (waypoint != NULL) &&
           ((waypoint->action == MISSION_ROUTE_ACTION_PICK_RAW) ||
            (waypoint->action == MISSION_ROUTE_ACTION_PLACE_ROUGH) ||
            (waypoint->action == MISSION_ROUTE_ACTION_PLACE_STORAGE)) &&
           ((waypoint->flags & MISSION_ROUTE_FLAG_STOP_ACTION) != 0U) &&
           ((waypoint->flags & MISSION_ROUTE_FLAG_TURN_IN_PLACE) == 0U);
}

/* 原料动作可以在 APPROACH 点提前准备，但动作点前仍可能有一段固定导航
 * （例如完成原地转向后再横移 100 mm）。只要动作点与上一航点不重合，
 * 必须先完成这段导航，视觉控制权才能交给区域动作。 */
static bool MissionRoute_VisualActionNeedsNavigation(
    const MissionRoute_t *route,
    const MissionRoute_Waypoint_t *waypoint)
{
    const MissionRoute_Waypoint_t *previous;

    if ((route == NULL) || (waypoint == NULL) ||
        (route->waypoint_index == 0U))
    {
        return false;
    }
    previous = &route->waypoints[route->waypoint_index - 1U];
    return (previous->x_mm != waypoint->x_mm) ||
           (previous->y_mm != waypoint->y_mm);
}

static bool MissionRoute_NextWaypointIsVisualAction(
    const MissionRoute_t *route)
{
    if ((route == NULL) ||
        (route->waypoint_index + 1U >= route->waypoint_count))
    {
        return false;
    }
    return MissionRoute_IsVisualActionWaypoint(
        &route->waypoints[route->waypoint_index + 1U]);
}

/* 粗加工末件夹爪张开后即可交接连续直线；原地转向仅在小角度时并行，
 * 大角度掉头仍等待区域动作完成，确保末件姿态和机械收尾保持安全。 */
static float MissionRoute_AngleDistance(float first_deg, float second_deg)
{
    float distance = fmodf(fabsf(first_deg - second_deg), 360.0f);
    return distance > 180.0f ? 360.0f - distance : distance;
}

bool MissionRoute_GetNavigationProfile(const MissionRoute_t *route,
                                       float from_x_mm, float from_y_mm,
                                       MissionRoute_NavigationProfile_t *profile)
{
    const MissionRoute_Waypoint_t *current;
    const MissionRoute_Waypoint_t *previous;
    float dx, dy, length, error_x, error_y, corridor_mm;
    uint16_t acceptance_mm;
    float min_cos = cosf(FIELD_NAV_ROUTE_JOIN_ANGLE_DEG *
                         3.14159265358979323846f / 180.0f);

    if (profile == NULL) return false;
    memset(profile, 0, sizeof(*profile));
    if ((route == NULL) || route->state != MISSION_ROUTE_STATE_ACTIVE ||
        route->waypoint_index >= route->waypoint_count ||
        !isfinite(from_x_mm) || !isfinite(from_y_mm)) return false;
    current = &route->waypoints[route->waypoint_index];
    acceptance_mm = current->acceptance_mm == 0U ?
        (uint16_t)FIELD_NAV_POSITION_DEADBAND_MM : current->acceptance_mm;
    error_x = current->x_mm - from_x_mm;
    error_y = current->y_mm - from_y_mm;
    dx = error_x;
    dy = error_y;
    if (route->waypoint_index > 0U)
    {
        previous = &route->waypoints[route->waypoint_index - 1U];
        dx = current->x_mm - previous->x_mm;
        dy = current->y_mm - previous->y_mm;
        /* 同坐标目标没有名义行驶方向，使用本次实际起点，不追溯旧转向前的航段。 */
        if (hypotf(dx, dy) <= 0.001f)
        {
            dx = error_x;
            dy = error_y;
        }
    }
    length = hypotf(dx, dy);
    if (length > 0.001f)
    {
        profile->direction_x = dx / length;
        profile->direction_y = dy / length;
    }
    if (!MissionRoute_IsContinuousWaypoint(current) ||
        current->action != MISSION_ROUTE_ACTION_NONE ||
        (current->flags & MISSION_ROUTE_FLAG_IGNORE_YAW) != 0U) return true;
    float heading=current->yaw_deg*3.14159265358979323846f/180.0f;
    if (fabsf(-sinf(heading)*profile->direction_x+cosf(heading)*profile->direction_y)>=
        FIELD_NAV_ROUTE_LATERAL_RATIO) return true; /* 横移不取得直线前瞻，旧上传帧也一致。 */
    if (route->waypoint_index + 1U < route->waypoint_count)
    {
        const MissionRoute_Waypoint_t *next = &route->waypoints[route->waypoint_index + 1U];
        if (next->entry_length_mm>0.0f)
            profile->entry_speed_mm_s=fminf(FIELD_NAV_ENTRY_ROTATE_SPEED_MM_S,
                next->entry_length_mm*FIELD_NAV_QR_PIVOT_MAX_MRAD_S/
                (fabsf(next->corner_sweep_deg)*3.14159265358979323846f/180.0f*1000.0f*FIELD_NAV_ENTRY_ROTATE_PEAK_FACTOR));
        if ((next->flags & MISSION_ROUTE_FLAG_TURN_IN_PLACE) != 0U &&
            hypotf(next->x_mm - current->x_mm, next->y_mm - current->y_mm) <= 0.001f)
        {
            uint16_t turn_mm = next->acceptance_mm == 0U ?
                (uint16_t)FIELD_NAV_POSITION_DEADBAND_MM : next->acceptance_mm;
            /* 转向仍需停车和 IMU 检查；只将前一平移的到位范围收紧到转向要求。 */
            profile->turn_acceptance_mm = acceptance_mm < turn_mm ? acceptance_mm : turn_mm;
        }
    }
    if (length <= 0.001f) return true;
    dx = profile->direction_x;
    dy = profile->direction_y;
    corridor_mm = fminf(FIELD_NAV_ROUTE_CROSS_TRACK_MM, (float)acceptance_mm);
    /* 偏移圆角出口后的短合流点不应被当成停车边界。只在同阶段、同航向、
     * 同行驶方向且下一段为浅折线时提供有限末速；不延长当前几何直线。 */
    if (route->waypoint_index > 0U && route->waypoint_index + 1U < route->waypoint_count &&
        (route->waypoints[route->waypoint_index-1U].flags & MISSION_ROUTE_FLAG_PIVOT_BR_CW) != 0U &&
        route->waypoints[route->waypoint_index-1U].stage_id == current->stage_id &&
        (current->flags & (MISSION_ROUTE_FLAG_PIVOT_BR_CW | MISSION_ROUTE_FLAG_APPROACH)) == 0U &&
        length > 0.001f)
    {
        const MissionRoute_Waypoint_t *next = &route->waypoints[route->waypoint_index+1U];
        float nx = next->x_mm-current->x_mm, ny = next->y_mm-current->y_mm;
        float segment = hypotf(nx,ny);
        if (next->action == MISSION_ROUTE_ACTION_NONE && current->stage_id == next->stage_id &&
            (next->flags & (MISSION_ROUTE_FLAG_TURN_IN_PLACE | MISSION_ROUTE_FLAG_PIVOT_BR_CW |
                            MISSION_ROUTE_FLAG_IGNORE_YAW)) == 0U && next->entry_length_mm == 0.0f &&
            ((current->flags^next->flags)&MISSION_ROUTE_FLAG_REVERSE) == 0U &&
            MissionRoute_AngleDistance(current->yaw_deg,next->yaw_deg) <= FIELD_NAV_ROUTE_JOIN_YAW_DEG &&
            fabsf(error_x * dy - error_y * dx) <= FIELD_NAV_ROUTE_CROSS_TRACK_MM &&
            error_x * dx + error_y * dy >= -(float)acceptance_mm &&
            segment > 0.001f && (nx*dx+ny*dy)/segment >=
                cosf(FIELD_NAV_CORNER_MERGE_ANGLE_DEG*3.14159265358979323846f/180.0f) &&
            (nx*dx+ny*dy)/segment < min_cos &&
            fabsf(-sinf(heading)*(current->x_mm-route->waypoints[route->waypoint_index-1U].x_mm)+
                   cosf(heading)*(current->y_mm-route->waypoints[route->waypoint_index-1U].y_mm)) <=
                FIELD_NAV_ROUTE_CROSS_TRACK_MM)
        {
            /* 下一点可能是明确停车点；末速仍按其剩余距离的停车预算封顶。 */
            float response = FIELD_NAV_ROUTE_BRAKE_RESPONSE_MS/1000.0f;
            float decel = FIELD_NAV_ROUTE_DECEL_MM_S2;
            profile->entry_speed_mm_s = fminf(FIELD_NAV_QR_PIVOT_EXIT_MM_S,
                sqrtf(2.0f*decel*segment+decel*decel*response*response)-decel*response);
            profile->corner_merge = true;
        }
    }
    /* 普通直线前瞻仍检查原走廊；圆角合流只获得有限末速，不延长直线。 */
    if (fabsf(error_x * dy - error_y * dx) > corridor_mm ||
        error_x * dx + error_y * dy < -(float)acceptance_mm) return true;
    previous = current;
    for (uint16_t index = (uint16_t)route->waypoint_index + 1U;
         index < route->waypoint_count; ++index)
    {
        const MissionRoute_Waypoint_t *next = &route->waypoints[index];
        float nx = next->x_mm - previous->x_mm;
        float ny = next->y_mm - previous->y_mm;
        float segment = hypotf(nx, ny);
        if ((next->flags & MISSION_ROUTE_FLAG_PIVOT_BR_CW)!=0U)
        {
            /* 前瞻只到圆角入口，不跨弯：旧代码到前置短点即终止，造成整段提前减速。 */
            float rad=3.14159265358979323846f/180.0f;
            float offset=(next->flags & MISSION_ROUTE_FLAG_REVERSE)!=0U ? 180.0f : 0.0f;
            float ix=cosf((next->yaw_deg-next->corner_sweep_deg+offset)*rad);
            float iy=sinf((next->yaw_deg-next->corner_sweep_deg+offset)*rad);
            float ox=cosf((next->yaw_deg+offset)*rad),oy=sinf((next->yaw_deg+offset)*rad);
            nx=next->x_mm-next->corner_radius_mm*(ix+ox)-previous->x_mm;
            ny=next->y_mm-next->corner_radius_mm*(iy+oy)-previous->y_mm;
            segment=hypotf(nx,ny);
            if (MissionRoute_AngleDistance(current->yaw_deg,next->yaw_deg-next->corner_sweep_deg)<=FIELD_NAV_ROUTE_JOIN_YAW_DEG &&
                ((current->flags^next->flags)&MISSION_ROUTE_FLAG_REVERSE)==0U && segment>0.001f &&
                (nx*dx+ny*dy)/segment>=min_cos)
            {
                profile->continuation_mm+=segment;
                /* 前置经过点按非零入弯末速制动，不能把圆角入口预算当成停车终点。 */
                profile->entry_speed_mm_s=fminf(FIELD_NAV_QR_PIVOT_ENTRY_MM_S,
                    next->corner_radius_mm*fmaxf(FIELD_NAV_QR_PIVOT_MAX_MRAD_S,
                        FIELD_NAV_CORNER_SMALL_MAX_MRAD_S)/1000.0f);
            }
            break;
        }
        if (next->entry_length_mm>0.0f) break; /* 小旋转的起点仍是明确速度边界。 */
        if ((next->flags & (MISSION_ROUTE_FLAG_TURN_IN_PLACE | MISSION_ROUTE_FLAG_PIVOT_BR_CW |
                            MISSION_ROUTE_FLAG_IGNORE_YAW)) != 0U ||
            MissionRoute_AngleDistance(current->yaw_deg, next->yaw_deg) >
                FIELD_NAV_ROUTE_JOIN_YAW_DEG || segment <= 0.001f ||
            (nx * dx + ny * dy) / segment < min_cos) break;
        profile->continuation_mm += segment;
        /* 可以提前考虑下一停靠点的制动距离，但绝不越过该点继续前瞻。 */
        if (!MissionRoute_IsContinuousWaypoint(next) ||
            next->action != MISSION_ROUTE_ACTION_NONE) break;
        previous = next;
    }
    return true;
}

float MissionRoute_GetStraightContinuation(const MissionRoute_t *route,
                                           float from_x_mm, float from_y_mm)
{
    MissionRoute_NavigationProfile_t profile;
    return MissionRoute_GetNavigationProfile(route, from_x_mm, from_y_mm, &profile) ?
        profile.continuation_mm : 0.0f;
}

static bool MissionRoute_RoughHandoffMayOverlap(
    const MissionRoute_t *route,
    const MissionRoute_Waypoint_t *waypoint)
{
    const MissionRoute_Waypoint_t *next;

    if ((route == NULL) || (waypoint == NULL) ||
        (waypoint->action != MISSION_ROUTE_ACTION_PLACE_ROUGH))
    {
        return true;
    }
    if (route->waypoint_index + 1U >= route->waypoint_count)
    {
        return false;
    }
    next = &route->waypoints[route->waypoint_index + 1U];
    if ((next->flags & MISSION_ROUTE_FLAG_TURN_IN_PLACE) == 0U)
    {
        /* 末件夹爪已张开且下一点是连续直线时，底盘可立即离场；
         * 升降、伸缩和达妙收尾继续由区域动作状态机后台推进。 */
        return (next->action == MISSION_ROUTE_ACTION_NONE) &&
               MissionRoute_IsContinuousWaypoint(next);
    }
    /* 180°掉头不允许与末件机械收尾并行；90°等小角度转向可以提前交接。 */
    return MissionRoute_AngleDistance(waypoint->yaw_deg, next->yaw_deg) <
           MISSION_ROUGH_HANDOFF_MAX_OVERLAP_TURN_DEG;
}

static const MissionRoute_Waypoint_t *MissionRoute_ApproachActionWaypoint(
    const MissionRoute_t *route)
{
    uint8_t index;
    uint8_t approach_stage;

    if ((route == NULL) ||
        (route->waypoint_index + 1U >= route->waypoint_count))
    {
        return NULL;
    }
    index = (uint8_t)(route->waypoint_index + 1U);
    approach_stage = route->waypoints[route->waypoint_index].stage_id;

    /* 逼近点后可能连续包含多个原地旋转和通过点。动作准备应从逼近段
     * 开始并行执行，但底盘控制权仍由到达动作点后的路线切换显式授予。 */
    while (index < route->waypoint_count)
    {
        const MissionRoute_Waypoint_t *candidate = &route->waypoints[index];

        if ((approach_stage != 0U) &&
            (candidate->stage_id != 0U) &&
            (candidate->stage_id != approach_stage))
        {
            return NULL;
        }
        if (MissionRoute_IsVisualActionWaypoint(candidate))
        {
            return candidate;
        }
        if (candidate->action != MISSION_ROUTE_ACTION_NONE)
        {
            return NULL;
        }
        index++;
    }
    return NULL;
}

/* 褰撳墠鍘熷湴杞集鍚庡瓨鍦ㄤ笅涓€鑸偣鏃讹紝灏嗘湁闄愬墿浣欒埅鍚戣宸氦缁欎笅涓€娈靛鑸? * 鐨勮繛缁埅鍚戞帶鍒讹紱鏈€鍚庝竴涓浆寮埅鐐逛粛淇濇寔涓ユ牸鍘熷湴鏀跺熬銆?*/
static uint8_t MissionRoute_NavigationFlags(const MissionRoute_t *route,
                                             const MissionRoute_Waypoint_t *waypoint)
{
    if ((route == NULL) || (waypoint == NULL)) return 0U;
    (void)route;
    /* 姝ｅ紡璺嚎鏃嬭浆瀹屾垚鍚庡啀杩涘叆涓嬩竴娈电洿绾匡紝涓嶈嚜鍔ㄥ惎鐢ㄦ畫宸瀺鍚堛€?*/
    return waypoint->entry_length_mm>0.0f ? waypoint->flags :
        waypoint->flags & (uint8_t)~MISSION_ROUTE_FLAG_TURN_HANDOFF;
}

static void MissionRoute_SetError(MissionRoute_t *route,
                                  MissionRoute_Error_t error);

static void MissionRoute_RecordError(MissionRoute_t *route,
                                     MissionRoute_Error_t error)
{
    if ((route != NULL) && (route->last_error == MISSION_ROUTE_ERROR_NONE))
    {
        route->last_error = error;
        if (route->on_error != NULL)
        {
            route->on_error(error, route->waypoint_index);
        }
    }
}

static void MissionRoute_SetError(MissionRoute_t *route,
                                  MissionRoute_Error_t error)
{
    if (route == NULL)
    {
        return;
    }

    MissionRoute_RecordError(route, error);
    if (route->navigation_started &&
        (route->callbacks.cancel_navigation != NULL))
    {
        route->callbacks.cancel_navigation();
    }
    if (route->action_started &&
        (route->action_callbacks.cancel_action != NULL))
    {
        route->action_callbacks.cancel_action();
    }
    else if (route->action_callbacks.cancel_action != NULL)
    {
        /* Retry the action-layer emergency stop even after its first
         * cancellation reported a transport failure. */
        route->action_callbacks.cancel_action();
    }
    route->navigation_started = 0U;
    route->start_retry_count = 0U;
    route->action_started = 0U;
    route->action_only_started = 0U;
    route->action_handoff_pending = 0U;
    route->action_retry_count = 0U;
    route->state = MISSION_ROUTE_STATE_ERROR;
}

void MissionRoute_Init(MissionRoute_t *route)
{
    if (route == NULL)
    {
        return;
    }

    memset(route, 0, sizeof(*route));
    route->state = MISSION_ROUTE_STATE_IDLE;
}

void MissionRoute_SetErrorCallback(MissionRoute_t *route,
                                   MissionRoute_ErrorCallbackFn callback)
{
    if (route != NULL)
    {
        route->on_error = callback;
    }
}

bool MissionRoute_SetCallbacks(MissionRoute_t *route,
                               const MissionRoute_Callbacks_t *callbacks)
{
    if ((route == NULL) || (callbacks == NULL) ||
        (callbacks->start_navigation == NULL) ||
        (callbacks->get_navigation_status == NULL) ||
        (callbacks->cancel_navigation == NULL))
    {
        return false;
    }

    route->callbacks = *callbacks;
    return true;
}

bool MissionRoute_SetActionCallbacks(
    MissionRoute_t *route,
    const MissionRoute_ActionCallbacks_t *callbacks)
{
    if ((route == NULL) || (callbacks == NULL) ||
        (callbacks->start_action == NULL) ||
        (callbacks->get_action_status == NULL) ||
        (callbacks->cancel_action == NULL))
    {
        return false;
    }

    route->action_callbacks = *callbacks;
    return true;
}

/* 从v4出口几何恢复入口；不读取导航私有上下文，不消费事件。 */
static void MissionRoute_CornerEntry(const MissionRoute_Waypoint_t *p,
                                     float *x,float *y,float *ix,float *iy,float *ox,float *oy)
{
    float rad=3.14159265358979323846f/180.0f;
    float offset=(p->flags & MISSION_ROUTE_FLAG_REVERSE)!=0U ? 180.0f : 0.0f;
    *ix=cosf((p->yaw_deg-p->corner_sweep_deg+offset)*rad);
    *iy=sinf((p->yaw_deg-p->corner_sweep_deg+offset)*rad);
    *ox=cosf((p->yaw_deg+offset)*rad);
    *oy=sinf((p->yaw_deg+offset)*rad);
    *x=p->x_mm-p->corner_radius_mm*(*ix+*ox);
    *y=p->y_mm-p->corner_radius_mm*(*iy+*oy);
}

/* 通用圆角可重复出现，但不得承载动作/预备或跨阶段；入出口必须留足直行余量。 */
static bool MissionRoute_ValidPivot(const MissionRoute_Waypoint_t *points,uint8_t count)
{
    for (unsigned i=0U;i<count;++i)
    {
        const MissionRoute_Waypoint_t *p=&points[i];
        if (p->entry_length_mm!=0.0f)
        {
            if (i==0U || i+1U>=count || !isfinite(p->entry_length_mm) ||
                p->entry_length_mm<FIELD_NAV_ENTRY_ROTATE_MIN_LENGTH_MM ||
                p->entry_length_mm>FIELD_NAV_ENTRY_ROTATE_MAX_LENGTH_MM ||
                (p->flags & (uint8_t)~MISSION_ROUTE_FLAG_REVERSE)!=(MISSION_ROUTE_FLAG_PASS_THROUGH|MISSION_ROUTE_FLAG_ENTRY_ROTATE) ||
                p->action!=MISSION_ROUTE_ACTION_NONE || p->action_arg!=0U || p->corner_radius_mm!=0.0f ||
                !isfinite(p->corner_sweep_deg) || fabsf(fabsf(p->corner_sweep_deg)-90.0f)>0.01f) return false;
            const MissionRoute_Waypoint_t *before=&points[i-1U],*after=&points[i+1U];
            const MissionRoute_Waypoint_t *action=NULL;
            for(unsigned j=i+2U;j<count && points[j].stage_id==p->stage_id;++j)
            {
                if(points[j].action!=MISSION_ROUTE_ACTION_NONE) {action=&points[j];break;}
                if((points[j].flags & (MISSION_ROUTE_FLAG_TURN_IN_PLACE|MISSION_ROUTE_FLAG_PIVOT_BR_CW|MISSION_ROUTE_FLAG_ENTRY_ROTATE|MISSION_ROUTE_FLAG_STOP_ACTION))!=0U) break;
            }
            if(action==NULL || (action->action!=MISSION_ROUTE_ACTION_PICK_RAW &&
                action->action!=MISSION_ROUTE_ACTION_PLACE_ROUGH && action->action!=MISSION_ROUTE_ACTION_PLACE_STORAGE) ||
                (action->flags & MISSION_ROUTE_FLAG_STOP_ACTION)==0U ||
                MissionRoute_AngleDistance(action->yaw_deg,p->yaw_deg)>0.02f ||
                p->stage_id==0U || !isfinite(p->x_mm) || !isfinite(p->y_mm) || !isfinite(p->yaw_deg) ||
                ((p->flags^before->flags)&MISSION_ROUTE_FLAG_REVERSE)!=0U ||
                ((p->flags^after->flags)&MISSION_ROUTE_FLAG_REVERSE)!=0U) return false;
            if (before->stage_id!=p->stage_id || after->stage_id!=p->stage_id ||
                before->action!=MISSION_ROUTE_ACTION_NONE || after->action!=MISSION_ROUTE_ACTION_NONE ||
                (before->flags & (MISSION_ROUTE_FLAG_STOP_ACTION|MISSION_ROUTE_FLAG_TURN_IN_PLACE|MISSION_ROUTE_FLAG_APPROACH|MISSION_ROUTE_FLAG_PIVOT_BR_CW))!=0U ||
                (before->flags & MISSION_ROUTE_FLAG_PASS_THROUGH)==0U ||
                (after->flags & MISSION_ROUTE_FLAG_APPROACH)==0U ||
                ((after->flags & (MISSION_ROUTE_FLAG_PASS_THROUGH|MISSION_ROUTE_FLAG_STOP_ACTION))!=MISSION_ROUTE_FLAG_PASS_THROUGH &&
                 (after->flags & (MISSION_ROUTE_FLAG_PASS_THROUGH|MISSION_ROUTE_FLAG_STOP_ACTION))!=MISSION_ROUTE_FLAG_STOP_ACTION) ||
                (after->flags & (MISSION_ROUTE_FLAG_TURN_IN_PLACE|MISSION_ROUTE_FLAG_PIVOT_BR_CW))!=0U ||
                fabsf(hypotf(p->x_mm-before->x_mm,p->y_mm-before->y_mm)-p->entry_length_mm)>1.5f ||
                MissionRoute_AngleDistance(before->yaw_deg,p->yaw_deg-p->corner_sweep_deg)>0.02f ||
                MissionRoute_AngleDistance(after->yaw_deg,p->yaw_deg)>0.02f) return false;
            continue;
        }
        if ((p->flags & MISSION_ROUTE_FLAG_PIVOT_BR_CW)==0U)
        {
            if (p->corner_radius_mm!=0.0f || p->corner_sweep_deg!=0.0f) return false;
            continue;
        }
        if (!FIELD_NAV_QR_PIVOT_ENABLE || i==0U || i+1U>=count ||
            (p->flags & ~MISSION_ROUTE_FLAG_REVERSE)!=(MISSION_ROUTE_FLAG_PASS_THROUGH|MISSION_ROUTE_FLAG_PIVOT_BR_CW) ||
            p->action!=MISSION_ROUTE_ACTION_NONE || p->action_arg!=0U || p->stage_id==0U ||
            !isfinite(p->x_mm) || !isfinite(p->y_mm) || !isfinite(p->yaw_deg) ||
            !isfinite(p->corner_radius_mm) || !isfinite(p->corner_sweep_deg) ||
            p->corner_radius_mm<FIELD_NAV_CORNER_MIN_RADIUS_MM || p->corner_radius_mm>FIELD_NAV_CORNER_MAX_RADIUS_MM ||
            fabsf(fabsf(p->corner_sweep_deg)-90.0f)>0.01f) return false;
        const MissionRoute_Waypoint_t *before=&points[i-1U],*after=&points[i+1U];
        /* 圆角可以是完成业务停车后的首个行驶目标；前一动作仍由原路线门禁
         * 完整执行，绝不删除或将其当成连续通过点。其REVERSE描述到达段。 */
        bool action_boundary=before->action!=MISSION_ROUTE_ACTION_NONE &&
            (before->flags & MISSION_ROUTE_FLAG_STOP_ACTION)!=0U &&
            (before->flags & MISSION_ROUTE_FLAG_TURN_IN_PLACE)==0U;
        float x,y,ix,iy,ox,oy;
        MissionRoute_CornerEntry(p,&x,&y,&ix,&iy,&ox,&oy);
        float reserve=(before->flags & MISSION_ROUTE_FLAG_PIVOT_BR_CW)!=0U ? FIELD_NAV_QR_PIVOT_EXIT_LIMIT_MM : 0.0f;
        float ax=after->x_mm,ay=after->y_mm,after_yaw=after->yaw_deg;
        if ((after->flags & MISSION_ROUTE_FLAG_PIVOT_BR_CW)!=0U)
        {
            float nx,ny,no_x,no_y;
            MissionRoute_CornerEntry(after,&ax,&ay,&nx,&ny,&no_x,&no_y);
            after_yaw-=after->corner_sweep_deg;
        }
        if ((!action_boundary && before->stage_id!=p->stage_id) || after->stage_id!=p->stage_id ||
            (!action_boundary && ((before->flags ^ p->flags) & MISSION_ROUTE_FLAG_REVERSE)!=0U) ||
            ((after->flags ^ p->flags) & MISSION_ROUTE_FLAG_REVERSE)!=0U ||
            (!action_boundary && before->action!=MISSION_ROUTE_ACTION_NONE) || after->action!=MISSION_ROUTE_ACTION_NONE ||
            (before->flags & MISSION_ROUTE_FLAG_APPROACH)!=0U ||
            ((after->flags & (MISSION_ROUTE_FLAG_PASS_THROUGH|MISSION_ROUTE_FLAG_STOP_ACTION))!=MISSION_ROUTE_FLAG_PASS_THROUGH &&
             (after->flags & (MISSION_ROUTE_FLAG_PASS_THROUGH|MISSION_ROUTE_FLAG_STOP_ACTION))!=MISSION_ROUTE_FLAG_STOP_ACTION) ||
            (after->flags & (MISSION_ROUTE_FLAG_TURN_IN_PLACE|MISSION_ROUTE_FLAG_IGNORE_YAW))!=0U ||
            MissionRoute_AngleDistance(before->yaw_deg,p->yaw_deg-p->corner_sweep_deg)>0.02f ||
            MissionRoute_AngleDistance(after_yaw,p->yaw_deg)>0.02f ||
            (x-before->x_mm)*ix+(y-before->y_mm)*iy<FIELD_NAV_CORNER_MIN_APPROACH_MM+reserve-1.0f ||
            fabsf((x-before->x_mm)*iy-(y-before->y_mm)*ix)>FIELD_NAV_QR_PIVOT_HARD_ERROR_MM ||
            (ax-p->x_mm)*ox+(ay-p->y_mm)*oy<FIELD_NAV_QR_PIVOT_EXIT_LIMIT_MM+FIELD_NAV_CORNER_HANDOFF_RESERVE_MM-1.0f ||
            fabsf((ax-p->x_mm)*oy-(ay-p->y_mm)*ox)>FIELD_NAV_QR_PIVOT_HARD_ERROR_MM) return false;
    }
    return true;
}

bool MissionRoute_Load(MissionRoute_t *route,
                       const MissionRoute_Waypoint_t *waypoints,
                       uint8_t waypoint_count)
{
    if ((route == NULL) || (waypoints == NULL) ||
        (waypoint_count == 0U) ||
        (waypoint_count > MISSION_ROUTE_MAX_WAYPOINTS) ||
        (route->state == MISSION_ROUTE_STATE_ACTIVE))
    {
        return false;
    }

    if (!MissionRoute_ValidPivot(waypoints, waypoint_count)) return false;
    memcpy(route->waypoints,
           waypoints,
           sizeof(MissionRoute_Waypoint_t) * waypoint_count);
    route->waypoint_count = waypoint_count;
    route->waypoint_index = 0U;
    route->navigation_started = 0U;
    route->start_retry_count = 0U;
    route->action_started = 0U;
    route->action_only_started = 0U;
    route->action_handoff_pending = 0U;
    route->action_retry_count = 0U;
    route->loaded = 1U;
    route->last_error = MISSION_ROUTE_ERROR_NONE;
    route->state = MISSION_ROUTE_STATE_IDLE;
    return true;
}

bool MissionRoute_Start(MissionRoute_t *route)
{
    if ((route == NULL) || !route->loaded || !MissionRoute_HasCallbacks(route) ||
        (route->state != MISSION_ROUTE_STATE_IDLE))
    {
        return false;
    }

    if (MissionRoute_HasActionCallbacks(route) &&
        (route->action_callbacks.get_action_status() ==
         MISSION_ROUTE_ACTION_FAULT))
    {
        return false;
    }

    route->waypoint_index = 0U;
    route->navigation_started = 0U;
    route->action_started = 0U;
    route->action_only_started = 0U;
    route->action_handoff_pending = 0U;
    route->action_retry_count = 0U;
    route->last_error = MISSION_ROUTE_ERROR_NONE;
    route->state = MISSION_ROUTE_STATE_ACTIVE;
    return true;
}

void MissionRoute_Process(MissionRoute_t *route)
{
    MissionRoute_Waypoint_t *waypoint;
    MissionRoute_NavigationStatus_t status;

    if ((route == NULL) || (route->state != MISSION_ROUTE_STATE_ACTIVE) ||
        !MissionRoute_HasCallbacks(route) ||
        (route->waypoint_index >= route->waypoint_count))
    {
        return;
    }

    waypoint = &route->waypoints[route->waypoint_index];
    /* HANDOFF_READY 只释放底盘控制权，区域动作仍由后台推进。持续航点
     * 可以继续导航，但下一动作必须等前一动作 DONE；后台若故障则立即
     * 进入路线故障，避免直线离场掩盖机械异常。 */
    if (route->action_handoff_pending &&
        MissionRoute_HasActionCallbacks(route))
    {
        MissionRoute_ActionStatus_t handoff_status =
            route->action_callbacks.get_action_status();
        if (handoff_status == MISSION_ROUTE_ACTION_FAULT)
        {
            MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_FAILED);
            return;
        }
        if ((handoff_status == MISSION_ROUTE_ACTION_DONE) ||
            (handoff_status == MISSION_ROUTE_ACTION_IDLE))
        {
            route->action_handoff_pending = 0U;
        }
        else if ((waypoint->action != MISSION_ROUTE_ACTION_NONE) &&
                 ((handoff_status == MISSION_ROUTE_ACTION_ACTIVE) ||
                  (handoff_status == MISSION_ROUTE_ACTION_HANDOFF_READY)))
        {
            return;
        }
    }

    if (route->action_started && !route->action_only_started &&
        MissionRoute_HasActionCallbacks(route) &&
        (route->action_callbacks.get_action_status() ==
         MISSION_ROUTE_ACTION_FAULT))
    {
        MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_FAILED);
        return;
    }

    /* 原料视觉逼近接管底盘；动作状态继续由路线统一推进。 */
    if (route->action_only_started)
    {
        MissionRoute_ActionStatus_t action_status;

        if (!MissionRoute_HasActionCallbacks(route))
        {
            MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_UNAVAILABLE);
            return;
        }
        action_status = route->action_callbacks.get_action_status();
        if (action_status == MISSION_ROUTE_ACTION_ACTIVE)
        {
            return;
        }
        if (action_status == MISSION_ROUTE_ACTION_FAULT)
        {
            MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_FAILED);
            return;
        }
        if ((action_status == MISSION_ROUTE_ACTION_HANDOFF_READY) &&
            !MissionRoute_RoughHandoffMayOverlap(route, waypoint))
        {
            return;
        }
        if ((action_status == MISSION_ROUTE_ACTION_HANDOFF_READY) ||
            (action_status == MISSION_ROUTE_ACTION_DONE) ||
            (action_status == MISSION_ROUTE_ACTION_IDLE))
        {
            route->action_started = 0U;
            route->action_only_started = 0U;
            route->action_handoff_pending =
                (action_status == MISSION_ROUTE_ACTION_HANDOFF_READY) ? 1U : 0U;
            route->action_retry_count = 0U;
            route->waypoint_index++;
            route->navigation_started = 0U;
            route->start_retry_count = 0U;
            if (route->waypoint_index >= route->waypoint_count)
            {
                route->state = MISSION_ROUTE_STATE_DONE;
            }
            return;
        }
        MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_INVALID_STATE);
        return;
    }

    if (!route->action_started && !route->action_handoff_pending &&
        MissionRoute_HasActionCallbacks(route) &&
        route->action_callbacks.grant_chassis_control != NULL)
    {
        const MissionRoute_Waypoint_t *qr = MissionRoute_QrPreparationWaypoint(route);
        if (qr != NULL)
        {
            if (!route->action_callbacks.start_action(qr))
            {
                if (++route->action_retry_count >= 500U)
                    MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_START_FAILED);
                return;
            }
            route->action_retry_count = 0U;
            route->action_started = 1U;
        }
    }

    if (!route->navigation_started)
    {
        if (!route->action_started &&
            waypoint->action==MISSION_ROUTE_ACTION_NONE &&
            (waypoint->flags & MISSION_ROUTE_FLAG_TURN_IN_PLACE)==0U &&
            ((waypoint->flags & MISSION_ROUTE_FLAG_APPROACH) != 0U) &&
            (MissionRoute_NextWaypointIsVisualAction(route) ||
             (MissionRoute_ApproachActionWaypoint(route) != NULL)))
        {
            const MissionRoute_Waypoint_t *action_waypoint =
                MissionRoute_NextWaypointIsVisualAction(route)
                ? &route->waypoints[route->waypoint_index + 1U]
                : MissionRoute_ApproachActionWaypoint(route);
            if (!MissionRoute_HasActionCallbacks(route) ||
                !route->action_callbacks.start_action(action_waypoint))
            {
                route->action_retry_count++;
                if (route->action_retry_count >= 500U)
                {
                    MissionRoute_SetError(route,
                                          MISSION_ROUTE_ERROR_ACTION_START_FAILED);
                }
                return;
            }
            route->action_retry_count = 0U;
            route->action_started = 1U;
        }

        if (MissionRoute_IsVisualActionWaypoint(waypoint))
        {
            MissionRoute_ActionStatus_t action_status;

            if (!MissionRoute_HasActionCallbacks(route))
            {
                MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_UNAVAILABLE);
                return;
            }
            action_status = route->action_callbacks.get_action_status();
            if ((action_status == MISSION_ROUTE_ACTION_ACTIVE) ||
                (action_status == MISSION_ROUTE_ACTION_HANDOFF_READY))
            {
                if (MissionRoute_VisualActionNeedsNavigation(route, waypoint))
                {
                    if (!route->callbacks.start_navigation(
                            waypoint->x_mm, waypoint->y_mm, waypoint->yaw_deg,
                            waypoint->timeout_ms, waypoint->acceptance_mm,
                            MissionRoute_NavigationFlags(route, waypoint)))
                    {
                        route->start_retry_count++;
                        if (route->start_retry_count >= 500U)
                        {
                            MissionRoute_SetError(
                                route, MISSION_ROUTE_ERROR_NAV_START_FAILED);
                        }
                        return;
                    }
                    route->start_retry_count = 0U;
                    route->navigation_started = 1U;
                    return;
                }
                route->action_only_started = 1U;
                if (route->action_callbacks.grant_chassis_control != NULL)
                {
                    route->action_callbacks.grant_chassis_control();
                }
                return;
            }
            if (action_status == MISSION_ROUTE_ACTION_FAULT)
            {
                MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_FAILED);
                return;
            }
            if (!route->action_callbacks.start_action(waypoint))
            {
                route->action_retry_count++;
                if (route->action_retry_count < 500U)
                {
                    return;
                }
                MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_START_FAILED);
                return;
            }
            route->action_retry_count = 0U;
            route->action_started = 1U;
            /* 前点若为独立停车，进入本分支时尚未导航末端平移。
             * 预备启动不表示已到动作点；必须完成固定导航再授予底盘，
             * 否则区域等待授权、路线等待区域完成，双方将一直等待。 */
            if (MissionRoute_VisualActionNeedsNavigation(route, waypoint))
            {
                if (!route->callbacks.start_navigation(
                        waypoint->x_mm, waypoint->y_mm, waypoint->yaw_deg,
                        waypoint->timeout_ms, waypoint->acceptance_mm,
                        MissionRoute_NavigationFlags(route, waypoint)))
                {
                    route->start_retry_count++;
                    return;
                }
                route->start_retry_count = 0U;
                route->navigation_started = 1U;
                return;
            }
            route->action_only_started = 1U;
            if (route->action_callbacks.grant_chassis_control != NULL)
            {
                route->action_callbacks.grant_chassis_control();
            }
            return;
        }

        /* 普通航点由固定导航启动；原料视觉逼近航点在上方单独启动动作。 */
        if (!route->callbacks.start_navigation(waypoint->x_mm,
                                               waypoint->y_mm,
                                               waypoint->yaw_deg,
                                               waypoint->timeout_ms,
                                               waypoint->acceptance_mm,
                                               MissionRoute_NavigationFlags(route,
                                                                            waypoint)))
        {
            /* Motor feedback can be briefly stale exactly when switching
             * waypoints. Retry for several control cycles before aborting the
             * whole route. */
            route->start_retry_count++;
            if (route->start_retry_count < 500U)
            {
                return;
            }
            MissionRoute_RecordError(route, MISSION_ROUTE_ERROR_NAV_START_FAILED);
            if (route->callbacks.cancel_navigation != NULL)
            {
                route->callbacks.cancel_navigation();
            }
            MissionRoute_SetError(route, MISSION_ROUTE_ERROR_NAV_START_FAILED);
            return;
        }
        route->start_retry_count = 0U;
        route->navigation_started = 1U;
        return;
    }

    status = route->callbacks.get_navigation_status();
    if (status == MISSION_ROUTE_NAV_DONE)
    {
        if (waypoint->action != MISSION_ROUTE_ACTION_NONE)
        {
            MissionRoute_ActionStatus_t action_status;

            if (!MissionRoute_HasActionCallbacks(route))
            {
                MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_UNAVAILABLE);
                return;
            }

            /* QR 预备只移动机构；停车完成后才允许相机请求/接收任务。
             * 幂等授权不会重新启动姿态或重置已经完成的稳定等待。 */
            if (waypoint->action == MISSION_ROUTE_ACTION_SCAN_QR && route->action_started &&
                route->action_callbacks.grant_chassis_control != NULL)
                route->action_callbacks.grant_chassis_control();
            action_status = route->action_callbacks.get_action_status();
            /* A previous area's handoff remains the owner of the shared
             * action context until its background cleanup reports DONE. */
            if (!route->action_started &&
                (action_status == MISSION_ROUTE_ACTION_HANDOFF_READY ||
                 action_status == MISSION_ROUTE_ACTION_ACTIVE))
            {
                return;
            }
            /* The area has reached a safe handoff point.  Release the current
             * waypoint immediately so navigation can continue while its
             * mechanical/camera cleanup is still processed in the background. */
            if (route->action_started &&
                action_status == MISSION_ROUTE_ACTION_HANDOFF_READY)
            {
                if (!MissionRoute_RoughHandoffMayOverlap(route, waypoint))
                {
                    return;
                }
                route->action_started = 0U;
                route->action_handoff_pending = 1U;
                route->action_retry_count = 0U;
                route->waypoint_index++;
                route->navigation_started = 0U;
                route->start_retry_count = 0U;
                if (route->waypoint_index >= route->waypoint_count)
                {
                    route->state = MISSION_ROUTE_STATE_DONE;
                }
                return;
            }
            if (action_status == MISSION_ROUTE_ACTION_ACTIVE)
            {
                if (route->action_started &&
                    MissionRoute_IsVisualActionWaypoint(waypoint))
                {
                    route->action_only_started = 1U;
                    route->navigation_started = 0U;
                    route->start_retry_count = 0U;
                    if (route->action_callbacks.grant_chassis_control != NULL)
                    {
                        route->action_callbacks.grant_chassis_control();
                    }
                }
                return;
            }
            if (action_status == MISSION_ROUTE_ACTION_FAULT)
            {
                MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_FAILED);
                return;
            }
            if ((action_status != MISSION_ROUTE_ACTION_DONE) &&
                (action_status != MISSION_ROUTE_ACTION_IDLE))
            {
                MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_INVALID_STATE);
                return;
            }

            if (!route->action_started)
            {
                if (!route->action_callbacks.start_action(waypoint))
                {
                    route->action_retry_count++;
                    if (route->action_retry_count < 500U)
                    {
                        return;
                    }
                    MissionRoute_SetError(route, MISSION_ROUTE_ERROR_ACTION_START_FAILED);
                    return;
                }
                route->action_retry_count = 0U;
                route->action_started = 1U;
                if (waypoint->action == MISSION_ROUTE_ACTION_SCAN_QR &&
                    route->action_callbacks.grant_chassis_control != NULL)
                    route->action_callbacks.grant_chassis_control();
                return;
            }

            route->action_started = 0U;
            route->action_retry_count = 0U;
            route->waypoint_index++;
            route->navigation_started = 0U;
            route->start_retry_count = 0U;
            if (route->waypoint_index >= route->waypoint_count)
            {
                route->state = MISSION_ROUTE_STATE_DONE;
            }
            return;
        }

        route->waypoint_index++;
        if (route->waypoint_index >= route->waypoint_count)
        {
            route->navigation_started = 0U;
            route->start_retry_count = 0U;
            route->state = MISSION_ROUTE_STATE_DONE;
            return;
        }

        /* A pass-through point is only a geometric sample on a straight
         * segment. A completed turn starts the next target in this same
         * control cycle, after the turn module has issued its stop. The next
         * straight target therefore owns all translation and heading control;
         * STOP_ACTION still settles at its own endpoint before its action. */
        if (MissionRoute_IsContinuousWaypoint(waypoint) ||
            (((waypoint->flags & MISSION_ROUTE_FLAG_TURN_IN_PLACE) != 0U) &&
             (route->waypoint_index < route->waypoint_count) &&
             ((route->waypoints[route->waypoint_index].flags &
               MISSION_ROUTE_FLAG_TURN_IN_PLACE) == 0U)))
        {
            waypoint = &route->waypoints[route->waypoint_index];
            if (route->waypoint_index>0U && route->waypoints[route->waypoint_index-1U].entry_length_mm>0.0f &&
                (waypoint->flags & MISSION_ROUTE_FLAG_APPROACH)!=0U)
            {
                /* 移动旋转已确认工作航向；下一周期由统一APPROACH入口启动机械预备，
                 * 保留当前已发送的速度，不在旋转中预备，也不提前授予区域底盘控制权。 */
                route->navigation_started=0U;
                return;
            }
            /* Only an explicitly marked APPROACH waypoint may start a visual
             * action before the action coordinate.  Ordinary pass-through
             * samples remain pure navigation points. */
            if (MissionRoute_IsVisualActionWaypoint(waypoint) &&
                ((route->waypoint_index > 0U) &&
                 ((route->waypoints[route->waypoint_index - 1U].flags &
                   MISSION_ROUTE_FLAG_APPROACH) != 0U)))
            {
                MissionRoute_ActionStatus_t action_status;

                if (!MissionRoute_HasActionCallbacks(route))
                {
                    MissionRoute_SetError(route,
                                          MISSION_ROUTE_ERROR_ACTION_UNAVAILABLE);
                    return;
                }
                action_status = route->action_callbacks.get_action_status();
                if ((action_status == MISSION_ROUTE_ACTION_ACTIVE) ||
                    (action_status == MISSION_ROUTE_ACTION_HANDOFF_READY))
                {
                    if (MissionRoute_VisualActionNeedsNavigation(route, waypoint))
                    {
                        if (!route->callbacks.start_navigation(
                                waypoint->x_mm, waypoint->y_mm,
                                waypoint->yaw_deg, waypoint->timeout_ms,
                                waypoint->acceptance_mm,
                                MissionRoute_NavigationFlags(route, waypoint)))
                        {
                            route->start_retry_count++;
                            if (route->start_retry_count >= 500U)
                            {
                                MissionRoute_SetError(
                                    route,
                                    MISSION_ROUTE_ERROR_NAV_START_FAILED);
                            }
                            return;
                        }
                        route->start_retry_count = 0U;
                        route->navigation_started = 1U;
                        return;
                    }
                    route->action_only_started = 1U;
                    if (route->action_callbacks.grant_chassis_control != NULL)
                    {
                        route->action_callbacks.grant_chassis_control();
                    }
                    route->navigation_started = 0U;
                    return;
                }
                if (action_status == MISSION_ROUTE_ACTION_FAULT)
                {
                    MissionRoute_SetError(route,
                                          MISSION_ROUTE_ERROR_ACTION_FAILED);
                    return;
                }
                if (!route->action_callbacks.start_action(waypoint))
                {
                    route->action_retry_count++;
                    if (route->action_retry_count >= 500U)
                    {
                        MissionRoute_SetError(
                            route, MISSION_ROUTE_ERROR_ACTION_START_FAILED);
                    }
                    route->navigation_started = 0U;
                    return;
                }
                route->action_retry_count = 0U;
                route->action_started = 1U;

                /* A short terminal leg may have no APPROACH waypoint.  Keep
                 * the mechanical preparation running, but still traverse the
                 * fixed translation before granting the chassis to vision. */
                if (MissionRoute_VisualActionNeedsNavigation(route, waypoint))
                {
                    if (!route->callbacks.start_navigation(
                            waypoint->x_mm, waypoint->y_mm,
                            waypoint->yaw_deg, waypoint->timeout_ms,
                            waypoint->acceptance_mm,
                            MissionRoute_NavigationFlags(route, waypoint)))
                    {
                        route->start_retry_count++;
                        return;
                    }
                    route->start_retry_count = 0U;
                    route->navigation_started = 1U;
                    return;
                }

                route->action_only_started = 1U;
                route->navigation_started = 0U;
                if (route->action_callbacks.grant_chassis_control != NULL)
                {
                    route->action_callbacks.grant_chassis_control();
                }
                return;
            }
            if (route->callbacks.start_navigation(waypoint->x_mm,
                                                  waypoint->y_mm,
                                                  waypoint->yaw_deg,
                                                  waypoint->timeout_ms,
                                                  waypoint->acceptance_mm,
                                                  MissionRoute_NavigationFlags(route,
                                                                               waypoint)))
            {
                route->start_retry_count = 0U;
                route->navigation_started = 1U;
                return;
            }

            /* Keep the new index selected; the normal retry path will try the
             * same target again on the next control cycle. */
            route->start_retry_count = 1U;
            route->navigation_started = 0U;
            return;
        }

        route->navigation_started = 0U;
        route->start_retry_count = 0U;
    }
    else if (status == MISSION_ROUTE_NAV_FAULT)
    {
        MissionRoute_SetError(route, MISSION_ROUTE_ERROR_NAV_FAILED);
    }
}

void MissionRoute_Cancel(MissionRoute_t *route)
{
    if (route == NULL)
    {
        return;
    }

    if (route->navigation_started &&
        (route->callbacks.cancel_navigation != NULL))
    {
        route->callbacks.cancel_navigation();
    }
    route->navigation_started = 0U;
    route->start_retry_count = 0U;
    if (route->action_callbacks.cancel_action != NULL)
    {
        route->action_callbacks.cancel_action();
    }
    route->action_started = 0U;
    route->action_only_started = 0U;
    route->action_handoff_pending = 0U;
    route->action_retry_count = 0U;
    route->state = MISSION_ROUTE_STATE_IDLE;
    route->waypoint_index = 0U;
}

MissionRoute_State_t MissionRoute_GetState(const MissionRoute_t *route)
{
    if (route == NULL)
    {
        return MISSION_ROUTE_STATE_ERROR;
    }

    return route->state;
}

bool MissionRoute_GetCurrent(const MissionRoute_t *route,
                             MissionRoute_Waypoint_t *waypoint)
{
    if ((route == NULL) || (waypoint == NULL) ||
        (route->state != MISSION_ROUTE_STATE_ACTIVE) ||
        (route->waypoint_index >= route->waypoint_count))
    {
        return false;
    }

    *waypoint = route->waypoints[route->waypoint_index];
    return true;
}

uint8_t MissionRoute_GetCurrentIndex(const MissionRoute_t *route)
{
    if (route == NULL)
    {
        return 0U;
    }

    return route->waypoint_index;
}
