/*============================== 扫码区域：姿态、模式确认、任务接收与退出 ==============================*/
#include "mission_area_internal.h"
#include "Command_control.h"
#include "Arm_control.h"
#include "mission_start_point.h"
#include "tjc_usart_hmi.h"
#include <stdio.h>

/** 把四组三位任务格式化为屏幕显示文本，不改变任务顺序。 */
static bool MissionAreaAction_FormatQrTask(const Camera_Revice_QrTask_t *task,
                                           char *text,
                                           size_t text_size)
{
    int written;

    if ((task == NULL) || (text == NULL) || (text_size < 16U))
    {
        return false;
    }

    written = snprintf(text,
                       text_size,
                       "%u%u%u+%u%u%u+%u%u%u+%u%u%u",
                       (unsigned)task->color_batch1[0],
                       (unsigned)task->color_batch1[1],
                       (unsigned)task->color_batch1[2],
                       (unsigned)task->position_batch1[0],
                       (unsigned)task->position_batch1[1],
                       (unsigned)task->position_batch1[2],
                       (unsigned)task->color_batch2[0],
                       (unsigned)task->color_batch2[1],
                       (unsigned)task->color_batch2[2],
                       (unsigned)task->position_batch2[0],
                       (unsigned)task->position_batch2[1],
                       (unsigned)task->position_batch2[2]);
    return (written == 15) && ((size_t)written < text_size);
}

/** 行驶期间并行准备达妙与升降；到点授权不重启准备和稳定计时。 */
bool MissionAreaQr_Start(MissionAreaContext_t *ctx, uint8_t action_arg, uint32_t timeout_ms)
{
    uint8_t start_point_id;

    if (action_arg != 0U)
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }

    Camera_Revice_ClearQrTask();
    ctx->qr_task_valid = false;
    ctx->qr_preparing = true;
    ctx->qr_posture_ready = false;
    ctx->qr_prepare_tick = HAL_GetTick();
    ctx->chassis_control_granted = false;
    ctx->raw_session = 0U;
    ctx->ring_action = MISSION_AREA_ACTION_NONE;
    ctx->qr_mode_retry_count = 0U;
    start_point_id = MissionRoute_Runtime_GetStartPointId();
    ctx->qr_dm_target = MISSION_QR_SELECTED_DM_POSITION;
    if (start_point_id == 1U)
    {
        ctx->qr_dm_target = MISSION_QR_LEFT_DM_POSITION;
    }
    else if (start_point_id == 2U)
    {
        ctx->qr_dm_target = MISSION_QR_RIGHT_DM_POSITION;
    }
    if (!Command_Control_Set_Dm_Target_Position(
            ctx->qr_dm_target))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }
    ctx->timeout_ms =
        (timeout_ms == 0U) ? MISSION_QR_ACTION_TIMEOUT_MS : timeout_ms;
    /* 达妙可能仍在从行驶姿态转向扫码姿态。升降不再串行等待达妙，
     * 这样起点 2 的末段转向和升降可以重叠；后续状态仍会同时检查
     * 达妙斜坡、升降运动预算和稳定时间，扫码不会提前开始。 */
    if (!Arm_Lift_To(MISSION_QR_SELECTED_LIFT_POSITION))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }
    if (DM_Position_Ramp_Is_At_Target(ctx->qr_dm_target))
    {
        ctx->deadline_tick = HAL_GetTick() +
            MISSION_QR_POSTURE_SETTLE_MS;
        ctx->phase = MISSION_AREA_ACTION_PHASE_POSTURE;
    }
    else
    {
        ctx->deadline_tick = HAL_GetTick() +
            MISSION_AREA_DM_MOVE_TIMEOUT_MS;
        ctx->phase = MISSION_AREA_ACTION_PHASE_QR_WAIT_POSTURE_DM;
    }
    ctx->status = MISSION_AREA_ACTION_STATUS_ACTIVE;
    printf("[QR FLOW] tick=%lu event=prepare dm=%.2f lift=%lu\r\n",
           (unsigned long)HAL_GetTick(), (double)ctx->qr_dm_target,
           (unsigned long)MISSION_QR_SELECTED_LIFT_POSITION);
    return true;
}

/** 处理扫码阶段；返回 true 表示本周期已处理，不能再推进其他区域。 */
bool MissionAreaQr_Process(MissionAreaContext_t *ctx, uint32_t now)
{
    Camera_Revice_QrTask_t task;
    char qr_text[16];

    if (ctx->phase ==
        MISSION_AREA_ACTION_PHASE_QR_WAIT_POSTURE_DM)
    {
        if (DM_Position_Ramp_Is_At_Target(ctx->qr_dm_target))
        {
            ctx->deadline_tick = now +
                MISSION_QR_POSTURE_SETTLE_MS;
            ctx->phase = MISSION_AREA_ACTION_PHASE_POSTURE;
        }
        else if (MissionAreaAction_TimeReached(
                     now, ctx->deadline_tick))
        {
            MissionAreaAction_Fault(ctx);
        }
        return true;
    }

    if (ctx->phase == MISSION_AREA_ACTION_PHASE_POSTURE)
    {
        if (Arm_Lift_Is_Motion_Pending() || !MissionAreaAction_TimeReached(now,
                                           ctx->deadline_tick))
        {
            return true;
        }
        if (!ctx->qr_posture_ready)
        {
            ctx->qr_posture_ready = true;
            printf("[QR FLOW] tick=%lu event=posture_ready elapsed_ms=%lu docked=%u\r\n",
                   (unsigned long)now, (unsigned long)(now-ctx->qr_prepare_tick),
                   ctx->chassis_control_granted ? 1U : 0U);
        }
        if (!ctx->chassis_control_granted) return true;
        /* 先向 UART7 相机请求扫码模式，再等待解析后的 QR_RESULT。 */
        /* 发送 SET_MODE 前清除旧结果；若发送后再清除，
         * 可能误删快速相机刚返回的本次二维码。 */
        Camera_Revice_ClearQrTask();
        if (!Camera_Revice_SendSetMode(1U))
        {
            ctx->deadline_tick = now +
                MISSION_RAW_RETRY_DELAY_MS;
            return true;
        }
        ctx->qr_mode_retry_count = 0U;
        printf("[QR FLOW] tick=%lu event=scan_request prepared_ms=%lu\r\n",
               (unsigned long)now, (unsigned long)(now-ctx->qr_prepare_tick));
        ctx->deadline_tick = now +
            MISSION_CAMERA_MODE_ACK_TIMEOUT_MS;
        ctx->phase =
            MISSION_AREA_ACTION_PHASE_QR_WAIT_MODE_ACK;
        return true;
    }

    /* 通过 CRC 校验的二维码结果也能证明相机已进入扫码模式。
     * 即使模式 ACK 丢失/延迟，也先接收有效任务；旧任务已在本次扫码开始前清除。 */
    if (((ctx->phase == MISSION_AREA_ACTION_PHASE_QR_WAIT_MODE_ACK) ||
         (ctx->phase == MISSION_AREA_ACTION_PHASE_WAIT_QR)) &&
        ctx->chassis_control_granted &&
        Camera_Revice_TakeQrTask(&task))
    {
        if (!MissionAreaAction_FormatQrTask(&task, qr_text, sizeof(qr_text)))
        {
            MissionAreaAction_Fault(ctx);
            return true;
        }
        /* 屏幕显示失败只记录诊断，不丢弃已接收的有效任务。 */
        bool hmi_ok = TJC_HMI_Show_Qr_Text(qr_text);
        printf("[QR] tick=%lu accepted text=%s hmi=%s entry_ack_pending=%u\r\n",
               (unsigned long)now, qr_text, hmi_ok ? "ok" : "failed",
               ctx->phase == MISSION_AREA_ACTION_PHASE_QR_WAIT_MODE_ACK ? 1U : 0U);
        ctx->qr_task = task;
        ctx->qr_task_valid = true;
        /* 12 位任务已经完整接收并校验；路线可立即离开二维码点，
         * 相机模式切换和机械回位继续由本状态机后台完成。 */
        ctx->status = MISSION_AREA_ACTION_STATUS_HANDOFF_READY;
        ctx->qr_preparing = false;
        ctx->deadline_tick = now;
        ctx->phase = MISSION_AREA_ACTION_PHASE_QR_RETURN_LIFT;
        return true;
    }

    if (ctx->phase ==
        MISSION_AREA_ACTION_PHASE_QR_WAIT_MODE_ACK)
    {
        uint8_t ack_mode;
        uint8_t ack_status;

        if (Camera_Revice_TakeSetModeAck(&ack_mode, &ack_status) &&
            (ack_mode == 1U) && (ack_status == 0U))
        {
            ctx->deadline_tick = now +
                ctx->timeout_ms;
            ctx->phase =
                MISSION_AREA_ACTION_PHASE_WAIT_QR;
            printf("[QR] mode_ack=ok waiting_result\r\n");
            return true;
        }
        if (MissionAreaAction_TimeReached(now,
                                          ctx->deadline_tick))
        {
            /* 扫码入口允许恢复：相机启动慢或模式请求/确认丢失时保持停车，
             * 按受限频率重试直到确认或主动取消；不切空闲模式，也不清除已缓存结果。 */
            if (Camera_Revice_SendSetMode(1U))
            {
                ctx->deadline_tick = now +
                    MISSION_CAMERA_MODE_ACK_TIMEOUT_MS;
            }
            else
            {
                ctx->deadline_tick = now +
                    MISSION_RAW_RETRY_DELAY_MS;
            }
        }
        return true;
    }

    if (ctx->phase == MISSION_AREA_ACTION_PHASE_WAIT_QR)
    {
        /* 待接收二维码在上方优先处理，先于模式确认和结果等待的超时判断。 */
        /* 扫码结果超时后重新请求模式 1，允许相机继续采集；
         * 不因单次延迟切回空闲或永久中断扫码。 */
        if (MissionAreaAction_TimeReached(now,
                                          ctx->deadline_tick))
        {
            printf("[QR] result_timeout retry_mode=1\r\n");
            Camera_Revice_ClearQrTask();
            if (Camera_Revice_SendSetMode(1U))
            {
                ctx->qr_mode_retry_count = 0U;
                ctx->deadline_tick = now +
                    MISSION_CAMERA_MODE_ACK_TIMEOUT_MS;
                ctx->phase =
                    MISSION_AREA_ACTION_PHASE_QR_WAIT_MODE_ACK;
            }
            else
            {
                ctx->deadline_tick = now +
                    MISSION_RAW_RETRY_DELAY_MS;
            }
        }
        return true;
    }

    if (ctx->phase == MISSION_AREA_ACTION_PHASE_QR_RETURN_LIFT)
    {
        /* 先下发升降安全高度，再等待其运动预算与稳定时间，最后启动达妙回转。 */
        if (!Arm_Lift_To(MISSION_QR_AFTER_SCAN_LIFT_POSITION))
        {
            MissionAreaAction_Fault(ctx);
            return true;
        }
        ctx->deadline_tick = now +
            MISSION_QR_AFTER_SCAN_LIFT_SETTLE_MS;
        ctx->phase =
            MISSION_AREA_ACTION_PHASE_QR_WAIT_RETURN_LIFT;
        return true;
    }

    if (ctx->phase == MISSION_AREA_ACTION_PHASE_QR_RETURN_DM)
    {
        if (!Command_Control_Set_Dm_Target_Position(
                MISSION_QR_AFTER_SCAN_DM_POSITION))
        {
            MissionAreaAction_Fault(ctx);
            return true;
        }
        ctx->deadline_tick = now +
            MISSION_AREA_DM_MOVE_TIMEOUT_MS;
        ctx->phase = MISSION_AREA_ACTION_PHASE_QR_WAIT_RETURN_DM;
        return true;
    }

    if (ctx->phase == MISSION_AREA_ACTION_PHASE_QR_WAIT_RETURN_DM)
    {
        if (DM_Position_Ramp_Is_At_Target(
                MISSION_QR_AFTER_SCAN_DM_POSITION))
        {
            ctx->deadline_tick = now +
                MISSION_QR_AFTER_SCAN_DM_SETTLE_MS;
            ctx->phase =
                MISSION_AREA_ACTION_PHASE_QR_RETURN_DM_SETTLE;
        }
        else if (MissionAreaAction_TimeReached(
                     now, ctx->deadline_tick))
        {
            MissionAreaAction_Fault(ctx);
        }
        return true;
    }

    if (ctx->phase ==
        MISSION_AREA_ACTION_PHASE_QR_RETURN_DM_SETTLE)
    {
        if (MissionAreaAction_TimeReached(now,
                                          ctx->deadline_tick))
        {
            /* 达妙软件斜坡结束并经过稳定等待后，请求相机切换跟踪模式 2。
             * 发送失败按配置间隔重试；收到匹配 ACK 后才结束扫码区域。
             * 软件斜坡完成不代表编码器确认机械到位。 */
            if (!Camera_Revice_SendSetMode(2U))
            {
                ctx->deadline_tick = now +
                    MISSION_RAW_RETRY_DELAY_MS;
                return true;
            }
            ctx->qr_mode_retry_count = 0U;
            ctx->deadline_tick = now +
                MISSION_CAMERA_MODE_ACK_TIMEOUT_MS;
            ctx->phase =
                MISSION_AREA_ACTION_PHASE_QR_WAIT_TRACK_ACK;
        }
        return true;
    }

    if (ctx->phase ==
        MISSION_AREA_ACTION_PHASE_QR_WAIT_RETURN_LIFT)
    {
        if (Arm_Lift_Is_Motion_Pending() || !MissionAreaAction_TimeReached(now,
                                           ctx->deadline_tick))
        {
            return true;
        }
        /* 升降运动预算和稳定等待均结束后才进入达妙回转；此处不是编码器到位反馈。 */
        ctx->deadline_tick = now;
        ctx->phase = MISSION_AREA_ACTION_PHASE_QR_RETURN_DM;
        return true;
    }

    if (ctx->phase == MISSION_AREA_ACTION_PHASE_QR_WAIT_TRACK_ACK)
    {
        uint8_t ack_mode;
        uint8_t ack_status;

        if (Camera_Revice_TakeSetModeAck(&ack_mode, &ack_status) &&
            (ack_mode == 2U) && (ack_status == 0U))
        {
            MissionAreaAction_LightOff();
            ctx->status = MISSION_AREA_ACTION_STATUS_DONE;
            ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
            return true;
        }
        if (MissionAreaAction_TimeReached(now,
                                          ctx->deadline_tick))
        {
            if (ctx->qr_mode_retry_count >=
                MISSION_CAMERA_MODE_MAX_RETRIES)
            {
                MissionAreaAction_Fault(ctx);
                return true;
            }
            if (Camera_Revice_SendSetMode(2U))
            {
                ctx->qr_mode_retry_count++;
                ctx->deadline_tick = now +
                    MISSION_CAMERA_MODE_ACK_TIMEOUT_MS;
            }
            else
            {
                ctx->deadline_tick = now +
                    MISSION_RAW_RETRY_DELAY_MS;
            }
        }
        return true;
    }

    return false;
}
