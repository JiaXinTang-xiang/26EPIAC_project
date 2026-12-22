#include "communication_task.h"
#include "arm_chassis_link.h"
#include "arm_bench.h"
#include "arm_config.h"
#include "arm_motion.h"
#include "arm_pick_place.h"
#include "bsp_key.h"
#include "fill_light.h"
#include "gimbal_control.h"
#include "servo_control.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 依路线顺序为 RAW1、PROC1、BUF1、RAW2、PROC2、BUF2。
 * 联调暂用同一角度，逐站核对后在对应位置填写实际预抓取角。 */
static const float station_prepare_deg[] = {
    GIMBAL_PREGRASP_ANGLE_DEG, GIMBAL_PREGRASP_ANGLE_DEG, GIMBAL_PREGRASP_ANGLE_DEG,
    GIMBAL_PREGRASP_ANGLE_DEG, GIMBAL_PREGRASP_ANGLE_DEG, GIMBAL_PREGRASP_ANGLE_DEG
};
#define ARM_STATION_COUNT (sizeof(station_prepare_deg) / sizeof(station_prepare_deg[0]))
#define PANEL_NOTICE_MS 3000U
#define HOST_REPLY_TIMEOUT_MS 8U
#define QR_CODE_LENGTH 15U
#define HOST_RX_SIZE 1024U
#define HOST_BINARY_IDLE_MS 1500U

typedef enum {
    JOB_IDLE, JOB_STARTING, JOB_ROUTE, JOB_PREPARING, JOB_POSITIONED,
    JOB_RETURNING, JOB_RELEASE, JOB_STOPPING, JOB_FAULT
} ArmJob;

static LinkRx chassis_rx, screen_rx;
static struct {
    uint8_t bytes[HOST_RX_SIZE];
    volatile uint16_t head, tail;
} host_rx;
static LinkDecoder chassis_decoder;
static VisionParser host_parser;
static uint8_t host_binary, formal_seen, vision_job, echo_pending, debug_error;
static uint8_t work_host_seen, work_job, work_active;
static uint8_t work_stage;
static uint32_t work_host_ms;
static uint16_t bench_token, echo_token;
static uint16_t setup_id;
static uint8_t setup_result = SETUP_DONE, setup_base_active, setup_base_stopping;
static uint32_t setup_base_id, setup_base_ready_ms, setup_base_started_ms;
static uint8_t setup_base_seen;
static uint8_t setup_drive_supported, setup_drive_active, setup_drive_finishing;
static uint32_t setup_drive_ms;
static uint32_t tray_startup_tick;
static uint32_t host_binary_ms, formal_ms, echo_ms;
/* 仅通信任务写入，供Watch查看。 */
static ArmJob job;
static uint32_t job_id, last_peer_ms;
static uint8_t peer, parked, stop_pending, peer_seen, station;
static uint8_t chassis_imu_stage;
static uint32_t chassis_imu_span_mdeg = UINT32_MAX;
static uint8_t selected_route;  /* 1或2，从接单到结束保持同一编号。 */
static uint8_t release_after_stop; /* 已确认停车后结束任务，与正常跑完路线区分。 */
/* KEY2一键抓放从物料盘0度起步，为放置后的逆时针换位留出行程。 */
static uint8_t tray_startup_pending = !ARM_PICK_PLACE_KEY2_MODE;
static uint8_t tray_return_home_sent; /* 每条路线收到返程确认后只成功下发一次。 */
static char screen_command[16];
static uint8_t screen_size, screen_discard;
static uint8_t panel_mode;
static const char *panel_notice;
static uint32_t panel_notice_ms;
static char host_command[96];
static uint8_t host_size, host_discard;
static volatile uint8_t host_rx_lost;
static uint8_t host_finished_station;  /* 本轮最后一次由 Jetson 放行的工位，用于补发 ACK。 */
static uint32_t pick_place_run; /* 本工位最近一次接收的抓放序号。 */
static uint8_t pick_place_execution_accepted;
#if ARM_PICK_PLACE_KEY2_MODE
static uint8_t key2_parameter_error;
#endif
static char qr_task[QR_CODE_LENGTH + 1U];
static uint8_t qr_panel_sent;

void My_UART_Callback(uint8_t *buffer, uint16_t size)
{
    (void)buffer;
    (void)size;
}

void ArmLink_ChassisRx(uint8_t *buffer, uint16_t size)
{
    Link_Push(&chassis_rx, buffer, size);
}

void ArmLink_ScreenRx(uint8_t *buffer, uint16_t size)
{
    Link_Push(&screen_rx, buffer, size);
}

void ArmLink_HostRx(uint8_t *buffer, uint16_t size)
{
    uint16_t used = (host_rx.head + HOST_RX_SIZE - host_rx.tail) % HOST_RX_SIZE;

    /* 收到UART错误或可用空间不足时丢弃这一批，避免把丢字节前后的命令拼在一起。 */
    if (buffer == NULL || size >= HOST_RX_SIZE - used)
        host_rx_lost = 1U;
    if (!host_rx_lost)
    {
        uint16_t head = host_rx.head;
        while (size-- != 0U)
        {
            host_rx.bytes[head] = *buffer++;
            head = (head + 1U) % HOST_RX_SIZE;
        }
        __DMB();
        host_rx.head = head;
    }
}

static uint8_t ArmLink_HostByte(uint8_t *byte)
{
    uint16_t tail = host_rx.tail;
    if (tail == host_rx.head) return 0U;
    __DMB();
    *byte = host_rx.bytes[tail];
    __DMB();
    host_rx.tail = (tail + 1U) % HOST_RX_SIZE;
    return 1U;
}

/* 启动之后原动作任务独占轴控制。这里只检查回零交接和运输姿态。 */
static uint8_t ArmLink_AxesStowed(void)
{
    float lift, extend;
    if (!Arm_HomingSucceeded() ||
        (arm_motion_state != ARM_MOTION_IDLE && arm_motion_state != ARM_MOTION_DONE))
        return 0U;
    return Arm_GetPositionMm(1U, &lift) == HAL_OK && Arm_GetPositionMm(2U, &extend) == HAL_OK &&
           lift <= 1.0f && extend <= 1.0f;
}

static uint8_t ArmLink_GimbalHolding(void)
{
    return g_gimbal_home.phase == 2U && g_gimbal_motion.phase == GIMBAL_MOTION_KEEP_POSITION &&
           g_gimbal_motion_request == 0U && g_gimbal_motion.error == GIMBAL_MOTION_OK;
}

static uint8_t ArmLink_GimbalAt(float target)
{
    float degrees = g_gimbal_motion.actual_pos * (-180.0f / 3.14159265358979323846f);
    return ArmLink_GimbalHolding() &&
           fabsf(remainderf(degrees - target, 360.0f)) <= GIMBAL_ARRIVAL_TOLERANCE_DEG;
}

/* 工位间沿用当前云台角；升降和伸缩收起、云台停稳后才允许底盘行驶。 */
static uint8_t ArmLink_CanTravel(void)
{
    return ArmLink_AxesStowed() && ArmLink_GimbalHolding();
}

static uint8_t ArmLink_PeerFresh(uint32_t now)
{
    return peer_seen && now - last_peer_ms <= LINK_FRESH_MS;
}

static uint8_t ArmLink_CanStart(uint32_t now)
{
    return !ARM_QT_BENCH_MODE && !ARM_PICK_PLACE_KEY2_MODE && !ArmBench_Active() &&
           job == JOB_IDLE && peer == LINK_IDLE && ArmLink_PeerFresh(now) && ArmLink_CanTravel();
}

#if ARM_PICK_PLACE_KEY2_MODE
/* 单测每批第一件从开机初始角起转，升降和伸缩须已收起。 */
static uint8_t ArmLink_Key2Ready(void)
{
    return job == JOB_IDLE && ArmLink_AxesStowed() && ArmLink_GimbalAt(GIMBAL_INITIAL_ANGLE_DEG);
}
#endif

static uint8_t ArmLink_PickPlaceParked(uint32_t now)
{
    return job == JOB_POSITIONED && peer == LINK_PARKED && !stop_pending && ArmLink_PeerFresh(now);
}

static uint8_t ArmLink_WorkAllowed(uint32_t now)
{
    return work_job && work_active && ArmLink_PickPlaceParked(now) &&
           now - work_host_ms <= ARM_BENCH_Z_HEARTBEAT_MS;
}

static uint8_t ArmLink_WorkReady(uint32_t now)
{
    return work_host_seen && now - work_host_ms <= ARM_BENCH_Z_HEARTBEAT_MS;
}

/* 串口终端和 Jetson 共用运输姿态检查，实际出站仍由原两板协议确认。 */
static uint8_t ArmLink_TryRelease(void)
{
    if (work_active || !parked || !ArmLink_PeerFresh(HAL_GetTick()) ||
        (job != JOB_POSITIONED && job != JOB_STOPPING && job != JOB_FAULT) ||
        (stop_pending && peer != LINK_STOPPED))
        return 0U;

    /* 已完成抓放时机械臂停在观测位。收到离站请求才收起，收起后才发放行帧。 */
    if (peer != LINK_STOPPED && pick_place_run != 0U)
    {
        ArmPickPlaceState state = ArmPickPlace_GetState();
        if (state == ARM_PICK_PLACE_DONE) return ArmPickPlace_Stow() == HAL_OK;
        if (state == ARM_PICK_PLACE_STOWING) return 1U;
        if (state != ARM_PICK_PLACE_STOWED) return 0U;
    }
    if (!ArmLink_CanTravel()) return 0U;

    release_after_stop = peer == LINK_STOPPED;
    stop_pending = 0U;
    job = JOB_RELEASE;
    return 1U;
}

/* 串口屏显示和 Jetson 状态回复共用回零、任务阶段判定。 */
static const char *ArmLink_HomeStatus(void)
{
    if (Arm_HomingFailed() || arm_motion_state == ARM_MOTION_ERROR ||
        g_gimbal_home.error != 0U || g_gimbal_motion.phase == GIMBAL_MOTION_ERROR)
        return "ERR";
    if (Arm_HomingSucceeded() && g_gimbal_home.phase == 2U)
        return "OK";
    return "RUN";
}

static const char *ArmLink_JobPhase(uint32_t now)
{
#if ARM_PICK_PLACE_KEY2_MODE
    (void)now;
    if (key2_parameter_error) return "KEY2_RANGE";
    if (ArmPickPlace_GetState() == ARM_PICK_PLACE_IDLE && !ArmLink_Key2Ready())
        return "KEY2_WAIT_HOME";
    return ArmPickPlace_Key2Status();
#else
    static const char *const job_text[] = {
        "IDLE", "STARTING", "DRIVING", "PREPARING", "POSITIONED",
        "RETURNING", "RELEASE", "STOPPING", "FAULT"
    };

    if (ArmLink_CanStart(now)) return ArmLink_WorkReady(now) ? "READY" : "WAIT JETSON";
    if (job == JOB_ROUTE && peer == LINK_QR_WAIT && ArmLink_PeerFresh(now)) return "QR_WAIT";
    if (job == JOB_ROUTE && station > ARM_STATION_COUNT) return "GOING_HOME";
    if (job == JOB_POSITIONED && parked && ArmLink_PeerFresh(now))
    {
        if (pick_place_run != 0U)
        {
            static const char *const pick_place_text[] = {
                "PREGRASP", "OBSERVING", "OBSERVED", "PICK_PLACE",
                "PLACED", "STOWING", "STOWING", "FAULT"
            };
            return pick_place_text[ArmPickPlace_GetState()];
        }
        return "PREGRASP";
    }
    if (job == JOB_STOPPING && peer == LINK_STOPPED && ArmLink_PeerFresh(now)) return "STOPPED";
    return job_text[job];
#endif
}

/* 只在空闲页显示校准提示，路线、扫码及Jetson仍使用原任务状态。 */
static const char *ArmLink_ImuPanelText(uint32_t now)
{
    if (job != JOB_IDLE || chassis_imu_stage == LINK_IMU_UNREPORTED) return NULL;
    if (!ArmLink_PeerFresh(now)) return "IMU LINK OFF";
    switch (chassis_imu_stage)
    {
    case LINK_IMU_WAIT_ARM: return "IMU WAIT ARM";
    case LINK_IMU_WAIT: return "IMU WAIT STILL";
    case LINK_IMU_CAL: return "IMU CAL";
    case LINK_IMU_CHECK: return "IMU CHECK";
    case LINK_IMU_OK:
#if ARM_PICK_PLACE_KEY2_MODE
        return "IMU OK TEST";
#else
        if (ArmLink_CanStart(now)) return ArmLink_WorkReady(now) ? "IMU OK START" : "IMU OK WAIT JETSON";
        return "IMU OK WAIT";
#endif
    case LINK_IMU_ERR: return "IMU ERR RESET";
    default: return NULL;
    }
}

/* 沿用页面0的 t0，扫码后用两行显示简短状态和完整任务码。 */
static HAL_StatusTypeDef ArmLink_PanelUpdate(void)
{
    const uint32_t now = HAL_GetTick();
    const char *link = ArmLink_PeerFresh(now) ? "LINK ON" : "LINK OFF";
    const char *home = ArmLink_HomeStatus();
    const char *phase = ArmLink_JobPhase(now);
    const char *imu_text = ArmLink_ImuPanelText(now);
    unsigned panel_route = job == JOB_IDLE ? 0U : selected_route;
    unsigned panel_station = job == JOB_IDLE ? 0U : station;
    char packet[96];

    if (panel_notice != NULL)
    {
        if (now - panel_notice_ms < PANEL_NOTICE_MS) phase = panel_notice;
        else panel_notice = NULL;
    }
    int length;
    if (imu_text != NULL && panel_notice == NULL && ArmLink_PeerFresh(now) &&
        chassis_imu_span_mdeg <= LINK_IMU_SPAN_MAX_MDEG)
    {
        const unsigned whole = (unsigned)(chassis_imu_span_mdeg / 1000U);
        const unsigned fractional = (unsigned)(chassis_imu_span_mdeg % 1000U);
        /* 空闲页两行显示状态和峰峰值。上一轮任务码仍在时，给任务码保留第二行。 */
        if (qr_task[0] != '\0')
            length = snprintf(packet, sizeof(packet), "t0.txt=\"%s P%u.%03u\\rQR %s\"\xFF\xFF\xFF",
                              imu_text, whole, fractional, qr_task);
        else
            length = snprintf(packet, sizeof(packet), "t0.txt=\"%s\\rPP %u.%03u deg H:%s\"\xFF\xFF\xFF",
                              imu_text, whole, fractional, home);
    }
    else if (imu_text != NULL && panel_notice == NULL && qr_task[0] != '\0')
        length = snprintf(packet, sizeof(packet), "t0.txt=\"%s\\rQR %s\"\xFF\xFF\xFF", imu_text, qr_task);
    else if (imu_text != NULL && panel_notice == NULL)
        length = snprintf(packet, sizeof(packet), "t0.txt=\"%s | H:%s\"\xFF\xFF\xFF", imu_text, home);
    else if (qr_task[0] == '\0')
        length = snprintf(packet, sizeof(packet), "t0.txt=\"%s | HOME %s | R%u/S%u %s\"\xFF\xFF\xFF",
                          link, home, panel_route, panel_station, phase);
    else
        length = snprintf(packet, sizeof(packet), "t0.txt=\"L:%c H:%c R%u/S%u %s\\rQR %s\"\xFF\xFF\xFF",
                          ArmLink_PeerFresh(now) ? '+' : '-', home[0], panel_route, panel_station,
                          phase, qr_task);
    if (length <= 0 || (unsigned)length >= sizeof(packet)) return HAL_ERROR;
    return HAL_UART_Transmit(&huart2, (uint8_t *)packet, (uint16_t)length, 10U);
}

static void ArmLink_HostReply(void)
{
    const uint32_t now = HAL_GetTick();
    const char *phase = ArmLink_JobPhase(now);
    unsigned route = 0U;
    unsigned active_station = 0U;
    unsigned long active_job = 0UL;
    char line[96];

    if (job != JOB_IDLE)
    {
        active_job = (unsigned long)job_id;
        route = selected_route;
        if (station <= ARM_STATION_COUNT && !(job == JOB_ROUTE && peer == LINK_QR_WAIT))
            active_station = station;
    }

    int length = snprintf(line, sizeof(line), "STATUS LINK=%s HOME=%s ROUTE=%u STATION=%u PHASE=%s JOB=%lu\r\n",
                          ArmLink_PeerFresh(now) ? "UP" : "DOWN", ArmLink_HomeStatus(),
                          route, active_station, phase, active_job);
    if (length > 0 && (unsigned)length < sizeof(line))
        (void)HAL_UART_Transmit(&huart6, (uint8_t *)line, (uint16_t)length, HOST_REPLY_TIMEOUT_MS);
}

/* 任务号和工位只接受十进制，防止超范围值被截断成另一个有效编号。 */
static uint8_t ArmLink_ParseHostNumber(const char **cursor, uint32_t *result)
{
    const char *text = *cursor;
    uint32_t value = 0U;
    if (*text < '0' || *text > '9') return 0U;
    do
    {
        uint32_t digit = (uint32_t)(*text - '0');
        if (value > (UINT32_MAX - digit) / 10U) return 0U;
        value = value * 10U + digit;
        text++;
    } while (*text >= '0' && *text <= '9');
    *cursor = text;
    *result = value;
    return 1U;
}

/* 字符串进入屏幕指令前校验四组数字、颜色集合以及两个位置排列。 */
static uint8_t ArmLink_QrValid(const char *code)
{
    if (strlen(code) != QR_CODE_LENGTH) return 0U;
    uint8_t color_mask = 0U;
    for (unsigned group = 0U; group < 4U; ++group)
    {
        uint8_t mask = 0U;
        unsigned start = group * 4U;
        char max_digit = group % 2U == 0U ? '6' : '3';
        for (unsigned i = 0U; i < 3U; ++i)
        {
            char digit = code[start + i];
            if (digit < '1' || digit > max_digit) return 0U;
            uint8_t bit = (uint8_t)(1U << (digit - '1'));
            if (mask & bit) return 0U;
            mask |= bit;
        }
        if (group < 3U && code[start + 3U] != '+') return 0U;
        if (group == 0U) color_mask = mask;
        if (group == 2U && mask != color_mask) return 0U;
    }
    return 1U;
}

static uint8_t ArmLink_StoreQr(const char *code)
{
    memcpy(qr_task, code, sizeof(qr_task));
    qr_panel_sent = ArmLink_PanelUpdate() == HAL_OK;
    return qr_panel_sent;
}

/* 实车扫码绑定本轮任务号。待机时用任务号0联调显示。 */
static void ArmLink_HostQr(const char *arguments)
{
    uint32_t requested_job;
    const char *code = arguments;
    const char *error = "FORMAT";
    char line[64];
    int length;

    if (ArmLink_ParseHostNumber(&code, &requested_job) && *code == ' ' && ArmLink_QrValid(code + 1))
    {
        code++;
        if ((job == JOB_IDLE && requested_job == 0U) ||
            (job == JOB_ROUTE && requested_job == job_id && peer == LINK_QR_WAIT &&
             ArmLink_PeerFresh(HAL_GetTick()) && !stop_pending && ArmLink_CanTravel()))
        {
            error = ArmLink_StoreQr(code) ? NULL : "PANEL_TX";
        }
        else if (job == JOB_ROUTE && requested_job == job_id && qr_panel_sent &&
                 strcmp(qr_task, code) == 0 && !stop_pending)
            error = NULL; // 已离开扫码点时，仍可确认同一任务码的补发。
        else
            error = "NOT_READY";
    }

    if (error == NULL)
        length = snprintf(line, sizeof(line), "ACK QR %lu %s\r\n", (unsigned long)requested_job, code);
    else
        length = snprintf(line, sizeof(line), "NACK QR %s\r\n", error);
    if (length > 0 && (unsigned)length < sizeof(line))
        (void)HAL_UART_Transmit(&huart6, (uint8_t *)line, (uint16_t)length, HOST_REPLY_TIMEOUT_MS);
}

/* ACK 表示已接受放行请求，底盘进入下一站仍以 STATUS 为准。 */
static void ArmLink_HostFinish(uint32_t requested_job, uint32_t requested_station)
{
    const char *error = NULL;
    char line[64];
    int length;

    if (job == JOB_IDLE || requested_job != job_id || requested_station == 0U ||
        requested_station > ARM_STATION_COUNT)
        error = "MISMATCH";
    else if (requested_station != host_finished_station)
    {
        if (requested_station != station)
            error = "MISMATCH";
        else if (job != JOB_POSITIONED || peer != LINK_PARKED || stop_pending || !ArmLink_TryRelease())
            error = "NOT_READY";
        else
            host_finished_station = station;
    }

    if (error == NULL)
        length = snprintf(line, sizeof(line), "ACK FINISH %lu %lu\r\n",
                          (unsigned long)requested_job, (unsigned long)requested_station);
    else
        length = snprintf(line, sizeof(line), "NACK FINISH %lu %lu %s\r\n",
                          (unsigned long)requested_job, (unsigned long)requested_station, error);
    if (length > 0 && (unsigned)length < sizeof(line))
        (void)HAL_UART_Transmit(&huart6, (uint8_t *)line, (uint16_t)length, HOST_REPLY_TIMEOUT_MS);
}

/* 前三项是任务号、工位号和抓放序号。省略坐标时保留预设值。 */
static uint8_t ArmLink_ParsePickPlace(const char *cursor, uint32_t ids[3],
                                     float *targets, unsigned target_count)
{
    for (unsigned i = 0U; i < 3U; ++i)
    {
        if (!ArmLink_ParseHostNumber(&cursor, &ids[i])) return 0U;
        if (i == 2U && *cursor == '\0') return 1U;
        if (*cursor != ' ') return 0U;
        ++cursor;
    }
    for (unsigned i = 0U; i < target_count; ++i)
    {
        char *end;
        if (*cursor == ' ') return 0U;
        targets[i] = strtof(cursor, &end);
        if (end == cursor) return 0U;
        cursor = end;
        if (i + 1U == target_count) return *cursor == '\0';
        if (*cursor++ != ' ') return 0U;
    }
    return 0U;
}

static void ArmLink_HostPickPlace(uint8_t observe, const char *arguments)
{
    const char *command = observe ? "OBSERVE" : "PICKPLACE";
    const char *error = NULL;
    uint32_t ids[3];
    float target[4] = {
        ARM_PICK_PLACE_PICK_DOWN_MM, ARM_PICK_PLACE_PLACE_ANGLE_DEG,
        ARM_PICK_PLACE_PLACE_OUT_MM, ARM_PICK_PLACE_PLACE_DOWN_MM
    };
    if (observe)
    {
        target[0] = ARM_PICK_PLACE_OBSERVE_OUT_MM;
        target[1] = ARM_PICK_PLACE_OBSERVE_DOWN_MM;
    }
    char line[72];
    int length;

    if (!ArmLink_ParsePickPlace(arguments, ids, target, observe ? 2U : 4U))
    {
        length = snprintf(line, sizeof(line), "NACK %s FORMAT\r\n", command);
    }
    else
    {
        if (ids[0] != job_id || ids[1] != station || ids[1] == 0U ||
            ids[1] > ARM_STATION_COUNT || ids[2] == 0U || ids[2] < pick_place_run)
            error = "MISMATCH";
        else if (!ArmLink_PickPlaceParked(HAL_GetTick()))
            error = "NOT_READY";
        /* 相同序号重发只确认已接收的阶段。 */
        else if (ids[2] != pick_place_run || (!observe && !pick_place_execution_accepted))
        {
            HAL_StatusTypeDef result = HAL_BUSY;
            if (observe && (ArmLink_CanTravel() || ArmPickPlace_GetState() == ARM_PICK_PLACE_DONE))
                result = ArmPickPlace_Observe(target[0], target[1], station_prepare_deg[station - 1U]);
            else if (!observe && ids[2] == pick_place_run)
                result = ArmPickPlace_Execute(target[0], target[1], target[2], target[3]);

            if (result == HAL_OK)
            {
                pick_place_run = ids[2];
                pick_place_execution_accepted = !observe;
            }
            else error = result == HAL_ERROR ? "RANGE" : "NOT_READY";
        }

        if (error == NULL)
            length = snprintf(line, sizeof(line), "ACK %s %lu %lu %lu\r\n", command,
                              (unsigned long)ids[0], (unsigned long)ids[1], (unsigned long)ids[2]);
        else
            length = snprintf(line, sizeof(line), "NACK %s %lu %lu %lu %s\r\n", command,
                              (unsigned long)ids[0], (unsigned long)ids[1], (unsigned long)ids[2], error);
    }
    if (length > 0 && (unsigned)length < sizeof(line))
        (void)HAL_UART_Transmit(&huart6, (uint8_t *)line, (uint16_t)length, HOST_REPLY_TIMEOUT_MS);
}

static uint8_t ArmLink_SendVision(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint8_t frame[VISION_MAX_FRAME];
    uint16_t size = Vision_Pack(frame, VISION_SOF_MCU, cmd, data, len);
    /* 115200 8N1 下最大261字节约23ms，发送在任务中进行。 */
    return HAL_UART_Transmit(&huart6, frame, size, 4U + ((uint32_t)size * 10000U + 115199U) / 115200U)
           == HAL_OK;
}

static void ArmLink_SendVisionStatus(uint32_t now)
{
    const ArmBenchStatus *bench = ArmBench_GetStatus();
    uint8_t payload[VISION_STATUS_LEN] = {0};
    Vision_PutU16(payload, bench_token);
    payload[2] = bench->state;
    payload[3] = bench->reason;
    Vision_PutU16(payload + 4, Vision_RequestId());
    Vision_PutU32(payload + 6, job == JOB_IDLE ? 0U : job_id);
    payload[10] = job == JOB_IDLE || (job == JOB_ROUTE && peer == LINK_QR_WAIT) ? 0U : station;
    const VisionObservation *observation = Vision_GetObservation(now);
    payload[11] = observation == NULL || observation->status != VISION_OK ? VISION_IDLE : observation->task;
    Vision_PutU32(payload + 12, bench->vision.frame_id);
    payload[16] = bench->vision.status;
    payload[17] = bench->aligned_frames | VISION_BENCH_MANUAL_Z |
                  (ARM_QT_BENCH_MODE ? VISION_BENCH_FIXED_TRACK | VISION_BENCH_FIXED_STORE_VIEW : 0U) |
                  (bench->z_held ? VISION_BENCH_Z_HELD : 0U);
    if (bench->pose_valid)
    {
        Vision_PutU16(payload + 18, (uint16_t)(int16_t)lroundf(bench->yaw_deg * 100.0f));
        Vision_PutU16(payload + 20, (uint16_t)lroundf(bench->out_mm * 100.0f));
        Vision_PutU16(payload + 22, (uint16_t)lroundf(bench->down_mm * 100.0f));
    }
    Vision_PutU16(payload + 24, (uint16_t)bench->vision.du);
    Vision_PutU16(payload + 26, (uint16_t)bench->vision.dv);
    payload[28] = bench->pose_valid | (ArmLink_PeerFresh(now) << 1) | (vision_job << 2) |
                  VISION_STATUS_HAS_BENCH_Z | VISION_STATUS_RING_MEASURE;
    if (bench->pick_pending) payload[28] |= VISION_STATUS_PICK_PENDING;
    if (Claw_GetState() == CLAW_STATE_OPEN) payload[28] |= VISION_STATUS_CLAW_OPEN;
    if (ARM_QT_BENCH_MODE) payload[28] |= VISION_STATUS_QT_BENCH;
    payload[29] = debug_error ? debug_error : bench->z_error;
    (void)ArmLink_SendVision(VISION_ARM_STATUS, payload, sizeof(payload));
}

static void ArmLink_EchoReport(uint8_t result)
{
    uint8_t payload[3] = {0U, 0U, result};
    Vision_PutU16(payload, echo_token);
    echo_pending = 0U;
    (void)ArmLink_SendVision(VISION_ECHO_REPORT, payload, sizeof(payload));
}

/* 台架短步可在已到位的对车姿态执行，工位间行驶仍使用收拢姿态。 */
static uint8_t ArmLink_SetupPoseHeld(void)
{
    return Claw_GetState() == CLAW_STATE_OPEN &&
           ((ArmLink_AxesStowed() && ArmLink_GimbalAt(ARM_BENCH_OBSERVE_ANGLE_DEG)) ||
            (Arm_HomingSucceeded() && ArmLink_GimbalHolding() && ArmBench_AtParkingView()));
}

static uint8_t ArmLink_SetupBaseReady(uint32_t now)
{
    return setup_base_seen && now - setup_base_ready_ms <= LINK_FRESH_MS &&
           ArmLink_SetupPoseHeld() && !tray_startup_pending &&
           HAL_GetTick() - tray_startup_tick >= TRAY_STARTUP_SETTLE_MS;
}

/* 单独的工位握手让 Jetson 只能在正式停车期间调用已测好的点位动作。 */
static void ArmLink_SendWorkStatus(uint32_t now)
{
    uint8_t data[VISION_WORK_LEN] = {0};
    if (job != JOB_IDLE)
    {
        Vision_PutU32(data, job_id);
        data[4] = peer == LINK_QR_WAIT ? 0U : station;
        if (job == JOB_FAULT || job == JOB_STOPPING) data[5] = WORK_STOPPED;
        else if (job == JOB_RELEASE) data[5] = WORK_RELEASED;
        else if (work_active) data[5] = WORK_ACTIVE;
        else if (work_job && ArmLink_PickPlaceParked(now)) data[5] = WORK_PARKED;
    }
    (void)ArmLink_SendVision(VISION_WORK_STATUS, data, sizeof(data));
}

/* 原料抓取锁定 XY 后关闭灯；台架继续由界面手动控制灯光。 */
static void ArmLink_WorkTrackLight(void)
{
    if (work_active && work_stage == SETUP_FIXED_TRACK_GRAB && !ArmBench_Tracking())
    {
        (void)FillLight_Off();
        work_stage = 0U;
    }
}

static void ArmLink_SendSetupStatus(uint32_t now)
{
    uint8_t payload[4];
    Vision_PutU16(payload, setup_id);
    payload[2] = setup_result;
    payload[3] = ARM_QT_BENCH_MODE ? VISION_SETUP_FIXED : 0U;
    if (ArmBench_FixedLoad()) payload[3] |= VISION_SETUP_FIXED_LOAD;
    if (arm_motion_state == ARM_MOTION_ERROR)
        payload[3] |= (uint8_t)((uint8_t)arm_motion_error << 4);
    else if (g_gimbal_motion.error != GIMBAL_MOTION_OK)
        payload[3] |= 0xF0U;
    if (((ARM_QT_BENCH_MODE && job == JOB_IDLE) || ArmLink_WorkAllowed(now)) &&
        setup_result != SETUP_BUSY &&
        ArmBench_SetupReady())
    {
        payload[3] |= 1U;
        if (ArmLink_SetupBaseReady(now)) payload[3] |= 2U;
    }
    (void)ArmLink_SendVision(VISION_SETUP_STATUS, payload, sizeof(payload));
}

static void ArmLink_StopSetup(void)
{
    if (setup_base_active)
    {
        Link_Send(&huart5, LINK_SETUP_STOP, setup_base_id, 0U);
        if (setup_drive_active && !setup_base_stopping)
        {
            setup_drive_ms = HAL_GetTick();
            setup_base_started_ms = setup_drive_ms;
        }
        setup_base_stopping = 1U;
        return;
    }
    ArmBench_SetupStop();
    setup_result = SETUP_STOPPED;
}

/* 停止正式作业时撤销离站许可，并让两板各自停住已有的运动。 */
static void ArmLink_StopWork(void)
{
    work_active = 0U;
    work_stage = 0U;
    if (setup_result == SETUP_BUSY) ArmLink_StopSetup();
    (void)FillLight_Off();
    stop_pending = 1U;
    job = JOB_STOPPING;
}

static void ArmLink_WorkCommand(const uint8_t *data, uint32_t now)
{
    if (!work_job || Vision_GetU32(data) != job_id ||
        (data[4] != station && !(data[5] == WORK_ABORT && data[4] == 0U))) return;
    if (data[5] == WORK_ABORT && job != JOB_IDLE && job != JOB_RETURNING && job != JOB_STOPPING)
        ArmLink_StopWork();
    else if (ArmLink_PickPlaceParked(now))
    {
        if (data[5] == WORK_BEGIN && !work_active && ArmLink_WorkReady(now) &&
            setup_result != SETUP_BUSY && ArmLink_CanTravel())
            work_active = 1U;
        else if (data[5] == WORK_FINISH && ArmLink_WorkAllowed(now) && setup_result == SETUP_DONE &&
                 !setup_base_active && !ArmBench_Active() && Claw_GetState() == CLAW_STATE_OPEN &&
                 ArmLink_CanTravel() && FillLight_Off() == HAL_OK)
        {
            work_active = 0U;
            (void)ArmLink_TryRelease();
        }
    }
    ArmLink_SendWorkStatus(now);
}

static void ArmLink_SetupCommand(const uint8_t *data, uint8_t len, uint32_t now)
{
    if (len < VISION_SETUP_LEN) return;
    uint16_t request = Vision_GetU16(data);
    uint8_t action = data[2];
    const uint8_t tray_action = action >= SETUP_TRAY_SELECT && action <= SETUP_TRAY_STORE;
    const uint8_t custom_pose = ((action == SETUP_FIXED_GRAB || action == SETUP_FIXED_TRACK_GRAB) &&
                                 len == VISION_SETUP_GRAB_LEN) ||
                                ((action == SETUP_FIXED_STORE || action == SETUP_FIXED_STORE_VIEW) &&
                                 len == VISION_SETUP_STORE_LEN);
    if (len != (tray_action ? VISION_SETUP_TRAY_LEN : VISION_SETUP_LEN) && !custom_pose)
        return;
    const uint8_t formal_setup = ArmLink_WorkAllowed(now);
    const uint8_t bench_setup = ARM_QT_BENCH_MODE && job == JOB_IDLE;
    if (action == SETUP_STOP)
    {
        if (work_job && job != JOB_IDLE && job != JOB_RETURNING && job != JOB_STOPPING)
            ArmLink_StopWork();
        else if (bench_setup) ArmLink_StopSetup();
    }
    else if (request != 0U && request != setup_id && setup_result != SETUP_BUSY)
    {
        setup_id = request;
        setup_result = SETUP_REJECTED;
        if (bench_setup && (action == SETUP_CLAW_OPEN || action == SETUP_CLAW_CLOSE))
            setup_result = ArmBench_SetClaw(action == SETUP_CLAW_OPEN);
        else if ((bench_setup || formal_setup) &&
            (ArmBench_SetupReady() || action == SETUP_FIXED_VIEW || action == SETUP_FIXED_VIEW_CUSTOM) &&
            (action < SETUP_FIXED_VIEW ||
             (!tray_startup_pending && now - tray_startup_tick >= TRAY_STARTUP_SETTLE_MS &&
              (formal_setup || !ArmLink_PeerFresh(now) || peer == LINK_IDLE ||
               peer == LINK_NOT_READY || peer == LINK_STOPPED))))
        {
            if (action == SETUP_NUDGE)
            {
                uint16_t direction = Vision_GetU16(data + 3);
                uint16_t ticks = Vision_GetU16(data + 5);
                if (bench_setup && ArmLink_SetupBaseReady(now) && 1U <= direction && direction <= 6U &&
                    1U <= ticks && ticks <= LINK_SETUP_MAX_TICKS)
                {
                    if (++setup_base_id == 0U) ++setup_base_id;
                    setup_base_active = 1U;
                    setup_base_stopping = 0U;
                    setup_base_started_ms = now;
                    setup_result = SETUP_BUSY;
                    Link_Send(&huart5, LINK_SETUP_MOVE, setup_base_id, (uint8_t)(direction | (ticks << 4)));
                }
            }
            else
            {
                ArmBenchPose custom = {0};
                if (len == VISION_SETUP_GRAB_LEN)
                    custom.down = Vision_GetU16(data + 9) / 100.0f;
                else if (len == VISION_SETUP_STORE_LEN)
                    custom = (ArmBenchPose){Vision_GetI16(data + 9) / 100.0f,
                                            Vision_GetU16(data + 11) / 100.0f,
                                            Vision_GetU16(data + 13) / 100.0f};
                setup_result = ArmBench_SetupStart(action, Vision_GetI16(data + 3) / 100.0f,
                                                   Vision_GetU16(data + 5) / 100.0f,
                                                   Vision_GetU16(data + 7) / 100.0f,
                                                   custom_pose ? &custom : NULL,
                                                   tray_action ? data[9] : 0U, now);
                if (formal_setup && setup_result == SETUP_BUSY) work_stage = action;
            }
        }
    }
    ArmLink_SendSetupStatus(now);
}

/* 连续速度不走点位指令队列。两板以同一请求号绑定开始、更新和停止。 */
static void ArmLink_BaseDrive(const uint8_t *data, uint32_t now)
{
    uint16_t request = Vision_GetU16(data);
    int8_t forward = (int8_t)data[2], left = (int8_t)data[3], ccw = (int8_t)data[4];
    uint8_t finish = data[5];
    const uint8_t formal_drive = ArmLink_WorkAllowed(now);
    if (!request || finish > 1U || forward < -LINK_DRIVE_SCALE || forward > LINK_DRIVE_SCALE ||
        left < -LINK_DRIVE_SCALE || left > LINK_DRIVE_SCALE ||
        ccw < -LINK_DRIVE_SCALE || ccw > LINK_DRIVE_SCALE ||
        (setup_drive_supported < 2U && ccw && (forward || left)) ||
        (finish && (forward || left || ccw))) return;
    if (setup_drive_active && setup_id == request)
    {
        if (setup_base_stopping || setup_drive_finishing) return;
        if (!ArmLink_SetupPoseHeld() || (work_job && !formal_drive))
        {
            ArmLink_StopSetup();
            return;
        }
        if (finish)
        {
            setup_drive_finishing = 1U;
            setup_drive_ms = now;
        }
    }
    else if (!finish && request != setup_id && setup_result != SETUP_BUSY &&
             ((ARM_QT_BENCH_MODE && job == JOB_IDLE) || formal_drive) && setup_drive_supported &&
             ArmBench_SetupReady() && ArmLink_SetupBaseReady(now))
    {
        setup_id = request;
        if (++setup_base_id == 0U) ++setup_base_id;
        setup_base_active = setup_drive_active = 1U;
        setup_base_stopping = setup_drive_finishing = 0U;
        setup_base_started_ms = setup_drive_ms = now;
        setup_result = SETUP_BUSY;
        Link_Send(&huart5, LINK_DRIVE_START, setup_base_id, formal_drive ? station : 0U);
    }
    else return;
    if (finish)
        Link_Send(&huart5, LINK_DRIVE_FINISH, setup_base_id, 0U);
    else
    {
        uint32_t speeds = (uint32_t)data[2] | ((uint32_t)data[3] << 8) | ((uint32_t)data[4] << 16);
        Link_Send(&huart5, LINK_DRIVE_SPEED, speeds, (uint8_t)setup_base_id);
        setup_drive_ms = now;
    }
}

static void ArmLink_VisionFrame(uint8_t cmd, const uint8_t *data, uint8_t len, uint32_t now)
{
    if (host_rx_lost) return;
    if (cmd == VISION_WORK && len == VISION_WORK_LEN)
    {
        ArmLink_WorkCommand(data, now);
        return;
    }
    if (cmd == VISION_BASE_DRIVE && len == VISION_BASE_DRIVE_LEN)
    {
        ArmLink_BaseDrive(data, now);
        return;
    }
    if (cmd == VISION_LIGHT && (len == VISION_LIGHT_LEN || len == VISION_LIGHT_BRIGHTNESS_LEN))
    {
        uint8_t reply[4] = {data[0], data[1], data[2], 1U};
        if (data[2] <= 1U && (!work_job || ArmLink_WorkAllowed(now) || data[2] == 0U))
        {
            HAL_StatusTypeDef result;
            if (data[2] == 0U)
                result = FillLight_Off();
            else if (len == VISION_LIGHT_BRIGHTNESS_LEN)
                result = FillLight_SetBrightness(data[3]);
            else
                result = FillLight_On();
            reply[3] = result == HAL_OK ? 0U : 2U;
        }
        (void)ArmLink_SendVision(VISION_LIGHT_ACK, reply, sizeof(reply));
        return;
    }
    if (cmd == VISION_SETUP)
    {
        ArmLink_SetupCommand(data, len, now);
        return;
    }
    if (cmd == VISION_RING_MEASURE && len == VISION_RING_MEASURE_LEN)
    {
        /* 单次像素测量只缓存并回执。整车动作或抓取跟随中不接受本地调试测量。 */
        uint8_t reply[3] = {data[0], data[1], VISION_MEASURE_BUSY};
        if (job == JOB_IDLE && !ArmBench_Tracking() && !Arm_IsBusy())
            reply[2] = Vision_ReceiveRingMeasurement(data, len, now);
        else
            Vision_ClearRingMeasurement();
        (void)ArmLink_SendVision(VISION_RING_MEASURE_ACK, reply, sizeof(reply));
        return;
    }
    if (cmd == VISION_MCU_ECHO && job == JOB_IDLE && !ArmBench_Active())
    {
        (void)ArmLink_SendVision(cmd, data, len);
        return;
    }
    if (cmd == VISION_ECHO && echo_pending && len == 6U && Vision_GetU16(data) == echo_token)
    {
        static const uint8_t marker[] = {0xA5, 0xA6, 0x5A, 0x00};
        ArmLink_EchoReport(memcmp(data + 2, marker, sizeof(marker)) == 0 ? 0U : 2U);
        return;
    }
    if (cmd == VISION_DEBUG && len == 6U)
    {
        const uint16_t token = Vision_GetU16(data);
        debug_error = ARM_BENCH_NOT_READY;
        if (token != 0U && token == bench_token && job == JOB_IDLE && data[3] == 0U &&
            (data[2] == VISION_DEBUG_TRY_Z || data[2] == VISION_DEBUG_PICK))
        {
            const uint16_t down_cmm = Vision_GetU16(data + 4);
            const float down_mm = down_cmm == VISION_BENCH_DEFAULT_DEPTH
                ? ARM_PICK_PLACE_PICK_DOWN_MM : down_cmm / 100.0f;
            debug_error = ArmBench_RequestZ(down_mm, data[2] == VISION_DEBUG_PICK, now);
        }
        ArmLink_SendVisionStatus(now);
        return;
    }
    if (cmd == VISION_DEBUG && len == 4U)
    {
        const uint16_t token = Vision_GetU16(data);
        if (data[2] == VISION_DEBUG_STATUS)
        {
            ArmBench_Heartbeat(now);
            if ((data[3] == 0U && ARM_QT_BENCH_MODE) || data[3] == 2U)
            {
                ArmLink_SendSetupStatus(now);
                if (setup_drive_supported)
                {
                    const uint8_t capability = setup_drive_supported >= 2U ? 3U : 1U;
                    (void)ArmLink_SendVision(VISION_BASE_CAPABILITY, &capability, 1U);
                }
            }
            if (data[3] == 2U && !ARM_QT_BENCH_MODE)
            {
                work_host_seen = 1U;
                work_host_ms = now;
                ArmLink_SendWorkStatus(now);
            }
            if ((data[3] == 1U && !ArmBench_Active()) || data[3] == 2U)
            {
                formal_seen = 1U;
                formal_ms = now;
            }
        }
        else if (data[2] == VISION_DEBUG_ECHO && job == JOB_IDLE && !ArmBench_Active())
        {
            uint8_t payload[6] = {0U, 0U, 0xA5, 0xA6, 0x5A, 0x00};
            Vision_PutU16(payload, token);
            echo_token = token;
            echo_ms = now;
            echo_pending = ArmLink_SendVision(VISION_ECHO, payload, sizeof(payload));
            if (!echo_pending) ArmLink_EchoReport(1U);
            return;
        }
        else if (!setup_base_active && ArmBench_SetupStatus() != SETUP_BUSY)
        {
            debug_error = 0U;
            if (ARM_QT_BENCH_MODE && token == 0U && job == JOB_IDLE &&
                data[2] == VISION_DEBUG_PREPARE && data[3] == 0U)
            {
                if (tray_startup_pending || now - tray_startup_tick < TRAY_STARTUP_SETTLE_MS ||
                    (ArmLink_PeerFresh(now) && peer != LINK_IDLE && peer != LINK_NOT_READY &&
                     peer != LINK_STOPPED) ||
                    (!ArmBench_Active() && !ArmBench_Arm()) || !ArmBench_Prepare())
                    debug_error = ARM_BENCH_NOT_READY;
                else if (++bench_token == 0U)
                    ++bench_token;
            }
            else if (ARM_QT_BENCH_MODE && token == 0U && job == JOB_IDLE &&
                     data[2] == VISION_DEBUG_STOP && data[3] == 0U)
                ArmBench_Stop(ARM_BENCH_NO_REASON);
            else if (token == 0U || token != bench_token || job != JOB_IDLE)
                debug_error = ARM_BENCH_NOT_READY;
            else if (data[2] == VISION_DEBUG_PREPARE && data[3] == 0U)
                debug_error = ArmBench_Prepare() ? 0U : ARM_BENCH_NOT_READY;
            else if (data[2] == VISION_DEBUG_START)
                debug_error = ArmBench_Start(data[3], now) ? 0U : ARM_BENCH_NOT_READY;
            else if (data[2] == VISION_DEBUG_RELEASE && data[3] == 0U)
                debug_error = ArmBench_Release(now);
            else if (data[2] == VISION_DEBUG_RESET_Z && data[3] == 0U)
                debug_error = ArmBench_ResetZ(now);
            else if (data[2] == VISION_DEBUG_STOP && data[3] == 0U)
                ArmBench_Stop(ARM_BENCH_NO_REASON);
            else debug_error = ARM_BENCH_NOT_READY;
        }
        ArmLink_SendVisionStatus(now);
        return;
    }
    VisionTrackSample sample;
    if (Vision_Receive(cmd, data, len, now, &sample))
    {
        ArmBench_Sample(&sample, now);
        ArmLink_WorkTrackLight();
    }
}

static void ArmLink_VisionPoll(uint32_t now)
{
    if (work_job && job != JOB_IDLE && job != JOB_RETURNING && job != JOB_STOPPING &&
        (job == JOB_FAULT || now - work_host_ms > ARM_BENCH_Z_HEARTBEAT_MS ||
         (work_active && !ArmLink_WorkAllowed(now))))
        ArmLink_StopWork();
    if (echo_pending && now - echo_ms >= 700U) ArmLink_EchoReport(1U);
    ArmBench_Poll(now);
    ArmLink_WorkTrackLight();
    if (setup_result == SETUP_BUSY)
    {
        if (!setup_base_active)
            setup_result = ArmBench_SetupStatus();
        else if (setup_drive_active)
        {
            if (setup_base_stopping || setup_drive_finishing)
            {
                if (now - setup_base_started_ms >= 100U)
                {
                    Link_Send(&huart5, setup_base_stopping ? LINK_SETUP_STOP : LINK_DRIVE_FINISH, setup_base_id, 0U);
                    setup_base_started_ms = now;
                }
                if (now - setup_drive_ms >= LINK_FRESH_MS)
                {
                    setup_base_active = setup_drive_active = setup_base_seen = 0U;
                    setup_result = SETUP_FAULT;
                }
            }
            else if (now - setup_drive_ms >= LINK_DRIVE_LEASE_MS || !ArmLink_SetupPoseHeld())
                ArmLink_StopSetup();
        }
        else if (now - setup_base_started_ms > 2U * LINK_FRESH_MS)
        {
            ArmLink_StopSetup();
            setup_base_active = 0U;
            setup_base_seen = 0U;
            setup_result = SETUP_FAULT;
        }
        else if (!setup_base_stopping &&
                 (now - host_binary_ms > ARM_BENCH_Z_HEARTBEAT_MS || !ArmLink_SetupPoseHeld()))
            ArmLink_StopSetup();
    }
    uint8_t task = VISION_IDLE;
    if (ArmBench_Tracking()) task = VISION_TASK_TRACK;
    else if (vision_job && ArmLink_PeerFresh(now) && !stop_pending)
    {
        if (job == JOB_ROUTE && peer == LINK_QR_WAIT && !qr_panel_sent && ArmLink_CanTravel())
            task = VISION_TASK_QR;
        else if (!work_job && ArmLink_PickPlaceParked(now) && !Arm_IsBusy() && ArmLink_GimbalHolding())
        {
            ArmPickPlaceState action = ArmPickPlace_GetState();
            if (action == ARM_PICK_PLACE_IDLE || action == ARM_PICK_PLACE_OBSERVED ||
                action == ARM_PICK_PLACE_DONE)
                task = (station == 1U || station == 4U || station == 6U)
                    ? VISION_TASK_MATERIAL : VISION_TASK_RING;
        }
    }
    Vision_SetMode(task, now);
    const VisionObservation *observation = Vision_GetObservation(now);
    if (task == VISION_TASK_QR && observation != NULL && observation->status == VISION_OK &&
        ArmLink_QrValid(observation->qr))
    {
        (void)ArmLink_StoreQr(observation->qr);
        Vision_Invalidate();
    }
    Vision_Poll(now, ArmLink_SendVision);
}

/* USART6的二进制和旧文本工具分时使用。收到A5后按帧消费所有字节。 */
static void ArmLink_HostPoll(void)
{
    uint8_t byte;
    const uint32_t now = HAL_GetTick();
    if (host_rx_lost)
    {
        taskENTER_CRITICAL();
        host_rx.tail = host_rx.head;
        host_rx_lost = 0U;
        taskEXIT_CRITICAL();
        host_size = 0U;
        host_discard = 1U;
        host_parser.size = 0U;
        Vision_Invalidate();
        Vision_ClearRingMeasurement();
        if (setup_result == SETUP_BUSY) ArmLink_StopSetup();
        if (ArmBench_Tracking())
            ArmBench_Sample(NULL, now);
        else
            ArmBench_Stop(ARM_BENCH_TIMEOUT);
    }

    Vision_ParseTimeout(&host_parser, now, ArmLink_VisionFrame);
    if (host_binary && now - host_binary_ms >= HOST_BINARY_IDLE_MS)
    {
        host_binary = 0U;
        host_parser.size = 0U;
        host_discard = 0U;
    }
    for (uint16_t count = 0U; count < 512U && !host_rx_lost; ++count)
    {
        if (!ArmLink_HostByte(&byte)) return;
        if (host_binary || byte == VISION_SOF_HOST)
        {
            host_binary = 1U;
            host_binary_ms = now;
            host_size = host_discard = 0U;
            Vision_ParseByte(&host_parser, byte, now, ArmLink_VisionFrame);
            continue;
        }
        if (byte == '\r' || byte == '\n')
        {
            uint8_t valid_line = !host_discard && host_size != 0U;
            host_command[host_size] = '\0';
            host_size = 0U;
            host_discard = 0U;
            if (!valid_line || host_rx_lost) continue;
            if (strcmp(host_command, "STATUS") == 0)
            {
                ArmLink_HostReply();
                return;
            }
            if (strncmp(host_command, "QR ", 3U) == 0)
            {
                ArmLink_HostQr(host_command + 3U);
                return;
            }
            if (strncmp(host_command, "OBSERVE ", 8U) == 0)
            {
                ArmLink_HostPickPlace(1U, host_command + 8U);
                return;
            }
            if (strncmp(host_command, "PICKPLACE ", 10U) == 0)
            {
                ArmLink_HostPickPlace(0U, host_command + 10U);
                return;
            }
            if (strncmp(host_command, "FINISH ", 7U) == 0)
            {
                const char *cursor = host_command + 7U;
                uint32_t requested_job, requested_station;
                if (ArmLink_ParseHostNumber(&cursor, &requested_job) && *cursor == ' ')
                {
                    cursor++;
                    if (ArmLink_ParseHostNumber(&cursor, &requested_station) && *cursor == '\0')
                    {
                        ArmLink_HostFinish(requested_job, requested_station);
                        return;
                    }
                }
                static const char format_error[] = "ERR FORMAT\r\n";
                (void)HAL_UART_Transmit(&huart6, (uint8_t *)format_error,
                                        sizeof(format_error) - 1U, HOST_REPLY_TIMEOUT_MS);
                return;
            }
        }
        else if (!host_discard)
        {
            if (host_size < sizeof(host_command) - 1U &&
                ((byte >= 'A' && byte <= 'Z') || (byte >= '0' && byte <= '9') ||
                 byte == ' ' || byte == '+' || byte == '-' || byte == '.'))
                host_command[host_size++] = (char)byte;
            else host_discard = 1U;
        }
    }
}

static void ArmLink_ScreenReply(const char *line)
{
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)strlen(line), 10U);
}

/* 串口屏动作带 P 前缀，查询和手动放行仅用于串口终端维护。 */
static void ArmLink_ActionReply(const char *text)
{
    if (panel_mode)
    {
        panel_notice = text;
        panel_notice_ms = HAL_GetTick();
        ArmLink_PanelUpdate();
    }
    else
    {
        char line[24];
        int length = snprintf(line, sizeof(line), "%s\r\n", text);
        if (length > 0 && (unsigned)length < sizeof(line))
            ArmLink_ScreenReply(line);
    }
}

static void ArmLink_CompleteJob(void)
{
    job = JOB_IDLE;
    vision_job = 0U;
    work_job = work_active = 0U;
    work_stage = 0U;
    peer = LINK_NOT_READY;
    station = 0U;
    pick_place_run = 0U;
    parked = 0U;
    stop_pending = 0U;
    release_after_stop = 0U;
    ArmLink_ActionReply("DONE");
}

/* 返程状态可能重复或漏收，成功设置0度目标后本轮不再重发。 */
static void ArmLink_TrayHomeOnReturn(void)
{
    tray_startup_pending = 0U;
    if (!tray_return_home_sent && Tray_MoveTo(0) == HAL_OK)
        tray_return_home_sent = 1U;
}

static void ArmLink_HandleScreen(void)
{
    const char *command = screen_command;
    const uint8_t from_panel = command[0] == 'P';
    if (from_panel) command++;

    /* 原START和PSTART继续选择路线2。屏端可明确发送PSTART1或PSTART2。 */
    uint8_t route = 0U;
    if (strcmp(command, "START1") == 0) route = 1U;
    else if (strcmp(command, "START2") == 0 || strcmp(command, "START") == 0) route = 2U;

    if (route != 0U)
    {
        panel_mode = from_panel;
        if (!ArmLink_CanStart(HAL_GetTick()))
        {
            ArmLink_ActionReply("NOT_READY");
            return;
        }
        if (from_panel && !ArmLink_WorkReady(HAL_GetTick()))
        {
            ArmLink_ActionReply("JETSON NOT READY");
            return;
        }
        job_id = HAL_GetTick();
        if (job_id == 0U) job_id = 1U;
        vision_job = formal_seen && job_id - formal_ms <= HOST_BINARY_IDLE_MS;
        work_job = ArmLink_WorkReady(job_id);
        work_active = 0U;
        work_stage = 0U;
        if (work_job) (void)FillLight_Off();
        host_finished_station = 0U;
        pick_place_run = 0U;
        qr_task[0] = '\0'; // 本轮发车后等待新码，上一轮任务码只保留到这里。
        qr_panel_sent = 0U;
        parked = 0U;
        selected_route = route;
        station = 1U;
        stop_pending = 0U;
        release_after_stop = 0U;
        tray_return_home_sent = 0U;
        peer = LINK_NOT_READY;
        job = JOB_STARTING;
        ArmLink_ActionReply("STARTING");
    }
    else if (strcmp(command, "STOP") == 0 && work_job && job != JOB_IDLE && job != JOB_RETURNING)
    {
        if (job != JOB_STOPPING) ArmLink_StopWork();
    }
    else if (strcmp(command, "STOP") == 0 && setup_result == SETUP_BUSY)
        ArmLink_StopSetup();
    else if (strcmp(command, "STOP") == 0 && job != JOB_IDLE && job != JOB_RETURNING)
    {
        panel_mode = from_panel;
        /* 停轮已经确认时，重复点停止只更新显示，不重置停车状态。 */
        if (job == JOB_STOPPING && peer == LINK_STOPPED && ArmLink_PeerFresh(HAL_GetTick()))
        {
            ArmLink_ActionReply("STOPPED");
            return;
        }
        stop_pending = 1U;
        parked = 0U;
        job = JOB_STOPPING;
        ArmLink_ActionReply("STOPPING");
    }
    else if (!from_panel && strcmp(command, "FINISH") == 0)
    {
        panel_mode = 0U;
        if (!ArmLink_TryRelease())
        {
            ArmLink_ActionReply("NOT_READY");
            return;
        }
        ArmLink_ActionReply(job == JOB_RELEASE ? "RELEASE" : "STOWING");
    }
    else if (!from_panel && strcmp(command, "STATUS") == 0)
    {
        panel_mode = 0U;
        if (!peer_seen || HAL_GetTick() - last_peer_ms > LINK_FRESH_MS) ArmLink_ScreenReply("LINK_DOWN\r\n");
        else if (job == JOB_POSITIONED && parked) ArmLink_ScreenReply("PREGRASP_READY\r\n");
        else if (job == JOB_FAULT) ArmLink_ScreenReply("FAULT\r\n");
        else if (ArmLink_CanStart(HAL_GetTick())) ArmLink_ScreenReply("READY\r\n");
        else ArmLink_ScreenReply("WAIT\r\n");
    }
}

/* 带行尾的ASCII命令，串口屏按钮按此发送即可。 */
static void ArmLink_ScreenPoll(void)
{
    uint8_t byte;
    while (Link_Pop(&screen_rx, &byte))
    {
        if (byte == '\r' || byte == '\n')
        {
            if (!screen_discard && screen_size != 0U)
            {
                screen_command[screen_size] = '\0';
                ArmLink_HandleScreen();
            }
            screen_discard = 0U;
            screen_size = 0U;
        }
        else if (screen_size < sizeof(screen_command) - 1U &&
                 ((byte >= 'A' && byte <= 'Z') || (byte >= '0' && byte <= '9')))
            screen_command[screen_size++] = (char)byte;
        else screen_discard = 1U;
    }
}

static void ArmLink_Receive(uint8_t type, uint32_t id, uint8_t received_station)
{
    if (type == LINK_SETUP_READY && received_station <= 2U)
    {
        setup_base_seen = 1U;
        setup_drive_supported = received_station;
        setup_base_ready_ms = HAL_GetTick();
        if (!setup_base_active && (int32_t)(id - setup_base_id) > 0)
            setup_base_id = id;
        return;
    }
    if (type == LINK_SETUP_STATUS && setup_base_active && id == setup_base_id)
    {
        if (received_station >= SETUP_DONE && received_station <= SETUP_STOPPED)
        {
            setup_result = received_station;
            setup_base_active = setup_drive_active = 0U;
        }
        return;
    }
    if (id == 0U && job == JOB_IDLE && (type == LINK_IDLE || type == LINK_NOT_READY))
    {
        const uint8_t imu_stage = received_station <= LINK_IMU_WAIT_ARM ? received_station : LINK_IMU_UNREPORTED;
        if (imu_stage != chassis_imu_stage || !ArmLink_PeerFresh(HAL_GetTick()))
            chassis_imu_span_mdeg = UINT32_MAX;
        chassis_imu_stage = imu_stage;
        peer = type;
        peer_seen = 1U;
        last_peer_ms = HAL_GetTick();
        return;
    }
    if (type == LINK_IMU_SPAN)
    {
        /* 只接收当前空闲阶段的数据，不能刷新握手，也不能当成路线任务号。 */
        if (job == JOB_IDLE && ArmLink_PeerFresh(HAL_GetTick()) && received_station == chassis_imu_stage &&
            received_station >= LINK_IMU_CHECK && received_station <= LINK_IMU_ERR &&
            id <= LINK_IMU_SPAN_MAX_MDEG)
            chassis_imu_span_mdeg = id;
        return;
    }
    if (type == LINK_QR_WAIT)
    {
        if (id != job_id || received_station != 0U || station != 1U || stop_pending ||
            (job != JOB_STARTING && job != JOB_ROUTE)) return;

        uint8_t first_notice = peer != LINK_QR_WAIT;
        peer = LINK_QR_WAIT;
        last_peer_ms = HAL_GetTick();
        parked = 0U;
        job = JOB_ROUTE;
        if (first_notice && panel_mode)
        {
            panel_notice = NULL;
            ArmLink_PanelUpdate();
        }
        return;
    }
    if (job == JOB_IDLE || id != job_id || (type != LINK_ACTIVE && type != LINK_PREPARE &&
        type != LINK_PARKED && type != LINK_STOPPED && type != LINK_DONE)) return;

    /* 下一站序号即本次放行的回执；旧站的重复报文不能触发下一站动作。 */
    if (received_station != station && type != LINK_DONE)
    {
        if (received_station != station + 1U ||
            (job != JOB_RELEASE && job != JOB_STOPPING)) return;
        station = received_station;
        if (job == JOB_RELEASE)
        {
            pick_place_run = 0U;
            job = JOB_ROUTE;
            ArmLink_ActionReply("NEXT");
        }
    }
    uint8_t leaving_qr = peer == LINK_QR_WAIT && type == LINK_ACTIVE;
    uint8_t stop_confirmed = type == LINK_STOPPED && peer != LINK_STOPPED;
    peer = type;
    last_peer_ms = HAL_GetTick();
    parked = type == LINK_PARKED || type == LINK_STOPPED;
    /* 六站全部结束后，底盘用下一序号报告返程。转盘可在路上归零。 */
    if (type == LINK_ACTIVE && job == JOB_ROUTE && station == ARM_STATION_COUNT + 1U)
        ArmLink_TrayHomeOnReturn();
    if (type == LINK_DONE)
    {
        if (job != JOB_ROUTE && job != JOB_RELEASE && job != JOB_STOPPING) return;

        /* 正常到终点时，底盘序号已越过最后一站。中途停机也会回复DONE。 */
        if (!release_after_stop && received_station == ARM_STATION_COUNT + 1U &&
            station >= ARM_STATION_COUNT)
        {
            ArmLink_TrayHomeOnReturn();
            station = 0U;
            stop_pending = 0U;
            if (!ArmLink_AxesStowed())
                job = JOB_FAULT;
            else if (ArmLink_GimbalAt(GIMBAL_INITIAL_ANGLE_DEG))
                ArmLink_CompleteJob();
            else if (Gimbal_MoveTo(GIMBAL_INITIAL_ANGLE_DEG, GIMBAL_RETURN_SPEED_DEG_S))
            {
                job = JOB_RETURNING;
                ArmLink_ActionReply("RETURNING");
            }
            else job = JOB_FAULT;
        }
        else if ((release_after_stop || job == JOB_STOPPING) && ArmLink_CanTravel())
            ArmLink_CompleteJob();
        return;
    }
    if (type == LINK_STOPPED && job != JOB_RETURNING && (job != JOB_RELEASE || !release_after_stop))
    {
        if (work_job && job != JOB_STOPPING)
            ArmLink_StopWork();
        else
            job = JOB_STOPPING;
        /* 底盘确认停稳后的首个回执才更新串口屏。 */
        if (stop_confirmed) ArmLink_ActionReply("STOPPED");
    }
    else if (job == JOB_STARTING && type != LINK_DONE)
        job = JOB_ROUTE;
    if (leaving_qr && panel_mode) ArmLink_PanelUpdate();
}

/* UART5同一任务收发，状态每200ms重报，恢复通信时沿用同一任务号。 */
void Communication_task(void *pvParameters)
{
    tray_startup_tick = HAL_GetTick();
    uint32_t last_tx = tray_startup_tick - LINK_PERIOD_MS;
    (void)pvParameters;
    for (;;)
    {
        uint8_t byte, type, received_station;
        uint32_t id;
        while (Link_Pop(&chassis_rx, &byte))
            if (Link_Decode(&chassis_decoder, byte, &type, &id, &received_station))
                ArmLink_Receive(type, id, received_station);

        /* main已经下发0度并留出归位时间；额外停留期间通信和电机任务继续运行。 */
        if (tray_startup_pending && HAL_GetTick() - tray_startup_tick >= TRAY_STARTUP_HOLD_MS)
        {
            tray_startup_pending = 0U;
            (void)Tray_MoveTo(TRAY_STARTUP_TARGET_DEG);
            tray_startup_tick = HAL_GetTick();
        }
        ArmLink_ScreenPoll();
#if ARM_PICK_PLACE_KEY2_MODE
        if (Key2_PollPress(HAL_GetTick()) && ArmLink_Key2Ready())
            key2_parameter_error = ArmPickPlace_StartKey2Cycle() == HAL_ERROR;
#elif !ARM_QT_BENCH_MODE
        if (Key2_PollPress(HAL_GetTick()) && job == JOB_IDLE)
        {
            if (ArmBench_Active())
                ArmBench_Stop(ARM_BENCH_NO_REASON);
            else if (!tray_startup_pending && HAL_GetTick() - tray_startup_tick >= TRAY_STARTUP_SETTLE_MS &&
                     (!ArmLink_PeerFresh(HAL_GetTick()) || peer == LINK_IDLE ||
                      peer == LINK_NOT_READY || peer == LINK_STOPPED) && ArmBench_Arm())
            {
                if (++bench_token == 0U) ++bench_token;
                debug_error = 0U;
            }
        }
#endif
        ArmPickPlace_Poll(ARM_PICK_PLACE_KEY2_MODE || ArmLink_PickPlaceParked(HAL_GetTick()));
        if (job == JOB_POSITIONED && pick_place_run != 0U &&
            ArmPickPlace_GetState() == ARM_PICK_PLACE_FAULT)
            job = JOB_FAULT;
        if (job == JOB_POSITIONED && pick_place_run != 0U &&
            ArmPickPlace_GetState() == ARM_PICK_PLACE_STOWED)
            (void)ArmLink_TryRelease();
        uint8_t valid_station = station > 0U && station <= ARM_STATION_COUNT;
        float prepare_deg = valid_station ? station_prepare_deg[station - 1U] : 0.0f;
        if (job == JOB_ROUTE && (peer == LINK_PREPARE || peer == LINK_PARKED) &&
            HAL_GetTick() - last_peer_ms <= LINK_FRESH_MS)
        {
            if (!valid_station || !ArmLink_AxesStowed())
                job = JOB_FAULT;
            else if (ArmLink_GimbalAt(prepare_deg))
                job = JOB_POSITIONED;
            else if (Gimbal_MoveTo(prepare_deg, GIMBAL_PREGRASP_SPEED_DEG_S))
                job = JOB_PREPARING;
            else job = JOB_FAULT;
        }
        if (job == JOB_PREPARING && ArmLink_GimbalAt(prepare_deg)) job = JOB_POSITIONED;
        if (job == JOB_RELEASE && !ArmLink_CanTravel())
            job = JOB_FAULT;
        if (job == JOB_RETURNING && ArmLink_AxesStowed() &&
            ArmLink_GimbalAt(GIMBAL_INITIAL_ANGLE_DEG)) ArmLink_CompleteJob();
        if ((job == JOB_PREPARING || job == JOB_RETURNING ||
             (job == JOB_POSITIONED && !work_active && pick_place_run == 0U)) &&
            (g_gimbal_motion.phase == GIMBAL_MOTION_ERROR || !ArmLink_AxesStowed()))
            job = JOB_FAULT;

        if (HAL_GetTick() - last_tx >= LINK_PERIOD_MS)
        {
            last_tx = HAL_GetTick();
            type = LINK_ACTIVE;
            if (job == JOB_IDLE)
            {
                type = LINK_NOT_READY;
                /* 上电转盘也可能带动车身。发就绪前等转盘命令发出并走完原舵机预留时间。 */
                if (!ARM_QT_BENCH_MODE && !ARM_PICK_PLACE_KEY2_MODE && !ArmBench_Active() && !tray_startup_pending &&
                    last_tx - tray_startup_tick >= TRAY_STARTUP_SETTLE_MS && ArmLink_CanTravel())
                    type = LINK_IDLE;
            }
            else if (stop_pending && peer != LINK_STOPPED) type = LINK_STOP;
            else if (job == JOB_STARTING)
            {
                type = LINK_START;
                if (selected_route == 1U) type = LINK_START_ROUTE1;
            }
            else if (job == JOB_RELEASE) type = LINK_TRAVEL_READY;
            else if (job == JOB_ROUTE && peer == LINK_QR_WAIT && qr_panel_sent &&
                     ArmLink_PeerFresh(HAL_GetTick()) && ArmLink_CanTravel()) type = LINK_QR_READY;
            else if (job == JOB_POSITIONED && parked) type = LINK_PREGRASP_READY;
            else if (job == JOB_FAULT) type = LINK_ARM_FAULT;
            Link_Send(&huart5, type, job == JOB_IDLE ? 0U : job_id,
                      job == JOB_IDLE || type == LINK_QR_READY ? 0U : station);
            if (ARM_QT_BENCH_MODE && job == JOB_IDLE && !tray_startup_pending &&
                last_tx - tray_startup_tick >= TRAY_STARTUP_SETTLE_MS &&
                (ArmLink_CanTravel() || ArmLink_SetupPoseHeld()))
                Link_Send(&huart5, LINK_SETUP_STILL, 0U, 0U);
            /* 串口屏无需先按键，空闲时跟随底盘每次状态广播刷新。 */
            if (job == JOB_IDLE && chassis_imu_stage != LINK_IMU_UNREPORTED)
                (void)ArmLink_PanelUpdate();
        }
        ArmLink_HostPoll();
        ArmLink_VisionPoll(HAL_GetTick());
        vTaskDelay(pdMS_TO_TICKS(10U));
    }
}
